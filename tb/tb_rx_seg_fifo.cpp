//-----------------------------------------------------------------------------
// tb_rx_seg_fifo.cpp - Unit test for rx_seg_fifo
//
// Acts as a worst-case R-Tile RX source with readyLatency = RL: a segment may
// be presented at cycle k only if rx_ready was high at cycle k-RL, and up to 4
// segments can be presented per cycle. The consumer (core) is randomly not
// ready. Every TLP carries a sequence number and every segment its index in
// the TLP; the test checks that all segments come out exactly once, in order,
// with header, payload and sop/eop/hvalid/dvalid intact, and that the FIFO
// never overflows.
//
// Modes 0/1 send single-segment TLPs (header + <= 32 B). Mode 2 sends TLPs of
// 1..4 segments (header segment plus data-only continuation segments, up to
// 128 B), which may start on any segment and continue into the next cycle.
//-----------------------------------------------------------------------------
#include "Vrx_seg_fifo.h"
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <verilated.h>

static Vrx_seg_fifo *dut;
static const int RL = 27;
static const int HIST = 64;
static bool ready_hist[HIST];
static uint64_t cycle = 0;
static uint32_t seed = 12345;

static uint32_t rnd() {
  seed = seed * 1103515245u + 12345u;
  return (seed >> 16) & 0x7FFF;
}

// One segment of a TLP
struct Seg {
  uint32_t seq; // TLP sequence number
  int k;        // segment index in the TLP
  int n;        // segments in the TLP
  bool dvalid;  // header segment of a 1-segment TLP may have no data
};

static uint32_t data_word(const Seg &s, int w) {
  return s.seq * 7u + w + 0x100u * s.k;
}
static uint32_t hdr_word(const Seg &s, int w) {
  return s.seq ^ (0x11111111u * w);
}

// Segment i of a packed [3:0][W] port lives at word offset i*(W/32)
static void set_seg(int i, const Seg *s) {
  for (int w = 0; w < 4; w++)
    dut->in_hdr[i * 4 + w] = (s && s->k == 0) ? hdr_word(*s, w) : 0;
  for (int w = 0; w < 8; w++)
    dut->in_data[i * 8 + w] = s ? data_word(*s, w) : 0;
  uint8_t m = 1u << i;
  auto put = [&](uint8_t &sig, bool v) { sig = v ? (sig | m) : (sig & ~m); };
  put(dut->in_hvalid, s && s->k == 0);
  put(dut->in_sop, s && s->k == 0);
  put(dut->in_eop, s && s->k == s->n - 1);
  put(dut->in_dvalid, s && s->dvalid);
}

// Generates the segment stream: TLP after TLP, segment after segment
struct Gen {
  int mode;
  Seg cur{};
  uint32_t next_seq = 1;
  void start() {
    int n = (mode == 2) ? 1 + (int)(rnd() % 4) : 1;
    uint32_t seq = next_seq++;
    // Multi-segment TLPs always carry data; 1-segment ones alternate
    cur = {seq, 0, n, n > 1 || (seq & 1)};
  }
  Seg take() {
    Seg s = cur;
    if (++cur.k == cur.n)
      start();
    return s;
  }
};

struct Result {
  uint64_t sent = 0, got = 0, tlps = 0, errors = 0;
  uint64_t cycles = 0; // from reset release until the last segment is out
};

// mode: 0 = random traffic, 1 = max-rate bursts with slow consumer,
//       2 = random multi-segment TLPs
static Result run(int mode, uint64_t cycles, int ready_pct) {
  Result r;
  Gen gen{mode};
  gen.start();
  // Segments sent but not yet received, in order (FIFO holds far fewer)
  static Seg log[1 << 16];
  uint64_t log_wr = 0, log_rd = 0;

  dut->rst_n = 0;
  dut->in_hvalid = dut->in_sop = dut->in_eop = dut->in_dvalid = 0;
  dut->out_ready = 0;
  for (int i = 0; i < HIST; i++)
    ready_hist[i] = false;
  for (int i = 0; i < 5; i++) {
    dut->clk = 0;
    dut->eval();
    dut->clk = 1;
    dut->eval();
    cycle++;
  }
  dut->rst_n = 1;
  uint64_t start = cycle;

  uint64_t end = cycle + cycles, drain_until = end + 200000;
  while (cycle < drain_until) {
    // ---- choose inputs for this cycle ----
    bool allowed = ready_hist[(cycle + HIST - RL) % HIST];
    int n = 0;
    if (allowed && cycle < end) {
      if (mode == 1)
        n = ((cycle / 200) % 2) ? 4 : 0; // 100-cycle bursts at max rate
      else
        n = rnd() % 5; // 0..4 segments
    }
    for (int i = 0; i < 4; i++) {
      if (i < n) {
        Seg s = gen.take();
        log[log_wr++ % (1 << 16)] = s;
        set_seg(i, &s);
      } else {
        set_seg(i, nullptr);
      }
    }
    r.sent += n;
    dut->out_ready = (int)(rnd() % 100) < ready_pct;

    // ---- clock ----
    dut->clk = 0;
    dut->eval();
    // Check what the core takes at this edge (combinational outputs)
    if (dut->out_hvalid || dut->out_dvalid) {
      bool ok = log_rd < log_wr;
      Seg e = ok ? log[log_rd++ % (1 << 16)] : Seg{};
      bool first = e.k == 0;
      ok = ok && (bool)dut->out_hvalid == first &&
           (bool)dut->out_sop == first &&
           (bool)dut->out_eop == (e.k == e.n - 1) &&
           (bool)dut->out_dvalid == e.dvalid &&
           dut->out_data[0] == data_word(e, 0) &&
           dut->out_data[7] == data_word(e, 7);
      if (ok && first)
        ok = dut->out_hdr[0] == hdr_word(e, 0) &&
             dut->out_hdr[3] == hdr_word(e, 3);
      // out_req: a header other than a CplD with data (DW0 = hdr word 3)
      if (ok) {
        uint32_t dw0 = hdr_word(e, 3);
        bool cpld = ((dw0 >> 24) & 0x1F) == 0x0A && ((dw0 >> 29) & 0x2);
        ok = (bool)dut->out_req == (first && !cpld);
        if (!ok && r.errors < 5)
          printf("    ERROR cycle %lu: out_req %d, expected %d\n", cycle,
                 dut->out_req, first && !cpld);
      }
      if (!ok) {
        if (r.errors < 5)
          printf("    ERROR cycle %lu: got hdr0 0x%x data0 0x%x hv%d sop%d "
                 "eop%d dv%d,"
                 " expected seq 0x%x seg %d/%d\n",
                 cycle, dut->out_hdr[0], dut->out_data[0], dut->out_hvalid,
                 dut->out_sop, dut->out_eop, dut->out_dvalid, e.seq, e.k, e.n);
        r.errors++;
      }
      if (dut->out_eop)
        r.tlps++;
      r.got++;
    }
    dut->clk = 1;
    dut->eval();
    cycle++;
    ready_hist[cycle % HIST] = dut->rx_ready;
    if (dut->overflow) {
      printf("    ERROR: overflow at cycle %lu\n", cycle);
      r.errors++;
      break;
    }
    if (cycle >= end && r.got == r.sent)
      break;
  }
  if (r.got != r.sent) {
    printf("    ERROR: sent %lu segments, received %lu\n", r.sent, r.got);
    r.errors++;
  }
  r.cycles = cycle - start;
  return r;
}

int main(int argc, char **argv) {
  Verilated::commandArgs(argc, argv);
  dut = new Vrx_seg_fifo;
  int pass = 0, fail = 0;
  struct {
    const char *name;
    int mode;
    uint64_t cycles;
    int ready_pct;
  } tests[] = {
      {"random 0-4 TLP/cycle, consumer 90% ready", 0, 200000, 90},
      {"random 0-4 TLP/cycle, consumer 20% ready", 0, 200000, 20},
      {"max-rate 4 TLP/cycle bursts, consumer 10% ready", 1, 200000, 10},
      {"max-rate 4 TLP/cycle bursts, consumer 0.5% ready", 1, 100000, 1},
      {"multi-segment TLPs (1-4 segs), consumer 90% ready", 2, 200000, 90},
      {"multi-segment TLPs (1-4 segs), consumer 20% ready", 2, 200000, 20},
  };
  for (auto &t : tests) {
    printf("Test: %s\n", t.name);
    Result r = run(t.mode, t.cycles, t.ready_pct);
    printf("    segments sent=%lu received=%lu tlps=%lu errors=%lu  %s\n",
           r.sent, r.got, r.tlps, r.errors,
           r.errors ? "[X] FAIL" : "[OK] PASS");
    (r.errors ? fail : pass)++;
  }
  // Drain rate: max-rate bursts (2 segments / cycle on average), consumer
  // always ready -> one segment per cycle to the core. Up to 0x4A the FIFO
  // gave one every 2 cycles (8 GB/s), below the CplD rate of 32 host reads.
  {
    printf("Test: drain rate, max-rate bursts, consumer always ready\n");
    Result r = run(1, 100000, 100);
    double rate = r.cycles ? (double)r.got / (double)r.cycles : 0;
    bool ok = r.errors == 0 && rate >= 0.95;
    printf("    segments=%lu cycles=%lu rate=%.3f per cycle (>= 0.95)  %s\n",
           r.got, r.cycles, rate, ok ? "[OK] PASS" : "[X] FAIL");
    (ok ? pass : fail)++;
  }
  printf("\n=== Results: %d passed, %d failed ===\n", pass, fail);
  delete dut;
  return fail ? 1 : 0;
}
