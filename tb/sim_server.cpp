//=============================================================================
// sim_server.cpp - Hardware-faithful co-simulation server
//
// Runs the Verilator model of the SAME top that goes into the bitstream
// (fpga/axi_bridge_hw.sv: R-Tile 4-segment wrapper + core) and models the
// R-Tile + host around it. Host tools (dump_debug, dma_test, ...) connect over
// a UNIX socket and run unchanged against "sim" or real hardware.
//
// R-Tile / host behaviour modelled (defaults = hardware values):
//   * RX Avalon-ST readyLatency = 27  (from generated IP .sopcinfo, p0_rx_st*)
//       a TLP may be presented at cycle k only if rx_st_ready was high at
//       cycle k-27; the DUT must accept whatever is presented.
//   * TX Avalon-ST readyLatency = 3   (from .sopcinfo, p0_tx_st*)
//       a TX beat at cycle k is only legal if tx_st_ready was high at k-3;
//       violations are counted and reported.
//   * R-Tile segment rules (UG-20316 4.3.1, docs/2-pcie-bridge/tlp-rules.md):
//     RX TLPs start on any of the four 256-bit segments (up to 3 per cycle) and
//     continue into the next cycle; TX TLPs may only start on st0/st2 and are
//     checked (EOP segment, valid held SOP..EOP while the IP is ready).
//   * RX credits per the R-Tile init/ack protocol (Intel example app):
//     packed per-type counts, 0 initial credits = infinite; exhaustion of a
//     credit type blocks delivery and is reported.
//   * Host latencies: BAR MMIO read ~850-900 ns, DMA host-memory read
//     completion 3-4 us (docs/9-performance.md). A posted MMIO write costs the
//     CPU wr_gap cycles before its next access (issue cost, not a latency).
//   * Completion timeout: a BAR read with no CplD returns all-ones, exactly
//     like a real root complex, and is reported as COMPLETION TIMEOUT.
//   * 32-bit MMIO (readl/writel) issues 1-DW TLPs (Length=1, First BE=F,
//     Last BE=0), like a CPU does; Linux programs the MSI-X table this way.
//   * MWr to the x86 MSI window 0xFEExxxxx is an interrupt message: it is
//     queued for SIM_CMD_IRQ_WAIT instead of being written to host memory.
//   * TLP rule checks on everything the DUT sends (Byte Enable rules,
//     3DW header for addresses < 4 GB, CplD Length / Byte Count / Lower
//     Address / RCB). A real root complex may flag these as Malformed or
//     Unexpected Completion (AER, possibly a hung CPU load).
//
// Usage: ./sim_server [-v] [-s socket] [options]   (see -h)
//=============================================================================
#include "Vaxi_bridge_hw.h"
#include "rtile_model.h"
#include "sim_protocol.h"
#include <verilated.h>

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <map>
#include <signal.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#include <vector>

//=============================================================================
// Model parameters (cycles @ 500 MHz)
//=============================================================================
struct Params {
  int rx_rl = 27;         // RX readyLatency (R-Tile -> app)
  int tx_rl = 3;          // TX readyLatency (app -> R-Tile)
  int rx_segs = 3;        // max TLP starts per RX cycle (UG: three SOPs)
  int h2d = 200;          // host MMIO request -> device
  int d2h = 200;          // device completion -> host CPU
  int wr_gap = 200;       // host CPU time per posted MMIO write
  int cpl_lat = 1750;     // device MRd -> host CplD (3-4 us)
  int cto = 25000;        // completion timeout for BAR reads (50 us)
  int rcb = 64;           // root complex read completion boundary (bytes)
  int mps = 512;          // max payload size (bytes)
  int mrrs = 512;         // max read request size (bytes)
  int cpl_split = 0;      // host CplD splitting: 0 = at every RCB multiple,
                          // 1 = random RCB multiples, 2 = whole request
  bool crdt_count = true; // enforce RX credits granted by the DUT
  int tx_bp_pct = 0;      // % of cycles tx_st_ready is low (stress)
  // TX credits granted by the R-Tile to the design (same grant for P, NP and
  // CPL): 0 = infinite, else header / data credits, returned after
  // tx_crdt_delay cycles
  int tx_crdt_h = 0, tx_crdt_d = 0;
  int tx_crdt_delay = 200;
  unsigned seed = 1;
};
static Params P;
static bool verbose = false;

//=============================================================================
// DUT + time
//=============================================================================
static Vaxi_bridge_hw *dut;
static uint64_t cycle = 0;

//=============================================================================
// TLPs
//=============================================================================
enum TlpClass { TC_P = 0, TC_NP = 1, TC_CPL = 2 };

struct Tlp {
  uint32_t hdr[4] = {0, 0, 0, 0}; // Verilator word order: hdr[3] = DW0
  std::vector<uint32_t> payload;  // DWs (empty = TLP without data)
  uint8_t bar = 0;
  TlpClass cls = TC_P;
  int data_bytes = 0;
  const char *what = "";
};

struct Timed {
  uint64_t due;
  Tlp tlp;
};

static std::deque<Timed> rx_pending; // in flight host -> R-Tile (time ordered)
static std::deque<Tlp> rx_q;         // at R-Tile, waiting for ready/credits
// Segment model (docs/2-pcie-bridge/tlp-rules.md): RX TLPs may start on any
// segment, TX TLPs only on st0/st2
static rtile::Packer rx_packer(rtile::RX_START_MASK, 3);
static rtile::Reassembler tx_reasm(rtile::Reassembler::TX);
static rtile::TxCredits tx_crdt;
static rtile::Limits limits;

//=============================================================================
// Host memory / BAR read tracking
//=============================================================================
static rtile::MemMap host_mem;

struct BarRead {
  uint8_t tag;
  uint32_t addr = 0;   // request address (DW aligned)
  int bytes_total = 0; // requested bytes
  int bytes_done = 0;  // bytes received in CplDs so far
  bool done = false;
  uint32_t dw[8] = {0}; // first 8 DW of the completion data
  uint64_t done_cycle = 0;
};

// MSI/MSI-X messages that reached the host interrupt controller
struct Irq {
  uint64_t cycle;
  uint64_t addr;
  uint32_t data;
};
static std::deque<Irq> irq_q;

static bool is_msi_addr(uint64_t a) { return (a >> 20) == 0xFEE; }
static std::map<uint8_t, BarRead> bar_reads;
static uint8_t next_tag = 0x80;

//=============================================================================
// Statistics (printed per client and on exit)
//=============================================================================
struct Stats {
  uint64_t rx_tlps = 0, rx_multi_seg_cycles = 0, rx_while_not_ready = 0;
  uint64_t tx_tlps = 0, tx_violations = 0, tx_multi_seg = 0, rx_multi_seg = 0;
  uint64_t cto = 0, crdt_stall_cycles = 0;
  uint64_t dma_mrd = 0, dma_mwr = 0, bar_rd = 0, bar_wr = 0;
  uint64_t tlp_rule = 0, cpl_err = 0, rcb = 0, irqs = 0, tx_crdt = 0;
} st;

static void print_stats(const char *when) {
  printf("[SIM] ---- stats (%s) @ cycle %lu ----\n", when, cycle);
  printf("[SIM]   BAR rd/wr: %lu/%lu   DMA MRd/MWr: %lu/%lu\n", st.bar_rd,
         st.bar_wr, st.dma_mrd, st.dma_mwr);
  printf("[SIM]   RX TLPs: %lu  multi-TLP cycles: %lu  delivered while "
         "DUT not ready: %lu\n",
         st.rx_tlps, st.rx_multi_seg_cycles, st.rx_while_not_ready);
  printf("[SIM]   TX TLPs: %lu (%lu over 32 B)  TX readyLatency "
         "violations: %lu   RX TLPs over 32 B: %lu\n",
         st.tx_tlps, st.tx_multi_seg, st.tx_violations, st.rx_multi_seg);
  printf("[SIM]   COMPLETION TIMEOUTS: %lu   credit-stall cycles: %lu\n",
         st.cto, st.crdt_stall_cycles);
  printf("[SIM]   MSI-X messages: %lu   TLP RULE VIOLATIONS: %lu   BAD "
         "COMPLETIONS: %lu   RCB VIOLATIONS: %lu\n",
         st.irqs, st.tlp_rule, st.cpl_err, st.rcb);
  printf("[SIM]   TX CREDIT VIOLATIONS: %lu   TX TLPs P/NP/CPL: %lu/%lu/%lu\n",
         st.tx_crdt, tx_crdt.sent(rtile::CR_P), tx_crdt.sent(rtile::CR_NP),
         tx_crdt.sent(rtile::CR_CPL));
}

// Report a protocol problem (always printed, first few of each kind)
static void violation(uint64_t &counter, const char *what) {
  counter++;
  if (counter <= 5 || verbose)
    printf("[SIM] %lu %s\n", cycle, what);
}

//=============================================================================
// RX credits granted by the DUT (R-Tile protocol, per Intel's example app
// altpcied_hwtcl.sv):
//   * per type (P, NP, CPL) the app holds *_init[t] until the HIP acks it,
//   * updates while init is high (after the ack) form the initial grant,
//   * an initial grant of 0 means INFINITE credits for that type,
//   * updates after init drops are runtime credit returns,
//   * counts are packed: hdr update_cnt[t*2 +: 2], data update_cnt[t*4 +: 4].
//   Until init completes for a type, the HIP delivers nothing of that type.
//=============================================================================
struct CrdtState {
  bool acked = false, done = false, infinite = false;
  int64_t avail = 0;
  int ack_dly = 0;
};
static CrdtState crdt_h[3], crdt_d[3];
static bool crdt_warned[3] = {false, false, false};

static void crdt_track(CrdtState &c, bool init, bool upd, uint32_t cnt) {
  if (init && !c.done) {
    if (!c.acked && ++c.ack_dly > 2)
      c.acked = true; // HIP acks a few cycles after init
    if (c.acked && upd)
      c.avail += cnt;
  } else if (c.acked && !c.done) { // init dropped -> initial grant complete
    c.done = true;
    c.infinite = (c.avail == 0);
  } else if (c.done && upd) {
    c.avail += cnt; // runtime return
  }
}

static void track_rx_credits() {
  uint32_t hc = dut->rx_st_hcrdt_update_cnt_o,
           dc = dut->rx_st_dcrdt_update_cnt_o;
  uint8_t hu = dut->rx_st_hcrdt_update_o, du = dut->rx_st_dcrdt_update_o;
  uint8_t hi = dut->rx_st_hcrdt_init_o, di = dut->rx_st_dcrdt_init_o;
  uint8_t hack = 0, dack = 0;
  for (int t = 0; t < 3; t++) {
    crdt_track(crdt_h[t], hi >> t & 1, hu >> t & 1, (hc >> (2 * t)) & 0x3);
    crdt_track(crdt_d[t], di >> t & 1, du >> t & 1, (dc >> (4 * t)) & 0xF);
    if (crdt_h[t].acked && (hi >> t & 1))
      hack |= 1 << t;
    if (crdt_d[t].acked && (di >> t & 1))
      dack |= 1 << t;
  }
  dut->rx_st_hcrdt_init_ack_i = hack;
  dut->rx_st_dcrdt_init_ack_i = dack;
}

static bool have_credits(const Tlp &t) {
  if (!P.crdt_count)
    return true;
  const CrdtState &h = crdt_h[t.cls], &d = crdt_d[t.cls];
  if (!h.done || !d.done)
    return false;                    // credit init not finished for this type
  int dc = (t.data_bytes + 15) / 16; // 1 data credit = 4 DW
  return (h.infinite || h.avail >= 1) && (d.infinite || d.avail >= dc);
}

static void use_credits(const Tlp &t) {
  if (!P.crdt_count)
    return;
  if (!crdt_h[t.cls].infinite)
    crdt_h[t.cls].avail -= 1;
  if (!crdt_d[t.cls].infinite)
    crdt_d[t.cls].avail -= (t.data_bytes + 15) / 16;
}

static const char *crdt_str(const CrdtState &c) {
  static char buf[8][32];
  static int k = 0;
  char *b = buf[k++ & 7];
  if (!c.done)
    snprintf(b, 32, "init-not-done");
  else if (c.infinite)
    snprintf(b, 32, "inf");
  else
    snprintf(b, 32, "%ld", (long)c.avail);
  return b;
}

//=============================================================================
// Signal plumbing for the 4 RX / TX segments of axi_bridge_hw
//=============================================================================
#define RX_SEG(n)                                                              \
  {                                                                            \
    &dut->rx_st##n##_header_i[0], &dut->rx_st##n##_payload_i[0],               \
        &dut->rx_st##n##_sop_i, &dut->rx_st##n##_eop_i,                        \
        &dut->rx_st##n##_hvalid_i, &dut->rx_st##n##_dvalid_i,                  \
        &dut->rx_st##n##_bar_i                                                 \
  }
struct RxSeg {
  uint32_t *hdr;
  uint32_t *data;
  uint8_t *sop, *eop, *hvalid, *dvalid, *bar;
};
static RxSeg rx_seg[4];

static void rx_seg_clear(RxSeg &s) {
  for (int i = 0; i < 4; i++)
    s.hdr[i] = 0;
  for (int i = 0; i < 8; i++)
    s.data[i] = 0;
  *s.sop = *s.eop = *s.hvalid = *s.dvalid = 0;
  *s.bar = 0;
}

static void rx_seg_drive(RxSeg &s, const rtile::SegBeat &b) {
  for (int i = 0; i < 4; i++)
    s.hdr[i] = b.hdr[i];
  for (int i = 0; i < 8; i++)
    s.data[i] = b.data[i];
  *s.sop = b.sop;
  *s.eop = b.eop;
  *s.hvalid = b.hvalid;
  *s.dvalid = b.dvalid;
  *s.bar = b.bar;
}

//=============================================================================
// ready history rings (index by cycle)
//=============================================================================
static const int HIST = 64;
static bool rx_ready_hist[HIST], tx_ready_hist[HIST];

static uint32_t lcg();

//=============================================================================
// TX segments of axi_bridge_hw (DUT -> R-Tile)
//=============================================================================
#define TX_SEG(n)                                                              \
  {                                                                            \
    &dut->tx_st##n##_header_o[0], &dut->tx_st##n##_payload_o[0],               \
        &dut->tx_st##n##_sop_o, &dut->tx_st##n##_eop_o,                        \
        &dut->tx_st##n##_hvalid_o, &dut->tx_st##n##_dvalid_o                   \
  }
struct TxSeg {
  const uint32_t *hdr;
  const uint32_t *data;
  const uint8_t *sop, *eop, *hvalid, *dvalid;
};
static TxSeg tx_seg[4];

//=============================================================================
// Host-side completions for DMA reads (Completer = root complex)
//
// PCIe 6.0 2.3.1.1: a request that does not cross an RCB boundary gets one
// CplD; one that does may be split, every CplD but the last ending on an RCB
// multiple, none larger than MPS, in increasing address order.
//=============================================================================
static void schedule_cpl(uint64_t due, uint8_t tag, uint64_t addr,
                         int bytes_total) {
  int remaining = bytes_total;
  uint64_t a = addr;
  for (int n : rtile::split_completions(addr, bytes_total, P.rcb, P.mps,
                                        P.cpl_split, [] { return lcg(); })) {
    Timed e;
    e.due = due;
    Tlp &t = e.tlp;
    int dws = (n + 3) / 4;
    t.hdr[3] = (0b010u << 29) | (0b01010u << 24) | dws;
    t.hdr[2] = (0x0100u << 16) | (uint32_t)remaining; // completer, byte count
    t.hdr[1] = (0x0100u << 16) | ((uint32_t)tag << 8) | (uint32_t)(a & 0x7F);
    t.hdr[0] = 0;
    for (int i = 0; i < dws; i++)
      t.payload.push_back(rtile::mem_read_dw(host_mem, (a & ~3ULL) + 4 * i));
    t.cls = TC_CPL;
    t.data_bytes = n;
    t.what = "CplD(DMA)";
    rx_pending.push_back(e);
    a += n;
    remaining -= n;
  }
}

//=============================================================================
// TX side: TLPs the DUT sends to the host, reassembled from the segments
//=============================================================================
static void process_tx_tlp(const rtile::Tlp &t) {
  st.tx_tlps++;
  if (t.payload.size() > 8)
    st.tx_multi_seg++;
  const uint32_t *h = t.hdr;
  const uint32_t *d = t.payload.data();
  int fmt = t.fmt(), type = t.type(), len_dw = t.len_dw();
  uint64_t addr = t.addr();
  char msg[200];

  // Memory request rules (PCIe 6.0 2.2.2 / 2.2.5.1 / 2.2.7)
  for (const std::string &m : rtile::check_request(t, limits))
    violation(st.tlp_rule, ("TLP RULE: " + m).c_str());

  if (t.is_mem() && !t.has_data()) { // MRd from DMA
    uint8_t tag = (h[2] >> 8) & 0xFF;
    st.dma_mrd++;
    schedule_cpl(cycle + P.cpl_lat, tag, addr, len_dw * 4);
    if (verbose)
      printf("[SIM] %lu TX MRd addr=0x%lx tag=0x%02x len=%d\n", cycle, addr,
             tag, len_dw);
  } else if (t.is_mem()) { // MWr
    if (is_msi_addr(addr)) {
      st.irqs++;
      irq_q.push_back({cycle, addr, d[0]});
      if (len_dw != 1 || t.fbe() != 0xF) {
        snprintf(msg, sizeof(msg),
                 "TLP RULE: MSI message must be 1 DW with First BE=F "
                 "(len=%d fbe=0x%x)",
                 len_dw, t.fbe());
        violation(st.tlp_rule, msg);
      }
      if (verbose)
        printf("[SIM] %lu TX MSI-X addr=0x%lx data=0x%x\n", cycle, addr, d[0]);
    } else {
      rtile::mem_apply_write(host_mem, t);
      st.dma_mwr++;
      if (verbose)
        printf("[SIM] %lu TX MWr addr=0x%lx len=%d\n", cycle, addr, len_dw);
    }
  } else if (fmt == 0b010 && type == 0b01010) { // CplD for a BAR read
    uint8_t tag = (h[1] >> 8) & 0xFF;
    int byte_count = h[2] & 0xFFF;
    int lower = h[1] & 0x7F;
    auto it = bar_reads.find(tag);
    if (it == bar_reads.end() || it->second.done) {
      snprintf(msg, sizeof(msg),
               "BAD COMPLETION: unexpected CplD tag 0x%02x (no request)", tag);
      violation(st.cpl_err, msg);
      return;
    }
    BarRead &br = it->second;
    int remaining = br.bytes_total - br.bytes_done;
    int exp_lower = (br.addr + br.bytes_done) & 0x7F;
    if (byte_count != remaining || lower != exp_lower ||
        len_dw * 4 > remaining) {
      snprintf(msg, sizeof(msg),
               "BAD COMPLETION: tag 0x%02x len=%d bc=%d la=0x%02x, expected "
               "bc=%d la=0x%02x len<=%d",
               tag, len_dw, byte_count, lower, remaining, exp_lower,
               remaining / 4);
      violation(st.cpl_err, msg);
    }
    // RCB (PCIe 6.0 2.3.1.1): a request inside one RCB block gets one CplD;
    // otherwise every CplD but the last must end on an RCB multiple
    uint32_t end_addr = br.addr + br.bytes_done + len_dw * 4;
    bool crosses = (br.addr % P.rcb) + br.bytes_total > (uint32_t)P.rcb;
    if (len_dw * 4 < remaining &&
        ((!crosses && br.bytes_done == 0) || end_addr % P.rcb != 0)) {
      snprintf(msg, sizeof(msg),
               "RCB: partial CplD tag 0x%02x ends at 0x%x (request 0x%x+%d, "
               "RCB %d)",
               tag, end_addr, br.addr, br.bytes_total, P.rcb);
      violation(st.rcb, msg);
    }
    for (int i = 0; i < len_dw && br.bytes_done / 4 + i < 8; i++)
      br.dw[br.bytes_done / 4 + i] = d[i];
    br.bytes_done += len_dw * 4;
    if (br.bytes_done >= br.bytes_total) {
      br.done = true;
      br.done_cycle = cycle;
    }
  } else if (verbose) {
    printf("[SIM] %lu TX unknown TLP fmt=%d type=0x%x\n", cycle, fmt, type);
  }
}

static void tx_sample() {
  // Build this cycle's segment beats from the DUT outputs
  rtile::Cycle c;
  bool any = false;
  for (int s = 0; s < rtile::NSEG; s++) {
    const TxSeg &x = tx_seg[s];
    rtile::SegBeat &b = c[s];
    b.hvalid = *x.hvalid;
    b.dvalid = *x.dvalid;
    b.sop = *x.sop;
    b.eop = *x.eop;
    for (int i = 0; i < 4; i++)
      b.hdr[i] = x.hdr[i];
    for (int i = 0; i < 8; i++)
      b.data[i] = x.data[i];
    any |= b.valid();
  }

  // readyLatency: a beat at cycle k needs ready at k - tx_rl. While ready was
  // low a gap inside a TLP is legal.
  bool allowed = (cycle >= (uint64_t)P.tx_rl)
                     ? tx_ready_hist[(cycle - P.tx_rl) % HIST]
                     : false;
  if (any && !allowed) {
    st.tx_violations++;
    if (verbose)
      printf("[SIM] TX readyLatency VIOLATION at cycle %lu (beat dropped)\n",
             cycle);
    return; // R-Tile would not accept this beat
  }
  // TX credits: each TLP the IP accepts must have been covered by credits
  for (int s = 0; s < rtile::NSEG; s++)
    if (c[s].hvalid && c[s].sop) {
      std::string v = tx_crdt.on_sop(c[s].hdr);
      if (!v.empty())
        violation(st.tx_crdt, ("TX CREDIT: " + v).c_str());
    }
  tx_reasm.feed(c, allowed);

  for (const std::string &m : tx_reasm.violations)
    violation(st.tlp_rule, ("TX SEGMENT RULE: " + m).c_str());
  tx_reasm.violations.clear();
  for (const rtile::Tlp &t : tx_reasm.done)
    process_tx_tlp(t);
  tx_reasm.done.clear();
}

//=============================================================================
// TX credit pins (R-Tile -> design), from the IP-side credit model
//=============================================================================
static void drive_tx_credits() {
  rtile::TxCredits::Pins p =
      tx_crdt.drive(dut->tx_st_hcrdt_init_ack_o, dut->tx_st_dcrdt_init_ack_o);
  dut->tx_st_hcrdt_init_i = p.h_init;
  dut->tx_st_hcrdt_update_i = p.h_upd;
  dut->tx_st_hcrdt_update_cnt_i = p.h_cnt;
  dut->tx_st_dcrdt_init_i = p.d_init;
  dut->tx_st_dcrdt_update_i = p.d_upd;
  dut->tx_st_dcrdt_update_cnt_i = p.d_cnt;
}

//=============================================================================
// One clock cycle
//=============================================================================
static uint32_t lcg() {
  P.seed = P.seed * 1103515245u + 12345u;
  return (P.seed >> 16) & 0x7FFF;
}

static void tick() {
  // Rising edge with the inputs prepared for this cycle
  dut->Clk_i = 0;
  dut->eval();
  dut->Clk_i = 1;
  dut->eval();
  cycle++;

  // ---- Outputs now hold the values presented at edge 'cycle' ----
  rx_ready_hist[cycle % HIST] = dut->rx_st_ready_o;
  track_rx_credits();
  tx_sample();

  // ---- Prepare inputs for edge 'cycle' ----
  // TX ready (optionally with random backpressure)
  bool txr = !(P.tx_bp_pct > 0 && (int)(lcg() % 100) < P.tx_bp_pct);
  drive_tx_credits();
  dut->tx_st_ready_i = txr;
  tx_ready_hist[cycle % HIST] = txr;

  // Host -> R-Tile arrivals
  while (!rx_pending.empty() && rx_pending.front().due <= cycle) {
    rx_q.push_back(rx_pending.front().tlp);
    rx_pending.pop_front();
  }

  // R-Tile -> DUT delivery, gated by readyLatency and credits. TLPs are
  // packed into the four segments (a TLP may start on any segment and
  // continue into the next cycle).
  for (int s = 0; s < 4; s++)
    rx_seg_clear(rx_seg[s]);
  bool allowed = (cycle >= (uint64_t)P.rx_rl)
                     ? rx_ready_hist[(cycle - P.rx_rl) % HIST]
                     : false;
  if (allowed) {
    while (!rx_q.empty() && rx_packer.queued() < 8) {
      if (!have_credits(rx_q.front())) {
        int c = rx_q.front().cls;
        if (!crdt_warned[c]) {
          printf("[SIM] RX CREDITS EXHAUSTED for %s at cycle %lu (hdr=%s "
                 "data=%s) - R-Tile would stop delivering this type\n",
                 c == TC_P    ? "P"
                 : c == TC_NP ? "NP"
                              : "CPL",
                 cycle, crdt_str(crdt_h[c]), crdt_str(crdt_d[c]));
          crdt_warned[c] = true;
        }
        st.crdt_stall_cycles++;
        break;
      }
      use_credits(rx_q.front());
      rtile::Tlp t;
      for (int i = 0; i < 4; i++)
        t.hdr[i] = rx_q.front().hdr[i];
      t.payload = rx_q.front().payload;
      t.bar = rx_q.front().bar;
      if (verbose)
        printf("[SIM] %lu RX %s (%zu DW payload)\n", cycle, rx_q.front().what,
               t.payload.size());
      if (t.payload.size() > 8)
        st.rx_multi_seg++;
      rx_packer.push(t);
      rx_q.pop_front();
    }
    rtile::Cycle cyc;
    int n = rx_packer.pack(cyc);
    for (int s = 0; s < rtile::NSEG; s++)
      rx_seg_drive(rx_seg[s], cyc[s]);
    st.rx_tlps += n;
    if (n > 1)
      st.rx_multi_seg_cycles++;
    if (n > 0 && !dut->rx_st_ready_o)
      st.rx_while_not_ready += n;
  }
}

//=============================================================================
// Reset + TX credit init (R-Tile side)
//=============================================================================
static void reset() {
  dut->Rstn_i = 0;
  for (int s = 0; s < 4; s++)
    rx_seg_clear(rx_seg[s]);
  dut->tx_st_ready_i = 1;
  dut->tx_st_hcrdt_init_i = 0;
  dut->tx_st_hcrdt_update_i = 0;
  dut->tx_st_hcrdt_update_cnt_i = 0;
  dut->tx_st_dcrdt_init_i = 0;
  dut->tx_st_dcrdt_update_i = 0;
  dut->tx_st_dcrdt_update_cnt_i = 0;
  dut->rx_st_hcrdt_init_ack_i = 0;
  dut->rx_st_dcrdt_init_ack_i = 0;
  for (int i = 0; i < HIST; i++)
    rx_ready_hist[i] = tx_ready_hist[i] = false;
  for (int t = 0; t < 3; t++) {
    crdt_h[t] = crdt_d[t] = CrdtState();
    crdt_warned[t] = false;
  }
  rx_pending.clear();
  rx_q.clear();
  rx_packer = rtile::Packer(rtile::RX_START_MASK, P.rx_segs);
  tx_reasm = rtile::Reassembler(rtile::Reassembler::TX);
  {
    rtile::TxCredits::Grant g;
    g.infinite = (P.tx_crdt_h == 0);
    g.hdr = P.tx_crdt_h;
    g.data = P.tx_crdt_d;
    tx_crdt = rtile::TxCredits(g, g, g, P.tx_crdt_delay);
  }
  bar_reads.clear();
  host_mem.clear();
  irq_q.clear();
  next_tag = 0x80;

  for (int i = 0; i < 10; i++)
    tick();
  dut->Rstn_i = 1;

  // R-Tile TX credit init (UG-20316 4.3.1.2.2), driven by tx_crdt in tick()
  for (int i = 0; i < 1000 && !tx_crdt.init_done(); i++)
    tick();
  if (!tx_crdt.init_done())
    printf("[SIM] WARNING: TX credit init did not finish\n");

  // Let the DUT finish its RX credit init
  for (int i = 0; i < 100; i++)
    tick();
  memset(&st, 0, sizeof(st));
  printf("[SIM] Reset done @%lu. RX credits granted by DUT: P h=%s d=%s | "
         "NP h=%s d=%s | CPL h=%s d=%s  (%s)\n",
         cycle, crdt_str(crdt_h[0]), crdt_str(crdt_d[0]), crdt_str(crdt_h[1]),
         crdt_str(crdt_d[1]), crdt_str(crdt_h[2]), crdt_str(crdt_d[2]),
         P.crdt_count ? "enforced" : "not enforced");
}

//=============================================================================
// Host CPU MMIO
//=============================================================================
// Posted BAR write as the CPU issues it: an 8-byte store is a 2-DW MWr
// (BE F/F), a 4-byte store a 1-DW MWr (First BE F, Last BE 0, payload DW0).
static Tlp make_bar_mwr(uint32_t addr, uint64_t data, int len_dw) {
  Tlp t;
  t.hdr[3] = (0b011u << 29) | (0b00000u << 24) | (uint32_t)len_dw;
  t.hdr[2] = (0x0100u << 16) | (len_dw == 1 ? 0x0Fu : 0xFFu);
  t.hdr[1] = 0;
  t.hdr[0] = addr & ~3u;
  t.payload.push_back((uint32_t)data);
  if (len_dw == 2)
    t.payload.push_back((uint32_t)(data >> 32));
  t.cls = TC_P;
  t.data_bytes = len_dw * 4;
  t.what = len_dw == 1 ? "MWr32(BAR)" : "MWr(BAR)";
  return t;
}

static void host_mmio_write(uint32_t addr, uint64_t data, int len_dw = 2) {
  st.bar_wr++;
  rx_pending.push_back({cycle + P.h2d, make_bar_mwr(addr, data, len_dw)});
  // Posted: the CPU only spends wr_gap cycles before its next access
  for (int i = 0; i < P.wr_gap; i++)
    tick();
}

// Non-posted BAR read of len_dw DWs (1 = readl, 2 = readq). Returns the first
// two DWs of the completion data.
static uint64_t host_mmio_read(uint32_t addr, int len_dw = 2) {
  st.bar_rd++;
  uint8_t tag = next_tag++;
  if (next_tag < 0x80)
    next_tag = 0x80;
  BarRead br;
  br.tag = tag;
  br.addr = addr & ~3u;
  br.bytes_total = len_dw * 4;
  bar_reads[tag] = br;

  Tlp t;
  t.hdr[3] = (0b001u << 29) | (0b00000u << 24) | (uint32_t)len_dw;
  t.hdr[2] =
      (0x0100u << 16) | ((uint32_t)tag << 8) | (len_dw == 1 ? 0x0Fu : 0xFFu);
  t.hdr[1] = 0;
  t.hdr[0] = addr & ~3u;
  t.cls = TC_NP;
  t.what = len_dw == 1 ? "MRd32(BAR)" : "MRd(BAR)";
  rx_pending.push_back({cycle + P.h2d, t});

  // CPU stalls until the completion arrives (or the root complex times out)
  uint64_t start = cycle;
  while (!bar_reads[tag].done && cycle - start < (uint64_t)P.cto)
    tick();
  uint64_t v;
  if (!bar_reads[tag].done) {
    st.cto++;
    printf("[SIM] COMPLETION TIMEOUT: BAR read addr=0x%04x tag=0x%02x "
           "@%lu -> all-ones (on hardware: CTO, AER, possible host hang)\n",
           addr, tag, cycle);
    v = ~0ULL;
  } else {
    v = ((uint64_t)bar_reads[tag].dw[1] << 32) | bar_reads[tag].dw[0];
    for (int i = 0; i < P.d2h; i++) // completion travels back to the CPU
      tick();
  }
  bar_reads.erase(tag);
  return v;
}

// Wait until the QW at iova differs from old (a DMA write landed)
static bool host_mem_wait(uint64_t iova, uint64_t old, uint64_t timeout,
                          uint64_t &at) {
  uint64_t start = cycle;
  auto val = [&]() { return host_mem.count(iova) ? host_mem[iova] : 0; };
  while (val() == old && cycle - start < timeout)
    tick();
  if (val() == old)
    return false;
  at = cycle;
  return true;
}

// Wait until an interrupt message reaches the host (or timeout)
static bool host_irq_wait(uint64_t timeout, Irq &out) {
  uint64_t start = cycle;
  while (irq_q.empty() && cycle - start < timeout)
    tick();
  if (irq_q.empty())
    return false;
  out = irq_q.front();
  irq_q.pop_front();
  return true;
}

//=============================================================================
// Socket protocol
//=============================================================================
static int server_fd = -1;
static volatile bool running = true;

static void signal_handler(int) {
  running = false;
  if (server_fd >= 0)
    shutdown(server_fd, SHUT_RDWR); // unblock accept()
}

static void handle_request(const SimRequest &req, SimResponse &resp) {
  resp.status = SIM_OK;
  resp.data = 0;
  uint64_t iova = req.offset | ((uint64_t)(req.reserved[0]) << 32);

  switch (req.cmd) {
  case SIM_CMD_READ64:
    resp.data = host_mmio_read(req.offset);
    break;
  case SIM_CMD_WRITE64:
    host_mmio_write(req.offset, req.data);
    break;
  case SIM_CMD_READ32:
    resp.data = host_mmio_read(req.offset, 1) & 0xFFFFFFFFu;
    break;
  case SIM_CMD_WRITE32:
    host_mmio_write(req.offset, req.data & 0xFFFFFFFFu, 1);
    break;
  case SIM_CMD_MEM_WAIT: {
    uint64_t at = 0;
    if (host_mem_wait(iova, req.data,
                      req.reserved[1] ? req.reserved[1] : 500000, at))
      resp.data = at;
    else
      resp.status = SIM_ERR_TIMEOUT;
    break;
  }
  case SIM_CMD_IRQ_WAIT: {
    Irq irq;
    if (host_irq_wait(req.offset ? req.offset : 500000, irq)) {
      resp.data = irq.cycle;
      resp.reserved = irq.data;
    } else {
      resp.status = SIM_ERR_TIMEOUT;
    }
    break;
  }
  case SIM_CMD_RESET:
    reset();
    break;
  case SIM_CMD_STATUS:
    resp.data = cycle;
    break;
  case SIM_CMD_EXIT:
    running = false;
    break;
  case SIM_CMD_DMA_MAP:
    for (uint64_t off = 0; off < req.data; off += 8)
      if (!host_mem.count(iova + off))
        host_mem[iova + off] = 0;
    resp.data = req.data;
    break;
  case SIM_CMD_DMA_UNMAP:
    break;
  case SIM_CMD_DMA_READ:
    resp.data = host_mem.count(iova) ? host_mem[iova] : 0xDEADDEADDEADDEADULL;
    break;
  case SIM_CMD_DMA_WRITE:
    host_mem[iova] = req.data;
    break;
  default:
    resp.status = SIM_ERR_BADCMD;
    break;
  }
}

static void usage(const char *p) {
  Params d;
  printf("Usage: %s [-v] [-s socket] [options]\n", p);
  printf("  -rx_rl N    RX readyLatency          (default %d, R-Tile)\n",
         d.rx_rl);
  printf("  -tx_rl N    TX readyLatency          (default %d, R-Tile)\n",
         d.tx_rl);
  printf("  -segs N     max RX TLP starts/cycle  (default %d, R-Tile max 3)\n",
         d.rx_segs);
  printf("  -cplsplit N host CplD splitting: 0 every RCB multiple (default),\n"
         "              1 random RCB multiples, 2 whole request (<= MPS)\n");
  printf("  -rcb N      read completion boundary (default %d bytes)\n", d.rcb);
  printf("  -mps N      max payload size         (default %d bytes)\n", d.mps);
  printf("  -mrrs N     max read request size    (default %d bytes)\n", d.mrrs);
  printf("  -seed N     random seed              (default %u)\n", d.seed);
  printf("  -cpl N      DMA read completion lat. (default %d cycles)\n",
         d.cpl_lat);
  printf("  -h2d N      host->device MMIO lat.   (default %d cycles)\n", d.h2d);
  printf("  -d2h N      device->host cpl lat.    (default %d cycles)\n", d.d2h);
  printf("  -wgap N     CPU cycles per MMIO wr   (default %d cycles)\n",
         d.wr_gap);
  printf("  -cto N      BAR read timeout         (default %d cycles)\n", d.cto);
  printf("  -txbp PCT   TX backpressure percent  (default %d)\n", d.tx_bp_pct);
  printf("  -nocrdt     do not enforce RX credits\n");
  printf("  -txcrdt H D TX credits per type granted by the R-Tile: H header,\n"
         "              D data (16 B); default infinite\n");
  printf(
      "  -txcrdt_delay N  cycles until TX credits are returned (default %d)\n",
      d.tx_crdt_delay);

  printf("  -ideal      old idealised model (rl=0, 1 seg, short latencies)\n");
}

int main(int argc, char **argv) {
  const char *socket_path = SIM_SOCKET_PATH;
  for (int i = 1; i < argc; i++) {
    auto num = [&](int &v) {
      if (i + 1 < argc)
        v = atoi(argv[++i]);
    };
    if (!strcmp(argv[i], "-v"))
      verbose = true;
    else if (!strcmp(argv[i], "-s") && i + 1 < argc)
      socket_path = argv[++i];
    else if (!strcmp(argv[i], "-rx_rl"))
      num(P.rx_rl);
    else if (!strcmp(argv[i], "-tx_rl"))
      num(P.tx_rl);
    else if (!strcmp(argv[i], "-segs"))
      num(P.rx_segs);
    else if (!strcmp(argv[i], "-cplsplit"))
      num(P.cpl_split);
    else if (!strcmp(argv[i], "-rcb"))
      num(P.rcb);
    else if (!strcmp(argv[i], "-mps"))
      num(P.mps);
    else if (!strcmp(argv[i], "-mrrs"))
      num(P.mrrs);
    else if (!strcmp(argv[i], "-seed")) {
      int v = (int)P.seed;
      num(v);
      P.seed = (unsigned)v;
    } else if (!strcmp(argv[i], "-cpl"))
      num(P.cpl_lat);
    else if (!strcmp(argv[i], "-h2d"))
      num(P.h2d);
    else if (!strcmp(argv[i], "-d2h"))
      num(P.d2h);
    else if (!strcmp(argv[i], "-wgap"))
      num(P.wr_gap);
    else if (!strcmp(argv[i], "-cto"))
      num(P.cto);
    else if (!strcmp(argv[i], "-txbp"))
      num(P.tx_bp_pct);
    else if (!strcmp(argv[i], "-nocrdt"))
      P.crdt_count = false;
    else if (!strcmp(argv[i], "-txcrdt")) {
      num(P.tx_crdt_h);
      num(P.tx_crdt_d);
    } else if (!strcmp(argv[i], "-txcrdt_delay"))
      num(P.tx_crdt_delay);

    else if (!strcmp(argv[i], "-ideal")) {
      P.rx_rl = 0;
      P.tx_rl = 0;
      P.rx_segs = 1;
      P.cpl_lat = 9;
      P.h2d = P.d2h = 1;
      P.wr_gap = 10;
      P.crdt_count = false;
    } else {
      usage(argv[0]);
      return (!strcmp(argv[i], "-h")) ? 0 : 1;
    }
  }
  if (P.rx_rl >= HIST || P.tx_rl >= HIST || P.rx_segs < 1 || P.rx_segs > 4) {
    fprintf(stderr, "bad parameters\n");
    return 1;
  }

  Verilated::commandArgs(argc, argv);
  dut = new Vaxi_bridge_hw;
  RxSeg segs[4] = {RX_SEG(0), RX_SEG(1), RX_SEG(2), RX_SEG(3)};
  for (int s = 0; s < 4; s++)
    rx_seg[s] = segs[s];
  TxSeg txs[4] = {TX_SEG(0), TX_SEG(1), TX_SEG(2), TX_SEG(3)};
  for (int s = 0; s < 4; s++)
    tx_seg[s] = txs[s];
  limits.mps = P.mps;
  limits.mrrs = P.mrrs;
  limits.rcb = P.rcb;

  printf("[SIM] PCIe-AXI co-sim (top = axi_bridge_hw, R-Tile model)\n");
  printf("[SIM] rx_rl=%d tx_rl=%d segs=%d cpl=%d h2d=%d d2h=%d wgap=%d "
         "cto=%d txbp=%d%% credits=%s\n",
         P.rx_rl, P.tx_rl, P.rx_segs, P.cpl_lat, P.h2d, P.d2h, P.wr_gap, P.cto,
         P.tx_bp_pct, P.crdt_count ? "enforced" : "off");
  printf("[SIM] mps=%d mrrs=%d rcb=%d cplsplit=%d seed=%u\n", P.mps, P.mrrs,
         P.rcb, P.cpl_split, P.seed);
  if (P.tx_crdt_h)
    printf("[SIM] TX credits per type: %d header, %d data, returned after %d "
           "cycles\n",
           P.tx_crdt_h, P.tx_crdt_d, P.tx_crdt_delay);
  else
    printf("[SIM] TX credits: infinite\n");

  signal(SIGINT, signal_handler);
  signal(SIGTERM, signal_handler);

  server_fd = socket(AF_UNIX, SOCK_STREAM, 0);
  if (server_fd < 0) {
    perror("socket");
    return 1;
  }
  unlink(socket_path);
  struct sockaddr_un addr;
  memset(&addr, 0, sizeof(addr));
  addr.sun_family = AF_UNIX;
  strncpy(addr.sun_path, socket_path, sizeof(addr.sun_path) - 1);
  if (bind(server_fd, (struct sockaddr *)&addr, sizeof(addr)) < 0 ||
      listen(server_fd, 1) < 0) {
    perror("bind/listen");
    close(server_fd);
    return 1;
  }

  reset();
  printf("[SIM] Ready, waiting for connections...\n");
  fflush(stdout);

  while (running) {
    int client_fd = accept(server_fd, NULL, NULL);
    if (client_fd < 0)
      continue;
    while (running) {
      SimRequest req;
      ssize_t n = read(client_fd, &req, sizeof(req));
      if (n != (ssize_t)sizeof(req))
        break;
      SimResponse resp;
      handle_request(req, resp);
      if (write(client_fd, &resp, sizeof(resp)) != (ssize_t)sizeof(resp))
        break;
    }
    close(client_fd);
    print_stats("client disconnected");
    fflush(stdout);
  }

  close(server_fd);
  unlink(socket_path);
  print_stats("exit");
  delete dut;
  return 0;
}
