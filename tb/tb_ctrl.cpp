// ddr4_ctrl Unit Test
//
// The controller alone against the PHY + DDR4 model (tb/ddr4_model.h), with
// random line requests in a small address space so that every timing rule
// is exercised: row misses in one bank (tRAS, tRC, tRP), hits in one bank
// group (tCCD_L), write / read turnarounds (tWTR_S/L, tRTW), refresh under
// load. Read data is checked against a shadow memory in request order.
// Usage: Vddr4_ctrl [wlat] (default 2, the hardware value)

#include "Vddr4_ctrl.h"
#include "ddr4_model.h"
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <map>
#include <verilated.h>

static Vddr4_ctrl *dut;
static ddr4::Model M;
static int pass = 0, fail = 0;
static uint64_t cyc = 0;

static void check(const char *name, bool ok) {
  printf("  [%s] %s\n", ok ? "OK" : "X", name);
  if (ok)
    pass++;
  else
    fail++;
}

// One afi cycle: rising edge, then the model (outputs of this cycle,
// inputs for the next edge)
static void cycle() {
  dut->afi_clk = 0;
  dut->eval();
  dut->afi_clk = 1;
  dut->eval();
  M.afi_edge(dut);
  dut->eval();
  cyc++;
}

struct Req {
  bool write;
  int bg, ba, row, col;
  std::array<uint64_t, 8> d;
  uint64_t mask;
};
using Line = std::array<uint64_t, 8>;
static std::map<uint64_t, Line> shadow;
struct Exp {
  Line d;
  bool timeout;
};
static std::deque<Exp> expq;
static uint64_t rsp_n = 0, rsp_bad = 0, rsp_order = 0;

static uint64_t rnd() {
  static uint64_t s = 0x9E3779B97F4A7C15ull;
  s ^= s << 13;
  s ^= s >> 7;
  s ^= s << 17;
  return s;
}

static uint64_t key(const Req &r) {
  return ddr4::mkkey(r.bg, r.ba, r.row, r.col << 3);
}

// Request presented on the inputs (valid until accepted)
static bool have = false;
static Req cur;
static bool drop_next = false;

static void present(const Req &r) {
  cur = r;
  have = true;
  dut->req_valid = 1;
  dut->req_port = 1;
  dut->req_write = r.write;
  dut->req_bg = r.bg;
  dut->req_ba = r.ba;
  dut->req_row = r.row;
  dut->req_col = r.col;
  for (int q = 0; q < 8; q++) {
    dut->req_data[2 * q] = (uint32_t)r.d[q];
    dut->req_data[2 * q + 1] = (uint32_t)(r.d[q] >> 32);
  }
  dut->req_mask = r.mask;
}

// Accepted at this edge: update the shadow / expected queue
static void accepted() {
  uint64_t k = key(cur);
  if (!shadow.count(k))
    shadow[k].fill(0xA5A5A5A5A5A5A5A5ull);
  if (cur.write) {
    Line &l = shadow[k];
    for (int b = 0; b < 64; b++)
      if ((cur.mask >> b) & 1) {
        int q = b / 8, sh = 8 * (b % 8);
        l[q] = (l[q] & ~(0xFFull << sh)) | (cur.d[q] & (0xFFull << sh));
      }
  } else {
    Exp e;
    e.timeout = drop_next;
    if (drop_next) {
      M.drop_next_read = true;
      e.d.fill(~0ull);
    } else
      e.d = shadow[k];
    drop_next = false;
    expq.push_back(e);
  }
  have = false;
  dut->req_valid = 0;
}

static void collect() {
  if (!dut->rsp_valid)
    return;
  rsp_n++;
  if (expq.empty()) {
    rsp_order++;
    return;
  }
  Exp e = expq.front();
  expq.pop_front();
  bool ok = (bool)dut->rsp_timeout == e.timeout;
  for (int q = 0; q < 8; q++) {
    uint64_t v = (uint64_t)dut->rsp_data[2 * q] |
                 ((uint64_t)dut->rsp_data[2 * q + 1] << 32);
    ok &= v == e.d[q];
  }
  if (!ok) {
    if (rsp_bad < 5)
      printf("    read %llu wrong (timeout %d, expected %d)\n",
             (unsigned long long)rsp_n, dut->rsp_timeout, e.timeout);
    rsp_bad++;
  }
}

// Run until all requests are out and all reads are back
static bool drain(uint64_t max) {
  for (uint64_t i = 0; i < max; i++) {
    bool fire = have && dut->req_ready;
    cycle();
    if (fire)
      accepted();
    collect();
    if (!have && expq.empty() && dut->idle)
      return true;
  }
  return false;
}

// Issue n requests from gen(); returns afi cycles taken (to idle)
template <class G> static uint64_t run(int n, G gen) {
  uint64_t c0 = cyc;
  int sent = 0;
  while (sent < n || have) {
    if (!have && sent < n) {
      present(gen(sent));
      sent++;
    }
    bool fire = have && dut->req_ready;
    cycle();
    if (fire)
      accepted();
    collect();
    if (cyc - c0 > 100ull * n + 10000)
      break;
  }
  drain(100000);
  return cyc - c0;
}

static Req mk(bool w, int bg, int ba, int row, int col) {
  Req r;
  r.write = w;
  r.bg = bg;
  r.ba = ba;
  r.row = row;
  r.col = col;
  for (int q = 0; q < 8; q++)
    r.d[q] = rnd();
  r.mask = (rnd() & 7) ? ~0ull : rnd();
  return r;
}

int main(int argc, char **argv) {
  Verilated::commandArgs(argc, argv);
  dut = new Vddr4_ctrl;
  M.wlat = argc > 1 ? atoi(argv[1]) : 2;
  dut->afi_wlat = M.wlat;
  printf("=== ddr4_ctrl unit test (afi_wlat %d) ===\n", M.wlat);

  dut->afi_reset_n = 0;
  dut->afi_clk = 0;
  dut->eval();
  dut->afi_clk = 1;
  dut->eval();
  dut->afi_reset_n = 1;
  for (int i = 0; i < 60; i++)
    cycle();

  printf("Test 1: calibration\n");
  check("ready after calibration", dut->ready);
  check("wlat captured", dut->wlat_o == M.wlat);

  printf("Test 2: streams in one open row\n");
  {
    // Writes then reads, rotating bank groups: one column per cycle
    uint64_t cw =
        run(2048, [](int i) { return mk(true, i & 3, 0, 5, (i >> 2) & 0x7F); });
    uint64_t cr = run(
        2048, [](int i) { return mk(false, i & 3, 0, 5, (i >> 2) & 0x7F); });
    printf("    2048 lines: write %llu, read %llu afi cycles\n",
           (unsigned long long)cw, (unsigned long long)cr);
    check("write stream ~1 cycle per line", cw < 2048 * 1.2 + 200);
    check("read stream ~1 cycle per line", cr < 2048 * 1.2 + 200);
    // One bank group: tCCD_L (2 cycles per column)
    uint64_t cl = run(512, [](int i) {
      return mk(i & 1 ? false : true, 2, 1, 7, (i >> 1) & 0x7F);
    });
    printf("    512 lines in one bank group, write/read mixed: %llu cycles\n",
           (unsigned long long)cl);
  }

  printf("Test 3: random traffic (4 rows x 16 banks x 8 columns)\n");
  for (int seg = 0; seg < 40; seg++) {
    int wr_pct = (int)(rnd() % 101), bgs = 1 + (int)(rnd() % 4),
        bas = 1 + (int)(rnd() % 4), rows = 1 + (int)(rnd() % 4);
    run(1000, [&](int) {
      return mk((int)(rnd() % 100) < wr_pct, (int)(rnd() % bgs),
                (int)(rnd() % bas), (int)(rnd() % rows) * 4099 & 0xFFFF,
                (int)(rnd() % 8) * 9 & 0x7F);
    });
  }
  check("all reads returned", expq.empty());
  check("read data = shadow memory, in order", rsp_bad == 0 && rsp_order == 0);
  printf("    %llu reads checked, %d writes, %d reads at the model\n",
         (unsigned long long)rsp_n, M.writes, M.reads);

  printf("Test 4: read timeout\n");
  {
    uint64_t bad0 = rsp_bad;
    run(4, [](int i) { return mk(i < 2, 0, 0, 3, i & 1); });
    drop_next = true;
    run(1, [](int) { return mk(false, 0, 0, 3, 0); });
    run(2, [](int) { return mk(false, 0, 0, 3, 1); });
    check("timeout answered with all ones, later reads correct",
          rsp_bad == bad0 && expq.empty());
  }

  printf("Test 5: DDR4 rules\n");
  printf("    refreshes %d (REFCNT %u), longest gap %lld ck (tREFI %lld)\n",
         M.refs, dut->refcnt, (long long)M.max_ref_gap, (long long)ddr4::tREFI);
  check("refreshes counted", M.refs > 10 && (uint32_t)M.refs == dut->refcnt);
  check("refresh interval <= tREFI", M.max_ref_gap <= ddr4::tREFI);
  check("no timing / protocol violation", M.violations == 0);

  printf("=== Results: %d passed, %d failed ===\n", pass, fail);
  delete dut;
  return fail ? 1 : 0;
}
