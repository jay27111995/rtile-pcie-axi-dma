// ddr_test Unit Test
//
// AFI-level model of the EMIF hard PHY (PHY-only mode, quarter rate) and a
// DDR4 device behind it (docs/ddr.md):
//   * calibration: afi_cal_success after CAL_CYCLES, afi_wlat = WLAT; no
//     command allowed before
//   * every command is decoded per slot at memory-clock time and checked:
//     ACT on a closed bank (tRP, tRC, tRRD, tRFC), RD / WR on the open row
//     after tRCD with BL8 and an aligned column, PRE after tRAS / write
//     recovery / tRTP, REF with all banks closed, refresh interval <= tREFI
//   * write data: afi_wdata_valid exactly WLAT cycles after WR, DQS burst
//     with a one-clock preamble, ODT during the write; data stored per
//     bank / row / column
//   * read: afi_rdata_en_full with the RD command, data returned RLAT
//     cycles later with afi_rdata_valid
// Clocks: core 2 ns (500 MHz), afi 3 ns (333 MHz), stepped every 0.5 ns.

#include "Vddr_test.h"
#include <array>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <map>
#include <string>
#include <verilated.h>

static Vddr_test *dut;
static int pass = 0, fail = 0;

static void check(const char *name, bool ok) {
  printf("  [%s] %s\n", ok ? "OK" : "X", name);
  if (ok)
    pass++;
  else
    fail++;
}

//-----------------------------------------------------------------------------
// PHY + DDR4 model
//-----------------------------------------------------------------------------
static const int WLAT = 3, RLAT = 9, CAL_CYCLES = 40;
// DDR4-2666 in memory clocks (0.75 ns), preset values rounded up
static const int64_t tRCD = 18, tRP = 18, tRAS = 43, tRC = 61, tRTP = 10,
                     tWR = 20, CWL = 16, tRFC = 467, tREFI = 10400, tRRD = 4;
static const int64_t NEVER = -1000000000;

struct Bank {
  bool open = false;
  int row = 0;
  int64_t t_act = NEVER, t_pre = NEVER, t_rd = NEVER, t_wr = NEVER;
};
static Bank bank[16];
static int64_t t_ref = NEVER, t_last_act = NEVER, max_ref_gap = 0;
static int refs = 0;
static std::map<uint64_t, std::array<uint64_t, 8>> mem;
static int violations = 0;
static uint64_t afi_cyc = 0;
static uint32_t prev_dqs = 0;
static bool prev_wr_odt = false;
static bool drop_next_read = false;

struct Pend {
  uint64_t cyc;
  uint64_t key;
  bool drop;
};
static std::deque<Pend> pw, pr;

static void violation(const char *what, int64_t t) {
  if (violations < 10)
    printf("    VIOLATION @ck %lld: %s\n", (long long)t, what);
  violations++;
}

static uint32_t bits(const uint32_t *w, int lo, int n) {
  uint64_t v = 0;
  for (int i = 0; i < n; i++)
    v |= (uint64_t)((w[(lo + i) / 32] >> ((lo + i) % 32)) & 1) << i;
  return (uint32_t)v;
}

static uint64_t mkkey(int bg, int ba, int row, int col) {
  return ((uint64_t)bg << 30) | ((uint64_t)ba << 28) | ((uint64_t)row << 10) |
         (uint64_t)col;
}

static void decode(int slot) {
  int64_t t = (int64_t)afi_cyc * 4 + slot;
  if (afi_cyc < (uint64_t)CAL_CYCLES) {
    violation("command before calibration", t);
    return;
  }
  bool act = !((dut->afi_act_n >> slot) & 1);
  uint32_t a = bits(dut->afi_addr.data(), slot * 17, 17);
  int ba = (dut->afi_ba >> (slot * 2)) & 3,
      bg = (dut->afi_bg >> (slot * 2)) & 3;
  Bank &b = bank[bg * 4 + ba];
  if (act) {
    if (b.open)
      violation("ACT on an open bank", t);
    if (t - b.t_pre < tRP)
      violation("ACT before tRP", t);
    if (t - b.t_act < tRC)
      violation("ACT before tRC", t);
    if (t - t_ref < tRFC)
      violation("ACT before tRFC", t);
    if (t - t_last_act < tRRD)
      violation("ACT before tRRD", t);
    b.open = true;
    b.row = a;
    b.t_act = t;
    t_last_act = t;
    return;
  }
  int cmd = (a >> 14) & 7;
  bool a10 = (a >> 10) & 1, a12 = (a >> 12) & 1;
  if (cmd == 5 || cmd == 4) { // RD / WR
    if (!b.open)
      violation("RD/WR on a closed bank", t);
    if (t - b.t_act < tRCD)
      violation("RD/WR before tRCD", t);
    if ((a & 7) != 0 || !a12 || a10)
      violation("RD/WR: column not aligned, not BL8 or auto-precharge", t);
    uint64_t key = mkkey(bg, ba, b.row, a & 0x3FF);
    if (cmd == 4) {
      b.t_wr = t;
      if ((dut->afi_odt & 0xF) != 0xF)
        violation("WR without ODT", t);
      pw.push_back({afi_cyc + WLAT, key, false});
    } else {
      b.t_rd = t;
      if (slot != 0 || dut->afi_rdata_en_full != 0xF)
        violation("RD without afi_rdata_en_full", t);
      pr.push_back({afi_cyc + RLAT, key, drop_next_read});
      drop_next_read = false;
    }
  } else if (cmd == 2) { // PRE
    for (int i = 0; i < 16; i++) {
      if (!a10 && i != bg * 4 + ba)
        continue;
      Bank &p = bank[i];
      if (p.open) {
        if (t - p.t_act < tRAS)
          violation("PRE before tRAS", t);
        if (t - p.t_wr < CWL + 4 + tWR)
          violation("PRE before write recovery", t);
        if (t - p.t_rd < tRTP)
          violation("PRE before tRTP", t);
      }
      p.open = false;
      p.t_pre = t;
    }
  } else if (cmd == 1) { // REF
    for (int i = 0; i < 16; i++) {
      if (bank[i].open)
        violation("REF with an open bank", t);
      if (t - bank[i].t_pre < tRP)
        violation("REF before tRP", t);
    }
    if (t - t_ref < tRFC)
      violation("REF before tRFC", t);
    if (t_ref != NEVER && t - t_ref > max_ref_gap)
      max_ref_gap = t - t_ref;
    t_ref = t;
    refs++;
  } else if (cmd != 7) {
    violation("unexpected command (MRS / ZQ)", t);
  }
}

// Called right after an afi_clk rising edge: outputs are the AFI values of
// cycle afi_cyc; inputs set here are sampled at the next edge
static void afi_edge() {
  for (int s = 0; s < 4; s++)
    if (!((dut->afi_cs_n >> s) & 1))
      decode(s);
  // Write data
  uint32_t wv = dut->afi_wdata_valid & 0xF, dqs = dut->afi_dqs_burst & 0xF;
  if (!pw.empty() && pw.front().cyc == afi_cyc) {
    if (wv != 0xF || dqs != 0xF)
      violation("write data not WLAT after WR", (int64_t)afi_cyc * 4);
    if ((prev_dqs & 0x8) == 0)
      violation("no DQS preamble", (int64_t)afi_cyc * 4);
    std::array<uint64_t, 8> d;
    const uint32_t *w = dut->afi_wdata.data();
    for (int q = 0; q < 8; q++)
      d[q] = (uint64_t)bits(w, q * 72, 32) |
             ((uint64_t)bits(w, q * 72 + 32, 32) << 32);
    mem[pw.front().key] = d;
    pw.pop_front();
  } else if (wv != 0) {
    violation("afi_wdata_valid without a write", (int64_t)afi_cyc * 4);
  }
  prev_dqs = dqs;
  (void)prev_wr_odt;
  if (dut->afi_rdata_en_full != 0 && (dut->afi_cs_n & 1))
    violation("afi_rdata_en_full without RD", (int64_t)afi_cyc * 4);
  // Read data for the next cycle
  dut->afi_rdata_valid = 0;
  if (!pr.empty() && pr.front().cyc == afi_cyc + 1) {
    Pend p = pr.front();
    pr.pop_front();
    if (!p.drop) {
      auto it = mem.find(p.key);
      std::array<uint64_t, 8> d;
      for (int q = 0; q < 8; q++)
        d[q] = it != mem.end() ? it->second[q] : 0xA5A5A5A5A5A5A5A5ull;
      uint32_t *w = dut->afi_rdata.data();
      for (int i = 0; i < 18; i++)
        w[i] = 0;
      for (int q = 0; q < 8; q++)
        for (int i = 0; i < 64; i++)
          if ((d[q] >> i) & 1)
            w[(q * 72 + i) / 32] |= 1u << ((q * 72 + i) % 32);
      dut->afi_rdata_valid = 0xF;
    }
  }
  afi_cyc++;
  dut->afi_cal_success = afi_cyc >= (uint64_t)CAL_CYCLES;
  dut->local_cal_success = dut->afi_cal_success;
}

//-----------------------------------------------------------------------------
// Clocks and host access
//-----------------------------------------------------------------------------
static uint64_t step_n = 0;

// One 0.5 ns step; returns true after a core rising edge
static bool step() {
  step_n++;
  bool core_t = (step_n % 2) == 0, afi_t = (step_n % 3) == 0;
  if (core_t)
    dut->clk = !dut->clk;
  if (afi_t)
    dut->afi_clk = !dut->afi_clk;
  dut->eval();
  if (afi_t && dut->afi_clk && dut->afi_reset_n) {
    afi_edge();
    dut->eval();
  }
  return core_t && dut->clk;
}

static void core_cycle() {
  while (!step()) {
  }
}

static void core_cycles(int n) {
  for (int i = 0; i < n; i++)
    core_cycle();
}

static void wr(uint32_t a, uint64_t d) {
  dut->s_axi_awaddr = a;
  dut->s_axi_wdata = d;
  dut->s_axi_wstrb = 0xFF;
  dut->s_axi_awvalid = 1;
  dut->s_axi_wvalid = 1;
  dut->s_axi_bready = 1;
  for (;;) {
    bool f = dut->s_axi_awready && dut->s_axi_wready;
    core_cycle();
    if (f)
      break;
  }
  dut->s_axi_awvalid = 0;
  dut->s_axi_wvalid = 0;
  for (;;) {
    bool b = dut->s_axi_bvalid;
    core_cycle();
    if (b)
      break;
  }
  dut->s_axi_bready = 0;
}

static uint64_t rd(uint32_t a) {
  dut->s_axi_araddr = a;
  dut->s_axi_arvalid = 1;
  dut->s_axi_rready = 1;
  for (;;) {
    bool f = dut->s_axi_arready;
    core_cycle();
    if (f)
      break;
  }
  dut->s_axi_arvalid = 0;
  uint64_t v = 0;
  for (;;) {
    bool r = dut->s_axi_rvalid;
    v = dut->s_axi_rdata;
    core_cycle();
    if (r)
      break;
  }
  dut->s_axi_rready = 0;
  return v;
}

static bool wait_idle(int max_us) {
  for (int i = 0; i < max_us; i++) {
    if (!((rd(0x000) >> 8) & 1))
      return true;
    core_cycles(500);
  }
  return false;
}

// Same pattern as ddr_test.sv
static uint64_t pat(uint32_t idx, int lane, uint64_t seed) {
  uint32_t l = lane;
  uint32_t hi = idx ^ (uint32_t)(seed >> 32) ^ (l * 0x11111111u);
  uint32_t lo =
      ~((idx << 16) | (idx >> 16)) ^ (uint32_t)seed ^ (l * 0x01010101u);
  return ((uint64_t)hi << 32) | lo;
}

static uint64_t idx_key(uint32_t idx) {
  return mkkey(idx & 3, (idx >> 9) & 3, (idx >> 11) & 0xFFFF,
               ((idx >> 2) & 0x7F) << 3);
}

static uint32_t addr_reg(int col, int bg, int ba, int row) {
  return (uint32_t)col | (bg << 7) | (ba << 9) | ((uint32_t)row << 11);
}

int main(int argc, char **argv) {
  Verilated::commandArgs(argc, argv);
  dut = new Vddr_test;
  dut->rst_n = 0;
  dut->afi_reset_n = 0;
  dut->afi_wlat = WLAT;
  dut->pll_locked = 1;
  dut->local_reset_done = 1;
  for (int i = 0; i < 40; i++)
    step();
  dut->rst_n = 1;
  dut->afi_reset_n = 1;

  printf("Test 1: status before / after calibration\n");
  core_cycles(10);
  uint64_t s0 = rd(0x000);
  check("not ready before calibration",
        ((s0 >> 6) & 1) == 0 && ((s0 >> 4) & 1) == 0);
  bool rdy = false;
  for (int i = 0; i < 200 && !rdy; i++) {
    core_cycles(10);
    rdy = (rd(0x000) >> 6) & 1;
  }
  uint64_t s1 = rd(0x000);
  check("ready after calibration (cal_success, precharge all)",
        rdy && ((s1 >> 4) & 1));
  check("afi_wlat in STATUS", ((s1 >> 16) & 0x3F) == (uint64_t)WLAT);
  check("pll_locked / reset_done / local_cal_success", (s1 & 0x7) == 0x7);

  printf("Test 2: single bursts at corner addresses\n");
  struct A {
    int col, bg, ba, row;
  } as[] = {{0, 0, 0, 0},
            {127, 3, 3, 0x1FFFF},
            {5, 2, 1, 0x0ABCD},
            {64, 1, 2, 0x10000}};
  for (int n = 0; n < 4; n++) {
    for (int q = 0; q < 8; q++)
      wr(0x100 + 8 * q,
         0x1000000000000000ull * (n + 1) + 0x0101010101ull * q + n);
    wr(0x010, addr_reg(as[n].col, as[n].bg, as[n].ba, as[n].row));
    wr(0x008, 1);
    check("write done", wait_idle(100));
  }
  bool all = true, in_mem = true;
  for (int n = 0; n < 4; n++) {
    wr(0x010, addr_reg(as[n].col, as[n].bg, as[n].ba, as[n].row));
    wr(0x008, 2);
    wait_idle(100);
    auto it = mem.find(mkkey(as[n].bg, as[n].ba, as[n].row, as[n].col << 3));
    for (int q = 0; q < 8; q++) {
      uint64_t e = 0x1000000000000000ull * (n + 1) + 0x0101010101ull * q + n;
      all &= rd(0x140 + 8 * q) == e;
      in_mem &= it != mem.end() && it->second[q] == e;
    }
  }
  check("read back = written (4 addresses)", all);
  check("model: data at the decoded bank / row / column, QW b in beat b",
        in_mem);
  check("no error in STATUS", ((rd(0x000) >> 9) & 1) == 0);

  printf("Test 3: pattern test, 3000 bursts\n");
  const uint64_t seed = 0x0123456789ABCDEFull;
  int refs0 = refs;
  wr(0x018, 3000);
  wr(0x020, 100);
  wr(0x028, seed);
  wr(0x008, 3);
  // A parameter write while busy is ignored
  wr(0x010, 0x123);
  check("parameter write ignored while busy", rd(0x010) != 0x123);
  check("pattern test done", wait_idle(2000));
  check("0 errors", rd(0x030) == 0 && ((rd(0x000) >> 9) & 1) == 0);
  check("write and read cycles counted", rd(0x040) > 3000 && rd(0x048) > 3000);
  bool pm = true;
  for (uint32_t i : {100u, 101u, 1234u, 3099u}) {
    auto it = mem.find(idx_key(i));
    for (int q = 0; q < 8; q++)
      pm &= it != mem.end() && it->second[q] == pat(i, q, seed);
  }
  check("model: pattern bursts at the linear address map", pm);
  check("refreshes issued (REFCNT and model)",
        rd(0x058) > 0 && refs - refs0 > 10);

  printf("Test 4: corrupted burst is reported\n");
  mem[idx_key(157)][3] ^= 1ull << 40;
  wr(0x008, 5);
  wait_idle(2000);
  check("1 failing burst", rd(0x030) == 1);
  check("ERRIDX = 157", rd(0x038) == 157);
  check("RBUF / EBUF lane 3 differ in bit 40",
        (rd(0x140 + 24) ^ rd(0x180 + 24)) == (1ull << 40) &&
            rd(0x180 + 24) == pat(157, 3, seed));
  check("STATUS error bit", (rd(0x000) >> 9) & 1);

  printf("Test 5: wrong seed: every burst fails\n");
  wr(0x018, 200);
  wr(0x020, 0);
  wr(0x028, seed);
  wr(0x008, 4);
  wait_idle(2000);
  wr(0x028, ~seed);
  wr(0x008, 5);
  wait_idle(2000);
  check("200 failing bursts", rd(0x030) == 200);

  printf("Test 6: read timeout\n");
  drop_next_read = true;
  wr(0x010, addr_reg(1, 0, 0, 0));
  wr(0x008, 2);
  check("job ends", wait_idle(100));
  uint64_t s6 = rd(0x000);
  check("timeout and error bits", ((s6 >> 10) & 1) && ((s6 >> 9) & 1));
  wr(0x008, 2);
  wait_idle(100);
  check("next read clears the timeout", ((rd(0x000) >> 10) & 1) == 0);

  printf("Test 7: afi_clk frequency register\n");
  core_cycles(3 << 12);
  uint64_t f = rd(0x050); // 2^12 core cycles = 4096 x 2/3 afi cycles
  printf("    AFIFREQ = %llu (expected ~2731)\n", (unsigned long long)f);
  check("AFIFREQ = 2^12 x 333/500", f >= 2725 && f <= 2736);

  printf("Test 8: DDR4 rules\n");
  printf("    refreshes %d, longest gap %lld ck (tREFI %lld)\n", refs,
         (long long)max_ref_gap, (long long)tREFI);
  check("refresh interval <= tREFI", max_ref_gap > 0 && max_ref_gap <= tREFI);
  check("no timing / protocol violation", violations == 0);

  printf("=== Results: %d passed, %d failed ===\n", pass, fail);
  delete dut;
  return fail ? 1 : 0;
}
