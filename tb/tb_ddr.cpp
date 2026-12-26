// ddr_test Unit Test
//
// AFI-level model of the EMIF hard PHY (PHY-only mode, quarter rate) and a
// DDR4 device behind it (docs/4-ddr4/spec.md):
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
#include "ddr4_model.h"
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

static ddr4::Model M; // PHY + DDR4 device (tb/ddr4_model.h)
static const int WLAT = 3;

static void afi_edge() {
  M.afi_edge(dut);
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
    auto it =
        M.mem.find(ddr4::mkkey(as[n].bg, as[n].ba, as[n].row, as[n].col << 3));
    for (int q = 0; q < 8; q++) {
      uint64_t e = 0x1000000000000000ull * (n + 1) + 0x0101010101ull * q + n;
      all &= rd(0x140 + 8 * q) == e;
      in_mem &= it != M.mem.end() && it->second[q] == e;
    }
  }
  check("read back = written (4 addresses)", all);
  check("model: data at the decoded bank / row / column, QW b in beat b",
        in_mem);
  check("no error in STATUS", ((rd(0x000) >> 9) & 1) == 0);

  printf("Test 3: pattern test, 3000 bursts\n");
  const uint64_t seed = 0x0123456789ABCDEFull;
  int refs0 = M.refs;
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
    auto it = M.mem.find(ddr4::line_key(i));
    for (int q = 0; q < 8; q++)
      pm &= it != M.mem.end() && it->second[q] == pat(i, q, seed);
  }
  check("model: pattern bursts at the linear address map", pm);
  printf("    3000 bursts: write %llu, read + check %llu afi cycles"
         " (%.2f / %.2f cycles per burst)\n",
         (unsigned long long)rd(0x040), (unsigned long long)rd(0x048),
         rd(0x040) / 3000.0, rd(0x048) / 3000.0);
  check("refreshes issued under load (REFCNT and model)",
        rd(0x058) > 0 && M.refs - refs0 >= 2);

  printf("Test 4: corrupted burst is reported\n");
  M.mem[ddr4::line_key(157)][3] ^= 1ull << 40;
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
  M.drop_next_read = true;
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

  printf("Test 9: DMA port (AXI 512-bit) into the sequencer\n");
  {
    const uint64_t DDR = 0x200000000ull;
    auto beat_qw = [](uint32_t line, int q) {
      return 0xD3A0000000000000ull | ((uint64_t)line << 16) | (uint64_t)q;
    };
    // Write burst: n beats from line l (one 64 B line per 512-bit beat)
    auto dma_wr = [&](uint32_t l, int n, uint64_t strb) {
      dut->s_dma_awaddr = DDR + (uint64_t)l * 64;
      dut->s_dma_awlen = n - 1;
      dut->s_dma_awvalid = 1;
      for (;;) {
        bool f = dut->s_dma_awready;
        core_cycle();
        if (f)
          break;
      }
      dut->s_dma_awvalid = 0;
      for (int k = 0; k < n; k++) {
        for (int q = 0; q < 8; q++) {
          uint64_t v = beat_qw(l + k, q);
          dut->s_dma_wdata[2 * q] = (uint32_t)v;
          dut->s_dma_wdata[2 * q + 1] = (uint32_t)(v >> 32);
        }
        dut->s_dma_wstrb = strb;
        dut->s_dma_wlast = k == n - 1;
        dut->s_dma_wvalid = 1;
        for (;;) {
          bool f = dut->s_dma_wready;
          core_cycle();
          if (f)
            break;
        }
      }
      dut->s_dma_wvalid = 0;
      dut->s_dma_bready = 1;
      for (;;) {
        bool b = dut->s_dma_bvalid;
        core_cycle();
        if (b)
          break;
      }
      dut->s_dma_bready = 0;
    };
    // Read burst: n beats from line l, compared with the expected data
    auto dma_rd = [&](uint32_t l, int n, bool &ok) {
      dut->s_dma_araddr = DDR + (uint64_t)l * 64;
      dut->s_dma_arlen = n - 1;
      dut->s_dma_arvalid = 1;
      for (;;) {
        bool f = dut->s_dma_arready;
        core_cycle();
        if (f)
          break;
      }
      dut->s_dma_arvalid = 0;
      dut->s_dma_rready = 1;
      int k = 0;
      for (int t = 0; t < 200000 && k < n; t++) {
        bool v = dut->s_dma_rvalid;
        if (v) {
          for (int q = 0; q < 8; q++) {
            uint64_t g = (uint64_t)dut->s_dma_rdata[2 * q] |
                         ((uint64_t)dut->s_dma_rdata[2 * q + 1] << 32);
            ok &= g == beat_qw(l + k, q);
          }
          ok &= (bool)dut->s_dma_rlast == (k == n - 1);
        }
        core_cycle();
        if (v)
          k++;
      }
      ok &= k == n;
      dut->s_dma_rready = 0;
    };
    uint64_t pw0 = rd(0x060), pr0 = rd(0x068);
    // B comes once the lines are queued (posted): wait until the
    // sequencer has written them before looking at the memory
    auto settle = [&](int nwrites) {
      int w0 = M.writes;
      for (int t = 0; t < 2000 && M.writes - w0 < nwrites; t++)
        core_cycles(10);
    };
    int w0 = M.writes;
    dma_wr(65, 3, ~0ull);
    settle(3 - (M.writes - w0));
    bool wok = true;
    for (uint32_t l = 65; l < 68; l++)
      for (int q = 0; q < 8; q++)
        for (int b = 0; b < 8; b++)
          wok &= M.get((uint64_t)l * 64 + q * 8 + b) ==
                 (uint8_t)(beat_qw(l, q) >> (8 * b));
    check("3-beat write: model memory = data", wok);
    // Partial write: only bytes with a strobe change (others stay 0xA5)
    const uint64_t strb = 0x00FF00FF00FF00F0ull;
    w0 = M.writes;
    dma_wr(50000, 1, strb); // a line no earlier test wrote
    settle(1 - (M.writes - w0));
    bool pok = true;
    for (int i = 0; i < 64; i++) {
      uint8_t exp = ((strb >> i) & 1)
                        ? (uint8_t)(beat_qw(50000, i / 8) >> (8 * (i % 8)))
                        : 0xA5;
      pok &= M.get(50000ull * 64 + i) == exp;
    }
    check("partial-strobe write uses the data mask (other bytes unchanged)",
          pok);
    bool rok = true;
    dma_rd(65, 3, rok);
    check("3-beat read = written data, rlast on the last beat", rok);
    // 20 beats: more lines than the response FIFO holds (in-flight limit)
    dma_wr(1000, 20, ~0ull);
    bool lok = true;
    dma_rd(1000, 20, lok);
    check("20-beat write + read (more than 16 lines in flight)", lok);
    // A read right after a write to the same line sees the new data
    dma_wr(2000, 1, ~0ull);
    bool ook = true;
    dma_rd(2000, 1, ook);
    check("read after write to the same line", ook);
    check("PORTWR / PORTRD count the lines",
          rd(0x060) - pw0 == 3 + 1 + 20 + 1 && rd(0x068) - pr0 == 3 + 20 + 1);

    // Core-only reset in the middle of DMA-port use (vfio resets the
    // function on every open; the EMIF afi domain keeps running): both
    // FIFO sides must restart together, no stale line may come out
    printf("Test 10: core reset while the afi domain runs\n");
    dma_wr(3000, 5, ~0ull); // FIFO pointers away from 0
    bool r0 = true;
    dma_rd(3000, 3, r0);
    dut->rst_n = 0;
    core_cycles(20);
    dut->rst_n = 1;
    core_cycles(50);
    // The BAR handshake may run one leftover job after the reset
    check("BAR side idle again after the core reset", wait_idle(200));
    bool r1 = true;
    dma_rd(3000, 5, r1);
    check("read after the core reset = data (no stale FIFO entries)", r0 && r1);
    dma_wr(3100, 17, ~0ull);
    bool r2 = true;
    dma_rd(3100, 17, r2);
    check("write + read of 17 lines after the core reset", r2);
  }

  printf("Test 8: DDR4 rules\n");
  printf("    refreshes %d, longest gap %lld ck (tREFI %lld)\n", M.refs,
         (long long)M.max_ref_gap, (long long)ddr4::tREFI);
  check("refresh interval <= tREFI",
        M.max_ref_gap > 0 && M.max_ref_gap <= ddr4::tREFI);
  check("no timing / protocol violation", M.violations == 0);

  printf("=== Results: %d passed, %d failed ===\n", pass, fail);
  delete dut;
  return fail ? 1 : 0;
}
