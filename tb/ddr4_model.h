// ddr4_model.h - AFI-level model of the EMIF hard PHY (PHY-only, quarter
// rate) and a DDR4 device behind it (docs/4-ddr4). Used by tb_ddr (top
// ddr_test) and tb_rtile (top top); both have the same AFI port names.
//
//   * calibration: afi_cal_success after cal_cycles, afi_wlat = wlat; no
//     command allowed before
//   * every command decoded per slot at memory-clock time and checked:
//     ACT on a closed bank (tRP, tRC, tRRD_S/L, tFAW, tRFC), RD / WR in slot
//     0 on the open row after tRCD with BL8 and an aligned column (tCCD_S/L,
//     tWTR_S/L, tRTW), PRE after tRAS / write
//     recovery / tRTP, REF with all banks closed, refresh interval
//   * write data exactly wlat cycles after WR with a DQS preamble and ODT;
//     afi_dm_n bit b*9+k = 0 masks byte k of beat b
//   * read: afi_rdata_en_full with RD, data rlat cycles later with
//     afi_rdata_valid; unwritten memory reads 0xA5
// Memory is stored per 64 B line (linear map of ddr_test: [1:0] bank group,
// [8:2] column, [10:9] bank, [26:11] row) with a backdoor for tests.
#pragma once
#include <array>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <map>

namespace ddr4 {

// DDR4-2666 in memory clocks (0.75 ns), preset values rounded up
static const int64_t tRCD = 18, tRP = 18, tRAS = 43, tRC = 61, tRTP = 10,
                     tWR = 20, CWL = 16, CL = 21, tRFC = 467, tREFI = 10400;
// Back-to-back rules: _S between bank groups, _L within one bank group.
// tWTR counts from the end of write data (WR + CWL + 4); tRTW is the
// read-to-write bus turnaround (CL + BL/2 + 2 - CWL)
static const int64_t tRRD_S = 4, tRRD_L = 6, tCCD_S = 4, tCCD_L = 6, tWTR_S = 3,
                     tWTR_L = 9, tFAW = 28, tRTW = CL + 4 + 2 - CWL;
static const int64_t NEVER = -1000000000;

inline uint64_t mkkey(int bg, int ba, int row, int col) {
  return ((uint64_t)bg << 30) | ((uint64_t)ba << 28) | ((uint64_t)row << 10) |
         (uint64_t)col;
}
// Key of a 64 B line (burst index) in the linear map
inline uint64_t line_key(uint32_t idx) {
  return mkkey(idx & 3, (idx >> 9) & 3, (idx >> 11) & 0xFFFF,
               ((idx >> 2) & 0x7F) << 3);
}

inline uint32_t bits(const uint32_t *w, int lo, int n) {
  uint64_t v = 0;
  for (int i = 0; i < n; i++)
    v |= (uint64_t)((w[(lo + i) / 32] >> ((lo + i) % 32)) & 1) << i;
  return (uint32_t)v;
}

struct Model {
  int wlat = 3, rlat = 9;
  uint64_t cal_cycles = 40;

  struct Bank {
    bool open = false;
    int row = 0;
    int64_t t_act = NEVER, t_pre = NEVER, t_rd = NEVER, t_wr = NEVER;
  };
  Bank bank[16];
  int64_t t_ref = NEVER, max_ref_gap = 0;
  // Last ACT / RD / WR per bank group and the last 4 ACTs (tFAW)
  int64_t bg_act[4] = {NEVER, NEVER, NEVER, NEVER};
  int64_t bg_rd[4] = {NEVER, NEVER, NEVER, NEVER};
  int64_t bg_wr[4] = {NEVER, NEVER, NEVER, NEVER};
  int64_t faw[4] = {NEVER, NEVER, NEVER, NEVER};
  int faw_i = 0;
  int refs = 0, violations = 0, writes = 0, reads = 0;
  std::map<uint64_t, std::array<uint64_t, 8>> mem;
  uint64_t afi_cyc = 0;
  uint32_t prev_dqs = 0;
  bool drop_next_read = false;

  struct Pend {
    uint64_t cyc;
    uint64_t key;
    bool drop;
    std::array<uint64_t, 8> d; // read: line at the RD command
  };
  std::deque<Pend> pw, pr;

  void violation(const char *what, int64_t t) {
    if (violations < 10)
      printf("    DDR4 VIOLATION @ck %lld: %s\n", (long long)t, what);
    violations++;
  }

  // Backdoor: byte at offset a of the 8 GB (line a / 64)
  uint8_t get(uint64_t a) {
    auto it = mem.find(line_key((uint32_t)(a >> 6)));
    if (it == mem.end())
      return 0xA5;
    return (uint8_t)(it->second[(a >> 3) & 7] >> (8 * (a & 7)));
  }
  void put(uint64_t a, uint8_t v) {
    uint64_t k = line_key((uint32_t)(a >> 6));
    if (!mem.count(k))
      mem[k].fill(0xA5A5A5A5A5A5A5A5ull);
    uint64_t &q = mem[k][(a >> 3) & 7];
    int sh = 8 * (a & 7);
    q = (q & ~(0xFFull << sh)) | ((uint64_t)v << sh);
  }

  template <class T> void decode(T *dut, int slot) {
    int64_t t = (int64_t)afi_cyc * 4 + slot;
    if (afi_cyc < cal_cycles) {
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
      for (int g = 0; g < 4; g++)
        if (t - bg_act[g] < (g == bg ? tRRD_L : tRRD_S))
          violation(g == bg ? "ACT before tRRD_L" : "ACT before tRRD_S", t);
      if (t - faw[faw_i] < tFAW)
        violation("ACT before tFAW (5th ACT)", t);
      b.open = true;
      b.row = a;
      b.t_act = t;
      bg_act[bg] = t;
      faw[faw_i] = t;
      faw_i = (faw_i + 1) % 4;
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
      if (slot != 0)
        violation("RD/WR not in slot 0", t);
      for (int g = 0; g < 4; g++) {
        bool same = g == bg;
        int64_t last = bg_rd[g] > bg_wr[g] ? bg_rd[g] : bg_wr[g];
        if (t - last < (same ? tCCD_L : tCCD_S))
          violation(same ? "RD/WR before tCCD_L" : "RD/WR before tCCD_S", t);
        if (cmd == 5 && t - (bg_wr[g] + CWL + 4) < (same ? tWTR_L : tWTR_S))
          violation(same ? "RD before tWTR_L" : "RD before tWTR_S", t);
        if (cmd == 4 && t - bg_rd[g] < tRTW)
          violation("WR before tRTW", t);
      }
      uint64_t key = mkkey(bg, ba, b.row, a & 0x3FF);
      if (cmd == 4) {
        b.t_wr = t;
        bg_wr[bg] = t;
        if ((dut->afi_odt & 0xF) != 0xF)
          violation("WR without ODT", t);
        pw.push_back({afi_cyc + wlat, key, false, {}});
      } else {
        b.t_rd = t;
        bg_rd[bg] = t;
        if (dut->afi_rdata_en_full != 0xF)
          violation("RD without afi_rdata_en_full", t);
        // The line as it is at the RD command: a later WR to it (after
        // tRTW) lands before this data returns but must not change it
        Pend p{afi_cyc + rlat, key, drop_next_read, {}};
        auto it = mem.find(key);
        if (it != mem.end())
          p.d = it->second;
        else
          p.d.fill(0xA5A5A5A5A5A5A5A5ull);
        pr.push_back(p);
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

  // Call right after an afi_clk rising edge: outputs are the AFI values of
  // cycle afi_cyc; inputs set here are sampled at the next edge
  template <class T> void afi_edge(T *dut) {
    for (int s = 0; s < 4; s++)
      if (!((dut->afi_cs_n >> s) & 1))
        decode(dut, s);
    uint32_t wv = dut->afi_wdata_valid & 0xF, dqs = dut->afi_dqs_burst & 0xF;
    if (!pw.empty() && pw.front().cyc == afi_cyc) {
      if (wv != 0xF || dqs != 0xF)
        violation("write data not wlat after WR", (int64_t)afi_cyc * 4);
      if ((prev_dqs & 0x8) == 0)
        violation("no DQS preamble", (int64_t)afi_cyc * 4);
      const uint32_t *w = dut->afi_wdata.data();
      const uint32_t *dm = dut->afi_dm_n.data();
      uint64_t k = pw.front().key;
      if (!mem.count(k))
        mem[k].fill(0xA5A5A5A5A5A5A5A5ull);
      for (int q = 0; q < 8; q++) {
        uint64_t d = (uint64_t)bits(w, q * 72, 32) |
                     ((uint64_t)bits(w, q * 72 + 32, 32) << 32);
        uint64_t &m = mem[k][q];
        for (int by = 0; by < 8; by++)
          if (bits(dm, q * 9 + by, 1)) // DM_n = 1: byte written
            m = (m & ~(0xFFull << (8 * by))) | (d & (0xFFull << (8 * by)));
      }
      writes++;
      pw.pop_front();
    } else if (wv != 0) {
      violation("afi_wdata_valid without a write", (int64_t)afi_cyc * 4);
    }
    prev_dqs = dqs;
    if (dut->afi_rdata_en_full != 0 && (dut->afi_cs_n & 1))
      violation("afi_rdata_en_full without RD", (int64_t)afi_cyc * 4);
    // Read data for the next cycle
    dut->afi_rdata_valid = 0;
    if (!pr.empty() && pr.front().cyc == afi_cyc + 1) {
      Pend p = pr.front();
      pr.pop_front();
      if (!p.drop) {
        uint32_t *w = dut->afi_rdata.data();
        for (int i = 0; i < 18; i++)
          w[i] = 0;
        for (int q = 0; q < 8; q++) {
          uint64_t d = p.d[q];
          for (int i = 0; i < 64; i++)
            if ((d >> i) & 1)
              w[(q * 72 + i) / 32] |= 1u << ((q * 72 + i) % 32);
        }
        dut->afi_rdata_valid = 0xF;
        reads++;
      }
    }
    afi_cyc++;
    dut->afi_cal_success = afi_cyc >= cal_cycles;
  }
};

} // namespace ddr4
