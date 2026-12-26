//=============================================================================
// rtile_model.h - R-Tile Avalon-ST segment model and TLP rule checker
//
// Pure C++ (no Verilator) so it can be unit-tested (test_rtile_model.cpp) and
// used by sim_server. Rules: R-Tile Avalon-ST IP User Guide UG-20316 section
// 4.3.1 (x16, double-width: four 256-bit data / 128-bit header segments) and
// PCIe Base 6.0 (see docs/2-pcie-bridge/tlp-rules.md).
//
//   Packer      TLPs -> per-cycle segment beats
//                 RX (host -> FPGA): a TLP may start on any segment, at most
//                   3 SOPs per cycle, TLPs continue st0..st3 and wrap into
//                   the next cycle
//                 TX (FPGA -> host): a TLP may only start on st0 or st2
//   Reassembler segment beats -> TLPs, reporting rule violations
//   check_request()  rules on a memory request TLP (MPS, MRRS, 4 KB,
//                    byte enables, header format)
//   mem_*_dw()  byte-enable aware access to the simulated host memory
//=============================================================================
#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <map>
#include <string>
#include <vector>

namespace rtile {

constexpr int NSEG = 4;
constexpr int SEG_DW = 8; // 256 bits

//-----------------------------------------------------------------------------
// TLP: header in Verilator word order (hdr[3] = DW0 = bits 127:96), payload in
// DWs. 4DW header: hdr[3..0] = DW0, DW1, addr[63:32], addr[31:0].
// 3DW header: hdr[3..1] = DW0, DW1, addr[31:0], hdr[0] unused.
//-----------------------------------------------------------------------------
struct Tlp {
  uint32_t hdr[4] = {0, 0, 0, 0};
  std::vector<uint32_t> payload;
  uint8_t bar = 0;

  int fmt() const { return (hdr[3] >> 29) & 7; }
  int type() const { return (hdr[3] >> 24) & 0x1F; }
  int len_dw() const {
    int l = hdr[3] & 0x3FF;
    return l ? l : 1024;
  }
  bool has_data() const { return fmt() & 2; }
  bool is_4dw() const { return fmt() & 1; }
  bool is_mem() const { return type() == 0 && fmt() <= 3; }
  bool is_cpl() const { return type() == 0x0A; }
  uint8_t fbe() const { return hdr[2] & 0xF; }
  uint8_t lbe() const { return (hdr[2] >> 4) & 0xF; }
  uint64_t addr() const {
    return is_4dw() ? (((uint64_t)hdr[1] << 32) | (hdr[0] & ~3u))
                    : (uint64_t)(hdr[1] & ~3u);
  }
};

// Memory request TLP: fmt 0/1 = MRd 3DW/4DW, 2/3 = MWr 3DW/4DW
inline Tlp make_mem_tlp(bool write, bool dw4, uint64_t addr, int len_dw,
                        uint8_t fbe, uint8_t lbe, uint8_t tag = 0,
                        uint16_t rid = 0x0100) {
  Tlp t;
  int fmt = (write ? 2 : 0) | (dw4 ? 1 : 0);
  t.hdr[3] = ((uint32_t)fmt << 29) | (len_dw & 0x3FF);
  t.hdr[2] =
      ((uint32_t)rid << 16) | ((uint32_t)tag << 8) | ((uint32_t)lbe << 4) | fbe;
  if (dw4) {
    t.hdr[1] = (uint32_t)(addr >> 32);
    t.hdr[0] = (uint32_t)addr & ~3u;
  } else {
    t.hdr[1] = (uint32_t)addr & ~3u;
  }
  if (write)
    t.payload.assign(len_dw, 0);
  return t;
}

//-----------------------------------------------------------------------------
// One segment in one cycle
//-----------------------------------------------------------------------------
struct SegBeat {
  bool hvalid = false, dvalid = false, sop = false, eop = false;
  uint32_t hdr[4] = {0, 0, 0, 0};
  uint32_t data[SEG_DW] = {0, 0, 0, 0, 0, 0, 0, 0};
  uint8_t bar = 0;
  bool valid() const { return hvalid || dvalid; }
};
using Cycle = std::array<SegBeat, NSEG>;

//-----------------------------------------------------------------------------
// Packer: TLPs -> segment beats
//-----------------------------------------------------------------------------
class Packer {
public:
  // start_mask: bit s set = a TLP may start on segment s
  Packer(unsigned start_mask, int max_sops)
      : start_mask_(start_mask), max_sops_(max_sops) {}

  void push(const Tlp &t) { q_.push_back(t); }
  bool idle() const { return !active_ && q_.empty(); }
  size_t queued() const { return q_.size() + (active_ ? 1 : 0); }

  // Fill one cycle. Returns the number of TLPs started in it.
  int pack(Cycle &out) {
    out = Cycle{};
    int sops = 0;
    for (int s = 0; s < NSEG; s++) {
      if (!active_) {
        if (q_.empty())
          break;
        if (!((start_mask_ >> s) & 1))
          continue;
        if (sops >= max_sops_)
          break;
        cur_ = std::move(q_.front());
        q_.pop_front();
        sent_ = 0;
        sops++;
        SegBeat &h = out[s];
        h.hvalid = true;
        h.sop = true;
        h.bar = cur_.bar;
        for (int i = 0; i < 4; i++)
          h.hdr[i] = cur_.hdr[i];
        if (cur_.payload.empty()) { // TLP without data
          h.eop = true;
          continue;
        }
        active_ = true;
      }
      SegBeat &b = out[s];
      size_t n = std::min<size_t>(SEG_DW, cur_.payload.size() - sent_);
      b.dvalid = true;
      for (size_t i = 0; i < n; i++)
        b.data[i] = cur_.payload[sent_ + i];
      sent_ += n;
      if (sent_ >= cur_.payload.size()) {
        b.eop = true;
        active_ = false;
      }
    }
    return sops;
  }

private:
  unsigned start_mask_;
  int max_sops_;
  std::deque<Tlp> q_;
  Tlp cur_;
  size_t sent_ = 0;
  bool active_ = false;
};

constexpr unsigned RX_START_MASK = 0xF; // any segment
constexpr unsigned TX_START_MASK = 0x5; // st0 or st2
constexpr int RX_MAX_SOPS = 3;          // UG 4.3.1.3.1

//-----------------------------------------------------------------------------
// Reassembler: segment beats -> TLPs, with R-Tile rule checks
//-----------------------------------------------------------------------------
class Reassembler {
public:
  enum Mode { TX, RX };
  explicit Reassembler(Mode m) : mode_(m) {}

  std::vector<std::string> violations;
  std::vector<Tlp> done;
  bool in_progress() const { return in_tlp_; }

  // gap_is_error (TX): valid is required this cycle (the IP was ready), so a
  // cycle without valid inside a TLP is a violation (bad LCRC risk).
  void feed(const Cycle &c, bool gap_is_error = true) {
    bool any = false;
    for (int s = 0; s < NSEG; s++)
      any |= c[s].valid();
    if (!any) {
      if (mode_ == TX && in_tlp_ && gap_is_error)
        viol("valid dropped inside a TLP while the IP was ready");
      return;
    }
    for (int s = 0; s < NSEG; s++) {
      const SegBeat &b = c[s];
      if (b.hvalid) {
        if (!b.sop) {
          viol("hvalid without SOP on st" + std::to_string(s));
        } else {
          if (in_tlp_)
            viol("SOP on st" + std::to_string(s) +
                 " while a TLP is in progress");
          if (mode_ == TX && (s & 1))
            viol("TLP starts on st" + std::to_string(s) +
                 " (only st0 or st2 are allowed)");
          cur_ = Tlp();
          for (int i = 0; i < 4; i++)
            cur_.hdr[i] = b.hdr[i];
          cur_.bar = b.bar;
          raw_.clear();
          chunks_ = 0;
          in_tlp_ = true;
        }
      } else if (b.sop && b.dvalid) {
        viol("SOP without hvalid on st" + std::to_string(s));
      }
      if (b.dvalid) {
        if (!in_tlp_) {
          viol("data valid on st" + std::to_string(s) +
               " with no TLP in progress");
        } else {
          for (int i = 0; i < SEG_DW; i++)
            raw_.push_back(b.data[i]);
          chunks_++;
        }
      }
      if (b.eop && b.valid()) {
        if (!in_tlp_) {
          viol("EOP on st" + std::to_string(s) + " without a TLP");
        } else {
          finish(s);
        }
      }
    }
  }

private:
  void viol(const std::string &m) { violations.push_back(m); }
  void finish(int s) {
    size_t exp_dw = cur_.has_data() ? cur_.len_dw() : 0;
    int exp_chunks = (int)((exp_dw + SEG_DW - 1) / SEG_DW);
    if (chunks_ != exp_chunks)
      viol("EOP on st" + std::to_string(s) + " after " +
           std::to_string(chunks_) + " data segment(s); a " +
           std::to_string(exp_dw) + " DW TLP needs " +
           std::to_string(exp_chunks));
    cur_.payload.assign(raw_.begin(),
                        raw_.begin() + std::min(raw_.size(), exp_dw));
    done.push_back(cur_);
    in_tlp_ = false;
  }

  Mode mode_;
  Tlp cur_;
  std::vector<uint32_t> raw_;
  int chunks_ = 0;
  bool in_tlp_ = false;
};

//-----------------------------------------------------------------------------
// TLP rule checker (PCIe 6.0 sections 2.2.2, 2.2.5.1, 2.2.7)
//-----------------------------------------------------------------------------
struct Limits {
  int mps = 512;  // max payload, bytes
  int mrrs = 512; // max read request, bytes
  int rcb = 64;   // read completion boundary, bytes
};

inline bool be_contiguous_first(uint8_t b) {
  return b == 0xF || b == 0xE || b == 0xC || b == 0x8;
}
inline bool be_contiguous_last(uint8_t b) {
  return b == 0xF || b == 0x7 || b == 0x3 || b == 0x1;
}

inline std::vector<std::string> check_request(const Tlp &t, const Limits &L) {
  std::vector<std::string> v;
  auto hex = [](unsigned x) {
    char b[8];
    snprintf(b, sizeof(b), "0x%X", x);
    return std::string(b);
  };
  auto add = [&](const std::string &m) {
    char a[40];
    snprintf(a, sizeof(a), " (addr=0x%lx len=%d DW)", (unsigned long)t.addr(),
             t.len_dw());
    v.push_back(m + a);
  };
  if (!t.is_mem())
    return v;
  int len = t.len_dw();
  uint8_t fbe = t.fbe(), lbe = t.lbe();
  uint64_t addr = t.addr();

  if (t.has_data()) {
    if ((int)t.payload.size() != len)
      add("payload has " + std::to_string(t.payload.size()) +
          " DW, header says " + std::to_string(len));
    if (len * 4 > L.mps)
      add("payload " + std::to_string(len * 4) + " B exceeds MPS " +
          std::to_string(L.mps));
  } else if (len * 4 > L.mrrs) {
    add("read request " + std::to_string(len * 4) + " B exceeds MRRS " +
        std::to_string(L.mrrs));
  }
  if (t.is_4dw() && (addr >> 32) == 0)
    add("4DW header for a 32-bit address (must use 3DW)");
  if (((addr & 0xFFF) + (uint64_t)len * 4) > 4096)
    add("crosses a 4 KB boundary");

  if (len == 1) {
    if (lbe != 0)
      add("Length=1 with Last BE=" + hex(lbe) + " (must be 0)");
  } else {
    if (fbe == 0 || lbe == 0)
      add("Length>1 with First BE=" + hex(fbe) + " Last BE=" + hex(lbe) +
          " (both must be non-zero)");
    bool qw2 = (len == 2) && ((addr & 7) == 0);
    if (!qw2 && ((fbe && !be_contiguous_first(fbe)) ||
                 (lbe && !be_contiguous_last(lbe))))
      add("non-contiguous byte enables (only 1 DW or QW-aligned 2 DW)");
  }
  return v;
}

//-----------------------------------------------------------------------------
// TX credits, IP side (UG-20316 4.3.1.2): the R-Tile is the sink of the
// design's TLPs and grants credits per type (P, NP, CPL), header and data
// separately. One header credit per TLP, one data credit per 16 B.
//   Init: the IP asserts *crdt_init, the design acks (*crdt_init_ack), the
//   IP asserts *crdt_update with *crdt_update_cnt (packed: header [t*2+:2],
//   at most 3 per cycle; data [t*4+:4], at most 15 per cycle) until the
//   grant is given, and drops *crdt_init at least 2 cycles after the last
//   update. Infinite credits: one update with count 0 during init.
//   Runtime: credits come back as *crdt_update after the IP has passed a TLP
//   on (here: release_delay cycles after its SOP).
// on_sop() checks each TLP the design starts against the credits the design
// has been granted and returns a violation text if there were too few.
//-----------------------------------------------------------------------------
enum CreditType { CR_P = 0, CR_NP = 1, CR_CPL = 2 };

inline int tlp_credit_type(const uint32_t hdr[4]) {
  int fmt = (hdr[3] >> 29) & 7, type = (hdr[3] >> 24) & 0x1F;
  if (type == 0x0A || type == 0x0B)
    return CR_CPL; // Cpl, CplD, CplLk, CplDLk
  if (type == 0 || type == 1)
    return (fmt & 2) ? CR_P : CR_NP; // MWr P, MRd NP
  return CR_P;                       // messages
}
inline int tlp_data_credits(const uint32_t hdr[4]) {
  if (!((hdr[3] >> 29) & 2))
    return 0;
  int len = hdr[3] & 0x3FF;
  if (len == 0)
    len = 1024;
  return (len + 3) / 4; // 16 B per credit
}

class TxCredits {
public:
  struct Grant {
    bool infinite = true;
    int hdr = 0, data = 0;
  };
  struct Pins {
    uint8_t h_init = 0, h_upd = 0, d_init = 0, d_upd = 0;
    uint32_t h_cnt = 0, d_cnt = 0;
  };

  TxCredits() : TxCredits(Grant(), Grant(), Grant(), 0) {}
  TxCredits(Grant p, Grant np, Grant cpl, int release_delay)
      : delay_(release_delay) {
    Grant g[3] = {p, np, cpl};
    for (int t = 0; t < 3; t++) {
      k_[0][t].init(g[t].infinite, g[t].hdr);
      k_[1][t].init(g[t].infinite, g[t].data);
    }
  }

  // One cycle: given the design's init acks (as seen this cycle), return the
  // pins to drive. Updates are counted as granted in the cycle they are
  // driven.
  Pins drive(uint8_t h_ack, uint8_t d_ack) {
    now_++;
    while (!rel_.empty() && rel_.front().due <= now_) {
      Release r = rel_.front();
      rel_.pop_front();
      k_[0][r.type].pending += 1;
      k_[1][r.type].pending += r.data;
    }
    Pins p;
    for (int t = 0; t < 3; t++) {
      uint32_t hc = 0, dc = 0;
      bool hu = k_[0][t].step((h_ack >> t) & 1, 3, hc);
      bool du = k_[1][t].step((d_ack >> t) & 1, 15, dc);
      p.h_init |= (uint8_t)(k_[0][t].init_pin() << t);
      p.d_init |= (uint8_t)(k_[1][t].init_pin() << t);
      p.h_upd |= (uint8_t)(hu << t);
      p.d_upd |= (uint8_t)(du << t);
      p.h_cnt |= hc << (2 * t);
      p.d_cnt |= dc << (4 * t);
    }
    return p;
  }

  // The design started a TLP with this header (SOP accepted by the IP)
  std::string on_sop(const uint32_t hdr[4]) {
    int t = tlp_credit_type(hdr), d = tlp_data_credits(hdr);
    static const char *nm[3] = {"P", "NP", "CPL"};
    Kind &h = k_[0][t], &dd = k_[1][t];
    std::string v;
    if (!h.done() || (d > 0 && !dd.done()))
      v = std::string(nm[t]) + " TLP sent before TX credit init finished";
    else if (!h.infinite && h.avail < 1)
      v = std::string(nm[t]) + " TLP sent without a header credit";
    else if (d > 0 && !dd.infinite && dd.avail < d)
      v = std::string(nm[t]) + " TLP needs " + std::to_string(d) +
          " data credits, " + std::to_string(dd.avail) + " available";
    if (!h.infinite)
      h.avail -= 1;
    if (d > 0 && !dd.infinite)
      dd.avail -= d;
    if (!h.infinite || (d > 0 && !dd.infinite))
      rel_.push_back({now_ + (uint64_t)delay_, t, dd.infinite ? 0 : d});
    sent_[t]++;
    return v;
  }

  bool init_done() const {
    for (int k = 0; k < 2; k++)
      for (int t = 0; t < 3; t++)
        if (!k_[k][t].done())
          return false;
    return true;
  }
  long avail(int kind, int t) const { return k_[kind][t].avail; }
  uint64_t sent(int t) const { return sent_[t]; }

private:
  struct Kind {
    enum St { REQ, GRANT, HOLD, DONE } st = REQ;
    bool infinite = true;
    long to_grant = 0; // initial credits still to advertise
    long avail = 0;    // credits the design holds (finite only)
    long pending = 0;  // runtime releases not yet advertised
    int hold = 0;
    void init(bool inf, int n) {
      st = REQ;
      infinite = inf;
      to_grant = inf ? 0 : n;
      avail = pending = 0;
      hold = 0;
    }
    bool done() const { return st == DONE; }
    bool init_pin() const { return st != DONE; }
    bool step(bool ack, int maxcnt, uint32_t &cnt) {
      cnt = 0;
      switch (st) {
      case REQ:
        if (ack)
          st = GRANT;
        return false;
      case GRANT:
        if (infinite) {
          st = HOLD;
          return true; // one update with count 0
        } else {
          long n = std::min<long>(to_grant, maxcnt);
          to_grant -= n;
          avail += n;
          cnt = (uint32_t)n;
          if (to_grant == 0)
            st = HOLD;
          return true;
        }
      case HOLD:
        if (++hold >= 3) // init drops >= 2 cycles after the last update
          st = DONE;
        return false;
      case DONE:
        if (!infinite && pending > 0) {
          long n = std::min<long>(pending, maxcnt);
          pending -= n;
          avail += n;
          cnt = (uint32_t)n;
          return true;
        }
        return false;
      }
      return false;
    }
  };
  struct Release {
    uint64_t due;
    int type, data;
  };
  Kind k_[2][3]; // [0] header, [1] data; per type
  std::deque<Release> rel_;
  uint64_t now_ = 0;
  int delay_;
  uint64_t sent_[3] = {0, 0, 0};
};

//-----------------------------------------------------------------------------
// Completion splitting (PCIe 6.0 2.3.1.1): sizes of the CplDs a completer
// returns for a read of `bytes` at `addr`.
//   - a request that does not cross an RCB boundary gets one CplD
//   - otherwise every CplD but the last ends on an RCB multiple
//   - no CplD carries more than MPS
// policy: 0 = split at every RCB multiple, 1 = random RCB multiples,
//         2 = whole request in one CplD (subject to MPS)
//-----------------------------------------------------------------------------
template <class Rng>
inline std::vector<int> split_completions(uint64_t addr, int bytes, int rcb,
                                          int mps, int policy, Rng &&rnd) {
  std::vector<int> out;
  int rem = bytes;
  uint64_t a = addr;
  while (rem > 0) {
    int to_rcb = rcb - (int)(a % rcb);
    int n;
    if (rem <= to_rcb) {
      n = rem;
    } else if (policy == 0) {
      n = to_rcb;
    } else if (policy == 2) {
      n = rem;
    } else {
      int ends = 1 + (rem - to_rcb - 1) / rcb; // RCB boundaries inside
      int pick = (int)(rnd() % (ends + 1));
      n = (pick == ends) ? rem : to_rcb + pick * rcb;
    }
    if (n > mps) {
      int cap = (int)((a + mps) / rcb * rcb - a);
      n = cap > 0 ? cap : to_rcb;
    }
    out.push_back(n);
    a += n;
    rem -= n;
  }
  return out;
}

//-----------------------------------------------------------------------------
// Host memory: map of QWORDs, byte-enable aware DW access
//-----------------------------------------------------------------------------
using MemMap = std::map<uint64_t, uint64_t>;

inline uint32_t mem_read_dw(const MemMap &m, uint64_t addr) {
  auto it = m.find(addr & ~7ULL);
  uint64_t q = it == m.end() ? 0 : it->second;
  return (addr & 4) ? (uint32_t)(q >> 32) : (uint32_t)q;
}

inline void mem_write_dw(MemMap &m, uint64_t addr, uint32_t v, uint8_t be) {
  uint64_t &q = m[addr & ~7ULL];
  int sh = (addr & 4) ? 32 : 0;
  for (int i = 0; i < 4; i++)
    if ((be >> i) & 1) {
      uint64_t mask = 0xFFULL << (sh + 8 * i);
      q = (q & ~mask) | ((uint64_t)((v >> (8 * i)) & 0xFF) << (sh + 8 * i));
    }
}

// Apply a memory write TLP with its first/last byte enables
inline void mem_apply_write(MemMap &m, const Tlp &t) {
  uint64_t a = t.addr();
  int n = (int)t.payload.size();
  for (int i = 0; i < n; i++) {
    uint8_t be = 0xF;
    if (n == 1)
      be = t.fbe();
    else if (i == 0)
      be = t.fbe();
    else if (i == n - 1)
      be = t.lbe();
    mem_write_dw(m, a + 4 * i, t.payload[i], be);
  }
}

} // namespace rtile
