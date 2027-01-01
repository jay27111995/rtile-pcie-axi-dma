#include "Vtop.h"
#include "ddr4_model.h"
#include "rtile_model.h"
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <map>
#include <string>
#include <vector>
#include <verilated.h>
#include <verilated_vcd_c.h>

Vtop *dut;
VerilatedVcdC *trace = nullptr;
int cycle = 0;
// VCD: TB_VCD=1 dumps the whole run, TB_VCD_TEST=<n> only test n (the
// waveforms in docs/wave come from such dumps). Time unit 0.05 ns: the
// tb advances in 0.5 ns steps (tstep), the AFI edges and both core edges
// are dumped.
static uint64_t tstep = 0;
static int vcd_test = -1;
static bool vcd_on = true;
static void mark_test(int n) {
  if (vcd_test >= 0)
    vcd_on = n == vcd_test;
}
rtile::MemMap host_mem; // QW-addressed host memory

// DDR4 channel behind ddr_test (AFI PHY + device model). afi_clk runs at
// 3 ns against the 2 ns core clock: 0.5 ns steps, afi toggles every 3.
ddr4::Model ddr_m;
static uint64_t afi_ph = 0;
static void afi_steps(int n) {
  for (int i = 0; i < n; i++) {
    tstep++;
    if (++afi_ph % 3 != 0)
      continue;
    dut->afi_clk = !dut->afi_clk;
    dut->eval();
    if (dut->afi_clk && dut->afi_reset_n) {
      ddr_m.afi_edge(dut);
      dut->ddr_local_cal_success = dut->afi_cal_success;
      dut->eval();
    }
    if (trace && vcd_on)
      trace->dump(tstep * 10);
  }
}

// Host -> DUT segment beats (top's RX port is one 256-bit segment per cycle;
// a TLP longer than 8 DW arrives as a header beat followed by data beats)
struct RxBeat {
  uint32_t hdr[4] = {0, 0, 0, 0};
  uint32_t data[8] = {0, 0, 0, 0, 0, 0, 0, 0};
  bool hvalid = false, dvalid = false, sop = false, eop = false;
};
std::deque<RxBeat> rx_beats;
// Beats queued / taken by the DUT so far (in queue order). The beat on the
// RX port stays there until the DUT takes it (rx_st_ready at the edge):
// since v8 rx_st_ready depends on the beat (rx_st_req), CplD and data beats
// are taken in any state, requests only while the bridge's TX idles.
static uint64_t rx_pushed = 0, rx_taken = 0;
static bool rx_on_bus = false;

// Host completion splitting for DMA reads (rtile::split_completions policy):
// 0 = at every 64 B RCB boundary, 1 = random RCB multiples, 2 = whole request
int cpl_policy = 0;
static uint32_t tb_rng = 1;
static uint32_t tb_rand() {
  tb_rng = tb_rng * 1664525u + 1013904223u;
  return tb_rng >> 8;
}

// Every posted write (MWr) the DUT sends, in TX order
struct MwrLog {
  int cycle;
  bool hdr4dw;
  uint64_t addr;
  uint16_t len_dw;
  uint8_t fbe, lbe;
  uint32_t dw0;
};
std::vector<MwrLog> mwr_log;
// Every memory read (MRd) the DUT sends: address and length in bytes
struct MrdLog {
  uint64_t addr;
  int bytes;
};
std::vector<MrdLog> mrd_log;

// TLP rule violations in what the DUT sends (rtile::check_request)
std::vector<std::string> tlp_violations;
static rtile::Limits tb_limits;        // MPS / MRRS 512, RCB 64 (this host)
static const int DESIGN_MAX_TLP = 512; // our TLPs are at most 512 B (MPS)

// TX credits granted to the DUT (R-Tile side model, UG-20316 4.3.1.2) and
// TX backpressure: tx_st_ready is low in tx_bp_pct % of the cycles
static rtile::TxCredits tx_crdt;
std::vector<std::string> crdt_violations;
int tx_bp_pct = 0;
// TX beats are assembled into TLPs (a TLP is 1..4 beats of 1024 bits)
static rtile::Tlp tx_cur;
static bool tx_in_tlp = false;
uint64_t tx_multi_beat = 0; // TLPs of more than one beat
int dbg_tx = 0;             // > 0: print TX SOPs and credit pins (count down)

// x86 MSI window: MWr to 0xFEExxxxx is an interrupt message, not memory
static bool is_msi_addr(uint64_t a) { return (a >> 20) == 0xFEE; }

// Host read model. With cpl_lat = 0 and cpl_reorder = 0 the completions
// of a DMA read are queued at once and in order (the behaviour up to one
// read in flight). Otherwise each read waits cpl_lat (+ random cpl_jit)
// cycles, and with cpl_reorder the host picks a random ready read for its
// next CplD: CplDs of different tags interleave, those of one tag stay in
// address order (PCIe 6.0 2.3.1.1). A tag reused while outstanding is a
// violation.
int cpl_lat = 0, cpl_jit = 0, cpl_reorder = 0;
struct HostRead {
  uint8_t tag;
  int ready; // cycle from which its CplDs may be sent
  std::deque<std::vector<RxBeat>> cpls;
};
static std::vector<HostRead> host_reads;
static std::vector<bool> tag_busy(256, false);
// Extra cycles a fixed-length H2C wait needs for the host read latency
static int lat_pad() { return cpl_lat + cpl_jit; }
int max_reads_in_flight = 0;
uint64_t reads_out_of_order = 0; // CplDs sent for a read other than the oldest

static void queue_cpl(const std::vector<RxBeat> &c) {
  for (const RxBeat &b : c) {
    rx_beats.push_back(b);
    rx_pushed++;
  }
}

// Move the next CplD of a ready read into the RX queue (one TLP at a time,
// so beats of different TLPs never interleave)
static void host_read_step() {
  if (host_reads.empty() || !rx_beats.empty())
    return;
  std::vector<int> ready;
  for (int i = 0; i < (int)host_reads.size(); i++)
    if (host_reads[i].ready <= cycle)
      ready.push_back(i);
  if (ready.empty())
    return;
  int pick = cpl_reorder ? ready[tb_rand() % ready.size()] : ready[0];
  if (pick != 0)
    reads_out_of_order++;
  HostRead &r = host_reads[pick];
  queue_cpl(r.cpls.front());
  r.cpls.pop_front();
  if (r.cpls.empty()) {
    tag_busy[r.tag] = false;
    host_reads.erase(host_reads.begin() + pick);
  }
}

// Build the completions for a DMA read as segment beats
static void queue_completions(uint8_t tag, uint64_t addr, int bytes) {
  if (tag_busy[tag])
    tlp_violations.push_back("MRd tag " + std::to_string(tag) +
                             " reused while outstanding");
  HostRead hr;
  hr.tag = tag;
  hr.ready = cycle + cpl_lat + (cpl_jit ? (int)(tb_rand() % cpl_jit) : 0);
  int remaining = bytes;
  uint64_t a = addr;
  for (int n :
       rtile::split_completions(addr, bytes, tb_limits.rcb, tb_limits.mps,
                                cpl_policy, [] { return tb_rand(); })) {
    int dws = (n + 3) / 4;
    std::vector<uint32_t> pl;
    for (int i = 0; i < dws; i++)
      pl.push_back(rtile::mem_read_dw(host_mem, (a & ~3ULL) + 4 * i));
    int nbeats = (dws + 7) / 8;
    std::vector<RxBeat> cpl;
    for (int bt = 0; bt < nbeats; bt++) {
      RxBeat b;
      if (bt == 0) {
        b.hvalid = b.sop = true;
        b.hdr[3] = (0b010u << 29) | (0b01010u << 24) | (uint32_t)dws;
        b.hdr[2] = (0x0100u << 16) | (uint32_t)(remaining & 0xFFF);
        b.hdr[1] =
            (0x0100u << 16) | ((uint32_t)tag << 8) | (uint32_t)(a & 0x7F);
      }
      b.dvalid = true;
      for (int i = 0; i < 8 && bt * 8 + i < dws; i++)
        b.data[i] = pl[bt * 8 + i];
      b.eop = (bt == nbeats - 1);
      cpl.push_back(b);
    }
    hr.cpls.push_back(cpl);
    a += n;
    remaining -= n;
  }
  if (cpl_lat == 0 && cpl_jit == 0 && !cpl_reorder) {
    for (auto &c : hr.cpls)
      queue_cpl(c);
    return;
  }
  tag_busy[tag] = true;
  host_reads.push_back(hr);
  if ((int)host_reads.size() > max_reads_in_flight)
    max_reads_in_flight = host_reads.size();
}

// One TLP the DUT transmitted (assembled from its TX beats)
static void handle_tx_tlp(rtile::Tlp t) {
  if (t.has_data() && (int)t.payload.size() > t.len_dw())
    t.payload.resize(t.len_dw());
  if (!t.is_mem())
    return; // completions for BAR reads are checked by the tests
  for (const std::string &m : rtile::check_request(t, tb_limits))
    tlp_violations.push_back(m);
  if (t.len_dw() * 4 > DESIGN_MAX_TLP)
    tlp_violations.push_back("TLP over " + std::to_string(DESIGN_MAX_TLP) +
                             " B: " + std::to_string(t.len_dw() * 4) + " B");
  uint64_t addr = t.addr();
  if (!t.has_data()) { // MRd from the DMA
    uint8_t tag = (t.hdr[2] >> 8) & 0xFF;
    mrd_log.push_back({addr, t.len_dw() * 4});
    queue_completions(tag, addr, t.len_dw() * 4);
  } else {
    mwr_log.push_back({cycle, t.is_4dw(), addr, (uint16_t)t.len_dw(), t.fbe(),
                       t.lbe(), t.payload.empty() ? 0u : t.payload[0]});
    if (!is_msi_addr(addr)) // interrupts are only logged
      rtile::mem_apply_write(host_mem, t);
  }
}

static void drive_rx(const RxBeat &b) {
  for (int i = 0; i < 4; i++)
    dut->rx_st_hdr[i] = b.hdr[i];
  for (int i = 0; i < 8; i++)
    dut->rx_st_data[i] = b.data[i];
  dut->rx_st_sop = b.sop;
  dut->rx_st_eop = b.eop;
  dut->rx_st_hvalid = b.hvalid;
  dut->rx_st_dvalid = b.dvalid;
  // a header other than a CplD with data (as rx_seg_fifo decodes it)
  uint32_t dw0 = b.hdr[3];
  bool cpld = ((dw0 >> 24) & 0x1F) == 0x0A && ((dw0 >> 29) & 0x2);
  dut->rx_st_req = b.hvalid && b.sop && !cpld;
}

// Accept the TX beat presented this cycle (valid && ready at the edge)
static void tx_accept() {
  if (!(dut->tx_st_hvalid || dut->tx_st_dvalid) || !dut->tx_st_ready)
    return;
  bool sop = dut->tx_st_hvalid && dut->tx_st_sop;
  if (sop) {
    if (tx_in_tlp)
      tlp_violations.push_back("TX: SOP while a TLP is in progress");
    tx_cur = rtile::Tlp();
    for (int i = 0; i < 4; i++)
      tx_cur.hdr[i] = dut->tx_st_hdr[i];
    if (dbg_tx > 0) {
      dbg_tx--;
      printf(
          "      [%d] TX SOP type=%d len=%d crdt P h/d %ld/%ld NP %ld/%ld CPL "
          "%ld/%ld\n",
          cycle, rtile::tlp_credit_type(tx_cur.hdr), tx_cur.len_dw(),
          tx_crdt.avail(0, 0), tx_crdt.avail(1, 0), tx_crdt.avail(0, 1),
          tx_crdt.avail(1, 1), tx_crdt.avail(0, 2), tx_crdt.avail(1, 2));
    }
    std::string v = tx_crdt.on_sop(tx_cur.hdr);
    if (!v.empty())
      crdt_violations.push_back(v);
    tx_in_tlp = true;
  } else if (!tx_in_tlp) {
    tlp_violations.push_back("TX: data beat with no TLP in progress");
    return;
  } else {
    tx_multi_beat += tx_cur.payload.size() == 32 ? 1 : 0;
  }
  if (dut->tx_st_dvalid && tx_cur.has_data())
    for (int i = 0; i < 32; i++)
      tx_cur.payload.push_back(dut->tx_st_data[i]);
  if (dut->tx_st_eop) {
    tx_in_tlp = false;
    handle_tx_tlp(tx_cur);
  }
}

void tick() {
  // HIP side of the RX credit init handshake: ack init (R-Tile protocol)
  dut->rx_hcrdt_init_ack = dut->rx_hcrdt_init;
  dut->rx_dcrdt_init_ack = dut->rx_dcrdt_init;
  // HIP side of TX credits and TX ready
  {
    rtile::TxCredits::Pins p =
        tx_crdt.drive(dut->tx_hcrdt_init_ack, dut->tx_dcrdt_init_ack);
    dut->tx_hcrdt_init = p.h_init;
    dut->tx_hcrdt_update = p.h_upd;
    dut->tx_hcrdt_update_cnt = p.h_cnt;
    dut->tx_dcrdt_init = p.d_init;
    dut->tx_dcrdt_update = p.d_upd;
    dut->tx_dcrdt_update_cnt = p.d_cnt;
    if (dbg_tx > 0 && (p.h_init || p.d_init || p.h_upd || p.d_upd))
      printf("      [%d] pins init h/d %x/%x upd h/d %x/%x cnt h/d %x/%x\n",
             cycle, p.h_init, p.d_init, p.h_upd, p.d_upd, p.h_cnt, p.d_cnt);
    dut->tx_st_ready = !(tx_bp_pct > 0 && (int)(tb_rand() % 100) < tx_bp_pct);
  }
  afi_steps(2);
  dut->clk = 0;
  dut->eval();
  tx_accept();
  bool rx_take = rx_on_bus && dut->rx_st_ready; // taken at this edge
  if (trace && vcd_on)
    trace->dump(tstep * 10 + 1);
  afi_steps(2);
  dut->clk = 1;
  dut->eval();
  if (trace && vcd_on)
    trace->dump(tstep * 10 + 2);
  cycle++;

  host_read_step();
  if (rx_take) {
    rx_on_bus = false;
    rx_taken++;
  }
  // Present the next beat once the one on the bus is taken
  if (!rx_on_bus && !rx_beats.empty()) {
    drive_rx(rx_beats.front());
    rx_beats.pop_front();
    rx_on_bus = true;
  } else if (!rx_on_bus) {
    drive_rx(RxBeat());
  }
}

// Host -> DUT request: queued behind completions already in flight (one RX
// link), returns once the DUT has taken it
void rx_send(const RxBeat &b) {
  rx_beats.push_back(b);
  uint64_t id = ++rx_pushed;
  while (rx_taken < id)
    tick();
}

void send_mwr(uint32_t addr, uint64_t data) {
  // 2-DW MWr (8-byte store). The bridge uses addr[2] to pick the half of the
  // 64-bit word, so an upper-half write carries its data in DW1.
  RxBeat b;
  b.hvalid = b.sop = b.eop = b.dvalid = true;
  b.hdr[3] = (0b011u << 29) | (0b00000u << 24) | 2;
  b.hdr[2] = (0x0200u << 16) | 0xFF;
  b.hdr[0] = addr & ~3u; // 4-byte align (PCIe requirement)
  if (addr & 4) {
    b.data[1] = (uint32_t)data;
  } else {
    b.data[0] = (uint32_t)data;
    b.data[1] = (uint32_t)(data >> 32);
  }
  rx_send(b);
}

void send_mrd(uint32_t addr, uint8_t tag, uint16_t len_dw = 2) {
  RxBeat b;
  b.hvalid = b.sop = b.eop = true;
  b.hdr[3] = (0b001u << 29) | (0b00000u << 24) | (len_dw & 0x3FF);
  b.hdr[2] = (0x0200u << 16) | ((uint32_t)tag << 8) | 0xFF;
  b.hdr[0] = addr & ~3u;
  rx_send(b);
}

bool wait_cpld(uint8_t exp_tag, uint64_t exp_data, int timeout = 30,
               bool debug = false) {
  for (int i = 0; i < timeout; i++) {
    tick();
    if (dut->tx_st_hvalid && dut->tx_st_sop) {
      uint32_t dw0 = dut->tx_st_hdr[3];
      uint8_t fmt = (dw0 >> 29) & 0x7;
      uint8_t type = (dw0 >> 24) & 0x1F;
      if (fmt == 0b010 && type == 0b01010) {
        uint8_t tag = (dut->tx_st_hdr[1] >> 8) & 0xFF;
        uint64_t data =
            ((uint64_t)dut->tx_st_data[1] << 32) | dut->tx_st_data[0];
        if (debug) {
          printf("    CplD: tag=0x%02x (exp 0x%02x), data=0x%016lx (exp "
                 "0x%016lx)\n",
                 tag, exp_tag, data, exp_data);
        }
        return (tag == exp_tag && data == exp_data);
      }
    }
  }
  if (debug)
    printf("    Timeout waiting for CplD\n");
  return false;
}

// Version that just checks we got a completion (any data)
bool wait_cpld_any(uint8_t exp_tag, uint64_t *out_data = nullptr,
                   int timeout = 30) {
  for (int i = 0; i < timeout; i++) {
    tick();
    if (dut->tx_st_hvalid && dut->tx_st_sop) {
      uint32_t dw0 = dut->tx_st_hdr[3];
      uint8_t fmt = (dw0 >> 29) & 0x7;
      uint8_t type = (dw0 >> 24) & 0x1F;
      if (fmt == 0b010 && type == 0b01010) {
        uint8_t tag = (dut->tx_st_hdr[1] >> 8) & 0xFF;
        uint64_t data =
            ((uint64_t)dut->tx_st_data[1] << 32) | dut->tx_st_data[0];
        printf("    CplD: tag=0x%02x (exp 0x%02x), data=0x%016lx\n", tag,
               exp_tag, data);
        if (out_data)
          *out_data = data;
        return (tag == exp_tag);
      }
    }
  }
  printf("    Timeout waiting for CplD (tag=0x%02x)\n", exp_tag);
  return false;
}

// Wait for multi-DW CplD and return all data
bool wait_cpld_multi(uint8_t exp_tag, uint64_t *out_data, int num_qw,
                     int timeout = 50) {
  for (int i = 0; i < timeout; i++) {
    tick();
    if (dut->tx_st_hvalid && dut->tx_st_sop) {
      uint32_t dw0 = dut->tx_st_hdr[3];
      uint8_t fmt = (dw0 >> 29) & 0x7;
      uint8_t type = (dw0 >> 24) & 0x1F;
      uint16_t len = dw0 & 0x3FF;
      if (fmt == 0b010 && type == 0b01010) {
        uint8_t tag = (dut->tx_st_hdr[1] >> 8) & 0xFF;
        printf("    CplD: tag=0x%02x (exp 0x%02x), len=%d DW\n", tag, exp_tag,
               len);
        // Extract data from tx_st_data (up to 16 QW = 128 B)
        for (int q = 0; q < num_qw && q < 16; q++) {
          out_data[q] = ((uint64_t)dut->tx_st_data[q * 2 + 1] << 32) |
                        dut->tx_st_data[q * 2];
          printf("      QW%d: 0x%016lx\n", q, out_data[q]);
        }
        return (tag == exp_tag && len >= num_qw * 2);
      }
    }
  }
  printf("    Timeout waiting for multi-DW CplD (tag=0x%02x)\n", exp_tag);
  return false;
}

// 1-DW MWr exactly as a CPU writel() produces it: Length=1, First BE=F,
// Last BE=0, payload in data DW0 regardless of address bit 2.
void send_mwr32(uint32_t addr, uint32_t data) {
  RxBeat b;
  b.hvalid = b.sop = b.eop = b.dvalid = true;
  b.hdr[3] = (0b011u << 29) | (0b00000u << 24) | 1;
  b.hdr[2] = (0x0200u << 16) | 0x0F; // LBE=0, FBE=F
  b.hdr[0] = addr & ~3u;
  b.data[0] = data;
  rx_send(b);
}

// 1-DW MRd as a CPU readl() produces it: Length=1, First BE=F, Last BE=0
void send_mrd32(uint32_t addr, uint8_t tag) {
  RxBeat b;
  b.hvalid = b.sop = b.eop = true;
  b.hdr[3] = (0b001u << 29) | (0b00000u << 24) | 1;
  b.hdr[2] = (0x0200u << 16) | ((uint32_t)tag << 8) | 0x0F;
  b.hdr[0] = addr & ~3u;
  rx_send(b);
}

// Completion header fields as the root complex checks them
struct CplInfo {
  uint8_t tag;
  uint16_t len_dw;
  uint16_t byte_count;
  uint8_t lower_addr;
  uint32_t dw[32];
};

bool wait_cpl_info(uint8_t exp_tag, CplInfo &ci, int timeout = 60) {
  for (int i = 0; i < timeout; i++) {
    tick();
    if (dut->tx_st_hvalid && dut->tx_st_sop) {
      uint32_t dw0 = dut->tx_st_hdr[3];
      if (((dw0 >> 29) & 7) == 0b010 && ((dw0 >> 24) & 0x1F) == 0b01010) {
        ci.tag = (dut->tx_st_hdr[1] >> 8) & 0xFF;
        ci.len_dw = dw0 & 0x3FF;
        ci.byte_count = dut->tx_st_hdr[2] & 0xFFF;
        ci.lower_addr = dut->tx_st_hdr[1] & 0x7F;
        for (int d = 0; d < 32; d++)
          ci.dw[d] = dut->tx_st_data[d];
        return ci.tag == exp_tag;
      }
    }
  }
  return false;
}

// Read one DW with a 1-DW MRd; checks the CplD is exactly 1 DW
bool read_dw(uint32_t addr, uint8_t tag, uint32_t &val) {
  CplInfo ci;
  send_mrd32(addr, tag);
  if (!wait_cpl_info(tag, ci))
    return false;
  val = ci.dw[0];
  return ci.len_dw == 1 && ci.byte_count == 4 && ci.lower_addr == (addr & 0x7F);
}

// Index of the first logged MSI message at or after 'from', -1 if none
int find_msi(size_t from) {
  for (size_t i = from; i < mwr_log.size(); i++)
    if (is_msi_addr(mwr_log[i].addr))
      return (int)i;
  return -1;
}

// Program MSI-X table entry v the way Linux does: 32-bit writel() per DW
void msix_program(int v, uint64_t addr, uint32_t data, bool masked) {
  uint32_t e = 0x8000 + v * 16;
  send_mwr32(e + 0x0, (uint32_t)addr);
  send_mwr32(e + 0x4, (uint32_t)(addr >> 32));
  send_mwr32(e + 0x8, data);
  send_mwr32(e + 0xC, masked ? 1 : 0);
  for (int i = 0; i < 10; i++)
    tick();
}

void dma_start(uint64_t host, uint64_t local, uint32_t len, uint32_t ctrl) {
  send_mwr(0x0010, host);
  for (int i = 0; i < 5; i++)
    tick();
  send_mwr(0x0018, local);
  for (int i = 0; i < 5; i++)
    tick();
  send_mwr(0x0020, len);
  for (int i = 0; i < 5; i++)
    tick();
  send_mwr(0x0000, ctrl);
}

// One AXI sniffer trace entry (4 QWs) at BAR offset base + 0x40 + 32 n
struct SnfEntry {
  uint32_t addr;
  uint8_t len, phase, strb_resp;
  bool read, last;
  uint64_t data;
  uint32_t ts;
};
static SnfEntry snf_entry(uint32_t base, int n) {
  uint64_t q[4] = {};
  for (int i = 0; i < 4; i++) {
    send_mrd(base + 0x40 + 32 * n + 8 * i, 0xA0 + i);
    wait_cpld_any(0xA0 + i, &q[i]);
  }
  SnfEntry e;
  e.addr = (uint32_t)q[0];
  e.len = (q[0] >> 32) & 0xFF;
  e.data = q[1];
  e.ts = (q[2] >> 16) & 0xFFFFFFFF;
  e.strb_resp = q[3] & 0xFF;
  e.phase = (q[3] >> 8) & 3;
  e.read = (q[3] >> 10) & 1;
  e.last = (q[3] >> 11) & 1;
  return e;
}
static uint64_t bar_rd(uint32_t addr) {
  uint64_t v = ~0ull;
  send_mrd(addr, 0xAF);
  wait_cpld_any(0xAF, &v);
  return v;
}

int main(int argc, char **argv) {
  Verilated::commandArgs(argc, argv);
  dut = new Vtop;
  // Waveform only on request: the full run is millions of cycles
  // (TB_VCD=1 ./run.sh writes pcie_axi_tb.vcd; TB_VCD_TEST=<n> only test n)
  Verilated::traceEverOn(true);
  if (const char *e = getenv("TB_VCD_TEST")) {
    vcd_test = atoi(e);
    vcd_on = false;
  }
  if (getenv("TB_VCD") || vcd_test >= 0) {
    trace = new VerilatedVcdC;
    dut->trace(trace, 99);
    trace->open("pcie_axi_tb.vcd");
  }
  // Host read model for the whole run (default: immediate, in order)
  if (const char *e = getenv("TB_CPL_LAT"))
    cpl_lat = atoi(e);
  if (const char *e = getenv("TB_CPL_JIT"))
    cpl_jit = atoi(e);
  if (const char *e = getenv("TB_CPL_REORDER"))
    cpl_reorder = atoi(e);
  if (cpl_lat || cpl_jit || cpl_reorder)
    printf("Host reads: latency %d + jitter %d cycles, reorder %d\n", cpl_lat,
           cpl_jit, cpl_reorder);

  // Init
  dut->clk = 0;
  dut->rst_n = 0;
  dut->rx_fifo_ovf = 0; // no rx_seg_fifo in this testbench
  for (int i = 0; i < 4; i++)
    dut->rx_st_hdr[i] = 0;
  for (int i = 0; i < 8; i++)
    dut->rx_st_data[i] = 0;
  dut->rx_st_sop = 0;
  dut->rx_st_eop = 0;
  dut->rx_st_hvalid = 0;
  dut->rx_st_dvalid = 0;
  dut->rx_st_bar = 0;
  dut->rx_st_req = 0;
  dut->tx_st_ready = 1;
  dut->tx_hcrdt_init = 0;
  dut->tx_hcrdt_update = 0;
  dut->tx_dcrdt_init = 0;
  dut->tx_dcrdt_update = 0;
  dut->link_up = 1;
  dut->ltssm_state = 0x11;
  dut->afi_reset_n = 0;
  dut->afi_wlat = ddr_m.wlat;
  dut->ddr_pll_locked = 1;
  dut->ddr_local_reset_done = 1;

  for (int i = 0; i < 10; i++)
    tick();
  dut->rst_n = 1;
  dut->afi_reset_n = 1;
  for (int i = 0; i < 50; i++)
    tick();

  // TX credits: the R-Tile side model runs the init handshake in tick()
  // (infinite credits; test 30 uses finite ones)
  for (int i = 0; i < 200 && !tx_crdt.init_done(); i++)
    tick();
  if (!tx_crdt.init_done())
    printf("WARNING: TX credit init did not finish\n");

  int pass = 0, fail = 0;
  printf("=== PCIe-to-AXI Bridge + DMA Testbench ===\n");
  printf("Address map: 0x0xxx=DMA, 0x1xxx=RAM\n\n");

  //=========================================================================
  // New address map:
  //   0x0000-0x0FFF: DMA registers
  //   0x1000-0x1FFF: RAM (4KB)
  //=========================================================================

  // Test 1: RAM write/read (basic PCIe connectivity test)
  mark_test(1);
  printf("Test 1: RAM write/read\n");
  send_mwr(0x1000, 0xCAFEBABE12345678);
  for (int i = 0; i < 10; i++)
    tick();
  send_mrd(0x1000, 0x10);
  if (wait_cpld(0x10, 0xCAFEBABE12345678)) {
    printf("  PASS\n");
    pass++;
  } else {
    printf("  FAIL\n");
    fail++;
  }

  // Test 2: RAM multiple addresses
  mark_test(2);
  printf("Test 2: RAM multiple addresses\n");
  send_mwr(0x1008, 0x1111222233334444);
  for (int i = 0; i < 10; i++)
    tick();
  send_mrd(0x1008, 0x20);
  if (wait_cpld(0x20, 0x1111222233334444, 30, true)) {
    printf("  PASS\n");
    pass++;
  } else {
    printf("  FAIL\n");
    fail++;
  }

  // Test 3: Debug registers (sniffer at 0x2xxx)
  mark_test(3);
  printf("Test 3: Debug register read (sniffer)\n");
  // Test multiple addresses to verify address decode
  struct {
    uint32_t addr;
    const char *name;
  } dbg_tests[] = {
      {0x2000, "status"},
      {0x2010, "write_ptr"},
      {0x2018, "rx_count"},
  };
  bool dbg_ok = true;
  for (auto &t : dbg_tests) {
    send_mrd(t.addr, 0x25);
    uint64_t dbg_data;
    bool got_cpl = wait_cpld_any(0x25, &dbg_data, 50);
    if (got_cpl) {
      printf("    %s (0x%04x): 0x%016lx\n", t.name, t.addr, dbg_data);
    } else {
      printf("    %s (0x%04x): TIMEOUT\n", t.name, t.addr);
      dbg_ok = false;
    }
  }
  if (dbg_ok) {
    printf("  PASS (debug reads completed)\n");
    pass++;
  } else {
    printf("  FAIL (debug read timeout)\n");
    fail++;
  }

  // Test 4: DMA C2H (RAM -> Host)
  // New register map: 0x10=host_addr(64-bit), 0x18=local_addr, 0x20=length
  mark_test(4);
  printf("Test 4: DMA C2H (RAM -> Host)\n");
  send_mwr(0x1100, 0xAAAABBBBCCCCDDDD); // Put data in RAM at 0x1100
  for (int i = 0; i < 10; i++)
    tick();
  send_mwr(0x0010, 0x80000000); // host_addr (full 64-bit, single write)
  for (int i = 0; i < 5; i++)
    tick();
  send_mwr(0x0018, 0x1100); // local_addr
  for (int i = 0; i < 5; i++)
    tick();
  send_mwr(0x0020, 8); // length
  for (int i = 0; i < 5; i++)
    tick();
  send_mwr(0x0000, 0x3); // start C2H
  for (int i = 0; i < 100; i++)
    tick();
  if (host_mem[0x80000000] == 0xAAAABBBBCCCCDDDD) {
    printf("  [OK] PASS\n");
    pass++;
  } else {
    printf("  [X] FAIL (got 0x%lx)\n", host_mem[0x80000000]);
    fail++;
  }

  // Test 5: DMA H2C (Host -> RAM)
  mark_test(5);
  printf("Test 5: DMA H2C (Host -> RAM)\n");
  host_mem[0x90000000] = 0xDEADBEEF12345678;
  send_mwr(0x0010, 0x90000000); // host_addr (full 64-bit, single write)
  for (int i = 0; i < 5; i++)
    tick();
  send_mwr(0x0018, 0x1200); // local_addr
  for (int i = 0; i < 5; i++)
    tick();
  send_mwr(0x0020, 8); // length
  for (int i = 0; i < 5; i++)
    tick();
  send_mwr(0x0000, 0x1); // start H2C
  for (int i = 0; i < 100 + lat_pad(); i++)
    tick();
  send_mrd(0x1200, 0x30); // Read from RAM at 0x1200
  if (wait_cpld(0x30, 0xDEADBEEF12345678)) {
    printf("  [OK] PASS\n");
    pass++;
  } else {
    printf("  [X] FAIL\n");
    fail++;
  }

  // Test 6: Multi-DW BAR read (4 DW = 16 bytes = 2 AXI beats)
  mark_test(6);
  printf("Test 6: Multi-DW BAR read (4 DW)\n");
  // Write pattern to RAM at consecutive addresses
  send_mwr(0x1400, 0xAAAABBBBCCCCDDDD);
  for (int i = 0; i < 5; i++)
    tick();
  send_mwr(0x1408, 0x1111222233334444);
  for (int i = 0; i < 10; i++)
    tick();
  // Request 4 DW read (16 bytes)
  send_mrd(0x1400, 0x40, 4); // addr, tag, len=4 DW
  uint64_t multi_data[2];
  if (wait_cpld_multi(0x40, multi_data, 2)) {
    bool ok = (multi_data[0] == 0xAAAABBBBCCCCDDDD) &&
              (multi_data[1] == 0x1111222233334444);
    if (ok) {
      printf("  [OK] PASS\n");
      pass++;
    } else {
      printf("  [X] FAIL (data mismatch)\n");
      fail++;
    }
  } else {
    printf("  [X] FAIL (no CplD)\n");
    fail++;
  }

  // Test 7: Multi-CplD test (64 bytes = 16 DW = 2 CplDs)
  mark_test(7);
  printf("Test 7: Multi-CplD BAR read (64 bytes)\n");
  // Write 64 bytes of test pattern to RAM at 0x1500
  send_mwr(0x1500, 0x0001000200030004); // QW0
  for (int i = 0; i < 5; i++)
    tick();
  send_mwr(0x1508, 0x0005000600070008); // QW1
  for (int i = 0; i < 5; i++)
    tick();
  send_mwr(0x1510, 0x0009000A000B000C); // QW2
  for (int i = 0; i < 5; i++)
    tick();
  send_mwr(0x1518, 0x000D000E000F0010); // QW3
  for (int i = 0; i < 5; i++)
    tick();
  send_mwr(0x1520, 0x0011001200130014); // QW4
  for (int i = 0; i < 5; i++)
    tick();
  send_mwr(0x1528, 0x0015001600170018); // QW5
  for (int i = 0; i < 5; i++)
    tick();
  send_mwr(0x1530, 0x0019001A001B001C); // QW6
  for (int i = 0; i < 5; i++)
    tick();
  send_mwr(0x1538, 0x001D001E001F0020); // QW7
  for (int i = 0; i < 10; i++)
    tick();

  // Request 16 DW (64 bytes) at a 64 B aligned address: the request does not
  // cross the 64 B Read Completion Boundary, so it must be completed with ONE
  // CplD of 16 DW (PCIe 6.0 2.3.1.1)
  send_mrd(0x1500, 0x50, 16);
  {
    CplInfo ci;
    bool got = wait_cpl_info(0x50, ci);
    bool ok =
        got && ci.len_dw == 16 && ci.byte_count == 64 && ci.lower_addr == 0x00;
    static const uint64_t exp7[8] = {0x0001000200030004, 0x0005000600070008,
                                     0x0009000A000B000C, 0x000D000E000F0010,
                                     0x0011001200130014, 0x0015001600170018,
                                     0x0019001A001B001C, 0x001D001E001F0020};
    for (int q = 0; q < 8 && ok; q++)
      ok &= (((uint64_t)ci.dw[q * 2 + 1] << 32) | ci.dw[q * 2]) == exp7[q];
    // ... and nothing else for that tag
    CplInfo extra;
    bool more = wait_cpl_info(0x50, extra, 40);
    if (ok && !more) {
      printf("  [OK] PASS (one 16 DW CplD)\n");
      pass++;
    } else {
      printf("  [X] FAIL (got=%d len=%u bc=%u la=0x%02x extra=%d)\n", got,
             ci.len_dw, ci.byte_count, ci.lower_addr, more);
      fail++;
    }
  }

  // Test 8: 256-byte read (64 DW = 4 CplDs of 16 DW, split at the 64 B RCB)
  mark_test(8);
  printf("Test 8: Large multi-CplD BAR read (256 bytes)\n");
  // Write pattern: address offset as data at each 8-byte location
  for (int i = 0; i < 32; i++) {
    send_mwr(0x1600 + i * 8, 0x1600 + i * 8); // Store address as data
    for (int j = 0; j < 3; j++)
      tick();
  }
  for (int i = 0; i < 10; i++)
    tick();

  // Request 64 DW (256 bytes) - 4 CplDs of 16 DW (64 bytes) each
  send_mrd(0x1600, 0x60, 64);
  int cpld_count = 0;
  bool data_ok = true;
  for (int cpl = 0; cpl < 4 && data_ok; cpl++) {
    uint64_t data[8];
    if (wait_cpld_multi(0x60, data, 8, 100)) {
      cpld_count++;
      // Check first QW of each CplD
      uint64_t expected = 0x1600 + cpl * 64; // Each CplD covers 64 bytes
      if (data[0] != expected) {
        printf("    CplD %d: expected first QW=0x%lx, got 0x%016lx\n", cpl,
               expected, data[0]);
        data_ok = false;
      }
    } else {
      printf("    Timeout waiting for CplD %d\n", cpl);
      data_ok = false;
    }
  }
  if (cpld_count == 4 && data_ok) {
    printf("  [OK] PASS (%d CplDs received)\n", cpld_count);
    pass++;
  } else {
    printf("  [X] FAIL (got %d CplDs, data_ok=%d)\n", cpld_count, data_ok);
    fail++;
  }

  // Test 9: Odd-length read (10 DW = 40 bytes) inside one 64 B block -> one
  // 10 DW CplD
  mark_test(9);
  printf("Test 9: Odd-length BAR read (10 DW = 40 bytes)\n");
  // Reuse data from 0x1600 area
  send_mrd(0x1600, 0x70, 10); // 10 DW = 40 bytes
  {
    CplInfo ci;
    bool got = wait_cpl_info(0x70, ci);
    uint64_t q0 = ((uint64_t)ci.dw[1] << 32) | ci.dw[0];
    uint64_t q4 = ((uint64_t)ci.dw[9] << 32) | ci.dw[8];
    CplInfo extra;
    bool more = wait_cpl_info(0x70, extra, 40);
    if (got && ci.len_dw == 10 && ci.byte_count == 40 && q0 == 0x1600 &&
        q4 == 0x1620 && !more) {
      printf("  [OK] PASS (one 10 DW CplD)\n");
      pass++;
    } else {
      printf("  [X] FAIL (got=%d len=%u bc=%u q0=0x%lx q4=0x%lx extra=%d)\n",
             got, ci.len_dw, ci.byte_count, q0, q4, more);
      fail++;
    }
  }

  // Test 10: MSI-X interrupt on C2H DMA completion
  // Vector 0 is programmed like Linux does (32-bit writes), then a C2H DMA
  // with irq_en must produce one spec-correct MSI-X MWr AFTER all data MWrs.
  mark_test(10);
  printf("Test 10: DMA with MSI-X interrupt\n");
  {
    bool ok = true;
    // Reset state of the table: vector masked, address/data 0
    uint32_t v = 0xFFFFFFFF;
    ok &= read_dw(0x800C, 0x50, v) && v == 1;
    msix_program(0, 0xFEE01000, 0x42, false);
    uint32_t lo = 0, hi = 1, dat = 0, ctl = 1;
    ok &= read_dw(0x8000, 0x51, lo) && lo == 0xFEE01000;
    ok &= read_dw(0x8004, 0x52, hi) && hi == 0;
    ok &= read_dw(0x8008, 0x53, dat) && dat == 0x42;
    ok &= read_dw(0x800C, 0x54, ctl) && ctl == 0;
    printf("    table[0]: addr=0x%08x_%08x data=0x%x ctrl=0x%x\n", hi, lo, dat,
           ctl);

    for (int q = 0; q < 4; q++) {
      send_mwr(0x1300 + q * 8, 0x5151000000000000ULL | q);
      for (int i = 0; i < 5; i++)
        tick();
    }
    size_t log0 = mwr_log.size();
    dma_start(0xA0000000, 0x1300, 32, 0x7); // start + C2H + irq_en
    for (int i = 0; i < 300 && find_msi(log0) < 0; i++)
      tick();
    int m = find_msi(log0);
    if (m < 0) {
      printf("    no MSI-X message\n");
      ok = false;
    } else {
      const MwrLog &e = mwr_log[m];
      printf("    MSI-X: %s addr=0x%lx len=%u FBE=0x%x LBE=0x%x data=0x%x\n",
             e.hdr4dw ? "4DW" : "3DW", e.addr, e.len_dw, e.fbe, e.lbe, e.dw0);
      ok &= !e.hdr4dw && e.addr == 0xFEE01000 && e.len_dw == 1 &&
            e.fbe == 0xF && e.lbe == 0 && e.dw0 == 0x42;
      // Ordering: every data MWr of this DMA was sent before the message
      int data_mwrs = 0;
      for (size_t i = log0; i < mwr_log.size(); i++) {
        if (!is_msi_addr(mwr_log[i].addr)) {
          data_mwrs++;
          if ((int)i > m) {
            printf("    data MWr after MSI-X!\n");
            ok = false;
          }
        }
      }
      printf("    %d data MWr(s) before the interrupt\n", data_mwrs);
      ok &= data_mwrs > 0;
      // Data must have landed (posted ordering)
      for (int q = 0; q < 4; q++)
        ok &= host_mem[0xA0000000 + q * 8] == (0x5151000000000000ULL | q);
      // Exactly one message
      for (int i = 0; i < 50; i++)
        tick();
      ok &= find_msi(m + 1) < 0;
    }
    if (ok) {
      printf("  [OK] PASS\n");
      pass++;
    } else {
      printf("  [X] FAIL\n");
      fail++;
    }
  }

  // Test 11: PCIe Sniffer control write (clear/start/stop)
  // New interface: control/status both at 0x2000
  // Write [0]=start, [1]=stop, [2]=clear
  // Read  [0]=running, [1]=full
  mark_test(11);
  printf("Test 11: PCIe Sniffer control\n");
  send_mwr(0x2000, 0x4); // Clear
  for (int i = 0; i < 10; i++)
    tick();
  send_mwr(0x2000, 0x1); // Start
  for (int i = 0; i < 10; i++)
    tick();
  // Now read status at 0x2000 - should show running=1 in bit 0
  send_mrd(0x2000, 0x80);
  uint64_t status_data;
  if (wait_cpld_any(0x80, &status_data)) {
    uint32_t status = (uint32_t)status_data;
    bool running = status & 1;
    printf("    Status: 0x%08x, running=%d\n", status, running);
    if (running) {
      printf("  [OK] PASS\n");
      pass++;
    } else {
      printf("  [X] FAIL (sniffer not running after start)\n");
      fail++;
    }
  } else {
    printf("  [X] FAIL (no status response)\n");
    fail++;
  }
  {
    // Fill the trace: 80 BAR reads = 160 TLPs (MRd + CplD) > 124 entries.
    // It stops full at 124, and the last entry (0x100 + 123 x 64) is a
    // real TLP inside the 8 KB window
    for (int i = 0; i < 80; i++)
      bar_rd(0x1000);
    uint64_t st = bar_rd(0x2000), n = bar_rd(0x2010);
    uint64_t q6 = bar_rd(0x2000 + 0x100 + 123 * 64 + 48);
    bool ok = n == 124 && ((st >> 1) & 1) && ((q6 >> 1) & 0xFFFFFFFF) != 0;
    printf("    After 160 TLPs: entries %lu, full %lu, entry 123 timestamp "
           "%lu: %s\n",
           n, (st >> 1) & 1, (q6 >> 1) & 0xFFFFFFFF, ok ? "ok" : "WRONG");
    if (ok) {
      printf("  [OK] PASS (124 entries, last one readable)\n");
      pass++;
    } else {
      printf("  [X] FAIL (PCIe sniffer depth)\n");
      fail++;
    }
  }
  send_mwr(0x2000, 0x2); // Stop
  for (int i = 0; i < 10; i++)
    tick();

  // Test 12: AXI Slave Sniffer (watches BAR access)
  mark_test(12);
  printf("Test 12: AXI Slave Sniffer\n");
  // Clear and start AXI slave sniffer at 0x4000
  send_mwr(0x4000, 0x4); // Clear
  for (int i = 0; i < 10; i++)
    tick();
  send_mwr(0x4000, 0x1); // Start
  for (int i = 0; i < 10; i++)
    tick();

  // Check running
  send_mrd(0x4000, 0x81);
  if (wait_cpld_any(0x81, &status_data)) {
    bool running = status_data & 1;
    printf("    Status: 0x%lx, running=%d\n", status_data, running);
    if (!running) {
      printf("  [X] FAIL (not running after start)\n");
      fail++;
      goto test13;
    }
  } else {
    printf("  [X] FAIL (no status response)\n");
    fail++;
    goto test13;
  }

  // A RAM write (W one cycle after AW) and a DMA register write (AW and W
  // in the same cycle): both must appear as AW, W with data, B
  send_mwr(0x1000, 0xABCD1234);
  for (int i = 0; i < 10; i++)
    tick();
  send_mwr(0x0010, 0x12345678); // DMA host_addr (test 13 rewrites it)
  for (int i = 0; i < 10; i++)
    tick();

  // Stop and check the trace
  send_mwr(0x4000, 0x2); // Stop
  for (int i = 0; i < 10; i++)
    tick();

  {
    uint64_t n = bar_rd(0x4010), lost = bar_rd(0x4030);
    printf("    Entry count: %lu, lost: %lu\n", n, lost);
    auto find_write = [&](uint32_t addr, uint64_t data) {
      for (uint64_t i = 0; i + 2 < n && i < 128; i++) {
        SnfEntry a = snf_entry(0x4000, i);
        if (a.read || a.phase != 0 || a.addr != addr)
          continue;
        SnfEntry w = snf_entry(0x4000, i + 1), b = snf_entry(0x4000, i + 2);
        return !w.read && w.phase == 1 && w.addr == addr &&
               (uint32_t)w.data == (uint32_t)data && w.strb_resp == 0xFF &&
               w.last && !b.read && b.phase == 2 && b.strb_resp == 0 &&
               w.ts >= a.ts && b.ts > w.ts;
      }
      return false;
    };
    SnfEntry e0 = snf_entry(0x4000, 0);
    bool ram_ok = find_write(0x1000, 0xABCD1234);
    bool reg_ok = find_write(0x0010, 0x12345678);
    // Entry 0 is a real event (the start write's B or a later one), not
    // an empty slot: timestamp after the clear
    bool e0_ok = e0.ts != 0;
    printf("    RAM write AW/W/B %s, DMA reg write AW/W/B %s, entry 0 %s\n",
           ram_ok ? "ok" : "MISSING", reg_ok ? "ok" : "MISSING",
           e0_ok ? "ok" : "EMPTY");
    if (n > 0 && lost == 0 && ram_ok && reg_ok && e0_ok) {
      printf("  [OK] PASS\n");
      pass++;
    } else {
      printf("  [X] FAIL\n");
      fail++;
    }
  }

test13:
  // Test 13: AXI Master Sniffer (watches DMA to host)
  mark_test(13);
  printf("Test 13: AXI Master Sniffer\n");
  // Clear and start AXI master sniffer at 0x6000
  send_mwr(0x6000, 0x4); // Clear
  for (int i = 0; i < 10; i++)
    tick();
  send_mwr(0x6000, 0x1); // Start
  for (int i = 0; i < 10; i++)
    tick();

  // Check running
  send_mrd(0x6000, 0x83);
  if (wait_cpld_any(0x83, &status_data)) {
    bool running = status_data & 1;
    printf("    Status: 0x%lx, running=%d\n", status_data, running);
    if (!running) {
      printf("  [X] FAIL (not running after start)\n");
      fail++;
      goto done;
    }
  } else {
    printf("  [X] FAIL (no status response)\n");
    fail++;
    goto done;
  }

  // Trigger a DMA C2H (this generates AXI master traffic)
  // C2H = Card to Host = read from local RAM, write to host memory
  // Setup: write pattern to RAM, configure DMA, start
  send_mwr(0x1000, 0xD0AD0AD0); // Data to transfer
  for (int i = 0; i < 10; i++)
    tick();
  send_mwr(0x0010, 0x200000); // host_addr
  for (int i = 0; i < 5; i++)
    tick();
  send_mwr(0x0018, 0x1000); // local_addr (RAM)
  for (int i = 0; i < 5; i++)
    tick();
  send_mwr(0x0020, 8); // length = 8 bytes
  for (int i = 0; i < 5; i++)
    tick();
  send_mwr(0x0000, 0x3); // Start C2H (dir=1, start=1)
  for (int i = 0; i < 200; i++)
    tick(); // Wait longer for DMA

  // Stop and check counts
  send_mwr(0x6000, 0x2); // Stop
  for (int i = 0; i < 10; i++)
    tick();

  // Check aw_count (AW transactions seen)
  send_mrd(0x6018, 0x85); // Read aw_count
  if (wait_cpld_any(0x85, &status_data)) {
    printf("    AW count: %lu\n", status_data);
  }

  {
    // 8 B C2H on the host port: exactly AW, W (lane 0 = the RAM data,
    // strobe 0xFF, last), B, and nothing lost
    uint64_t n = bar_rd(0x6010), lost = bar_rd(0x6030);
    SnfEntry a = snf_entry(0x6000, 0), w = snf_entry(0x6000, 1),
             b = snf_entry(0x6000, 2);
    bool ok = n == 3 && lost == 0 && !a.read && a.phase == 0 &&
              a.addr == 0x200000 && a.len == 0 && !w.read && w.phase == 1 &&
              (uint32_t)w.data == 0xD0AD0AD0 && w.strb_resp == 0xFF && w.last &&
              !b.read && b.phase == 2 && b.ts > w.ts && w.ts >= a.ts;
    printf("    Master trace: %lu entries, lost %lu, AW 0x%x / W 0x%lx strb "
           "0x%02x last %d / B phase %d: %s\n",
           n, lost, a.addr, w.data, w.strb_resp, w.last, b.phase,
           ok ? "AW, W, B" : "WRONG");
    if (ok) {
      printf("  [OK] PASS (exact AW / W / B)\n");
      pass++;
    } else {
      printf("  [X] FAIL (master trace)\n");
      fail++;
    }
  }

  send_mrd(0x6010, 0x84); // Read entry_count
  if (wait_cpld_any(0x84, &status_data)) {
    printf("    Entry count: %lu\n", status_data);
    if (status_data > 0) {
      // Read first trace entry to verify new burst fields
      // Entry 0 is at 0x6040 (0x6000 + 0x40)
      // QW0: {24'b0, len[7:0], addr[31:0]}
      // QW2: {beat_num[15:0], timestamp[31:0], 16'b0}
      // QW3: {48'b0, last, channel, phase[1:0], strb_resp[7:0]}

      uint64_t qw0, qw2, qw3;
      send_mrd(0x6040, 0x86); // QW0
      if (wait_cpld_any(0x86, &qw0)) {
        uint32_t addr = qw0 & 0xFFFFFFFF;
        uint8_t len = (qw0 >> 32) & 0xFF;
        printf("    Entry 0 QW0: addr=0x%08x, len=%d (burst=%d beats)\n", addr,
               len, len + 1);
      }

      send_mrd(0x6050, 0x87); // QW2
      if (wait_cpld_any(0x87, &qw2)) {
        uint32_t timestamp = (qw2 >> 16) & 0xFFFFFFFF;
        uint16_t beat_num = (qw2 >> 48) & 0xFFFF;
        printf("    Entry 0 QW2: timestamp=%u, beat_num=%d\n", timestamp,
               beat_num);
      }

      send_mrd(0x6058, 0x88); // QW3
      if (wait_cpld_any(0x88, &qw3)) {
        uint8_t strb_resp = qw3 & 0xFF;
        uint8_t phase = (qw3 >> 8) & 0x3;
        uint8_t channel = (qw3 >> 10) & 0x1;
        uint8_t last = (qw3 >> 11) & 0x1;
        const char *phase_str[] = {"addr", "data", "resp", "?"};
        const char *chan_str[] = {"Write", "Read"};
        printf("    Entry 0 QW3: %s %s, last=%d, strb/resp=0x%02x\n",
               chan_str[channel], phase_str[phase], last, strb_resp);
      }

      printf("  [OK] PASS\n");
      pass++;
    } else {
      // Check if host_mem got the DMA write
      if (host_mem.count(0x200000) && host_mem[0x200000] != 0) {
        printf("    Note: DMA worked (host_mem[0x200000]=0x%lx) but sniffer "
               "didn't capture\n",
               host_mem[0x200000]);
      }
      printf("  [X] FAIL (no DMA entries captured)\n");
      fail++;
    }
  } else {
    printf("  [X] FAIL (no entry_count response)\n");
    fail++;
  }

  // Test 14: 32-bit BAR access (CPU writel/readl)
  // 1-DW requests must hit the right DW of the 64-bit word, and the CplD for
  // a 1-DW read must have Length=1, Byte Count=4, Lower Address = offset.
  mark_test(14);
  printf("Test 14: 32-bit BAR access (1-DW MWr/MRd)\n");
  {
    bool ok = true;
    send_mwr(0x1500, 0x1111111122222222ULL);
    for (int i = 0; i < 10; i++)
      tick();
    send_mwr32(0x1504, 0xAAAAAAAA); // upper DW only
    for (int i = 0; i < 10; i++)
      tick();
    send_mwr32(0x1500, 0xBBBBBBBB); // lower DW only
    for (int i = 0; i < 10; i++)
      tick();
    send_mrd(0x1500, 0x60);
    uint64_t q = 0;
    ok &= wait_cpld_any(0x60, &q) && q == 0xAAAAAAAABBBBBBBBULL;
    uint32_t lo = 0, hi = 0;
    ok &= read_dw(0x1500, 0x61, lo) && lo == 0xBBBBBBBB;
    ok &= read_dw(0x1504, 0x62, hi) && hi == 0xAAAAAAAA;
    printf("    QW=0x%016lx DW0=0x%08x DW1=0x%08x\n", q, lo, hi);
    if (ok) {
      printf("  [OK] PASS\n");
      pass++;
    } else {
      printf("  [X] FAIL\n");
      fail++;
    }
  }

  // Test 15: Completion header fields for multi-CplD and odd-length reads
  mark_test(15);
  printf("Test 15: CplD Length/Byte Count/Lower Address\n");
  {
    bool ok = true;
    CplInfo a, b, c;
    // 64 B read at 0x1020 crosses the 64 B RCB at 0x1040 -> 2 CplDs:
    // (8 DW, BC 64, LA 0x20), (8 DW, BC 32, LA 0x40)
    send_mrd(0x1020, 0x63, 16);
    ok &= wait_cpl_info(0x63, a) && a.len_dw == 8 && a.byte_count == 64 &&
          a.lower_addr == 0x20;
    ok &= wait_cpl_info(0x63, b) && b.len_dw == 8 && b.byte_count == 32 &&
          b.lower_addr == 0x40;
    printf(
        "    64B@0x1020: [len=%u bc=%u la=0x%02x] [len=%u bc=%u la=0x%02x]\n",
        a.len_dw, a.byte_count, a.lower_addr, b.len_dw, b.byte_count,
        b.lower_addr);
    // 3 DW read -> one CplD of exactly 3 DW
    send_mrd(0x1500, 0x64, 3);
    ok &= wait_cpl_info(0x64, c) && c.len_dw == 3 && c.byte_count == 12;
    printf("    3DW: [len=%u bc=%u]\n", c.len_dw, c.byte_count);
    if (ok) {
      printf("  [OK] PASS\n");
      pass++;
    } else {
      printf("  [X] FAIL\n");
      fail++;
    }
  }

  // Test 16: Masked vector -> pending bit; unmask -> message, pending clear
  mark_test(16);
  printf("Test 16: MSI-X mask and Pending Bit Array\n");
  {
    bool ok = true;
    msix_program(0, 0xFEE02000, 0x77, true);
    host_mem[0xB0000000] = 0x1234;
    size_t log0 = mwr_log.size();
    dma_start(0xB0000000, 0x1600, 8, 0x5); // H2C + irq_en
    for (int i = 0; i < 300 + lat_pad(); i++)
      tick();
    ok &= find_msi(log0) < 0;
    uint32_t pba = 0;
    ok &= read_dw(0x8800, 0x65, pba) && pba == 1;
    printf("    masked: msi=%s PBA=0x%x\n",
           find_msi(log0) < 0 ? "none" : "SENT", pba);
    send_mwr32(0x800C, 0); // unmask
    for (int i = 0; i < 50 && find_msi(log0) < 0; i++)
      tick();
    int m = find_msi(log0);
    ok &= m >= 0 && mwr_log[m].dw0 == 0x77 && mwr_log[m].addr == 0xFEE02000;
    ok &= read_dw(0x8800, 0x66, pba) && pba == 0;
    printf("    unmasked: msi=%s PBA=0x%x\n", m >= 0 ? "sent" : "none", pba);
    if (ok) {
      printf("  [OK] PASS\n");
      pass++;
    } else {
      printf("  [X] FAIL\n");
      fail++;
    }
  }

  // Test 17: irq_en=0 -> no message; 64-bit message address -> 4DW header
  mark_test(17);
  printf("Test 17: irq_en gating and 64-bit MSI-X address\n");
  {
    bool ok = true;
    msix_program(0, 0x00000001FEE03000ULL, 0x99, false);
    size_t log0 = mwr_log.size();
    dma_start(0xB0000000, 0x1600, 8, 0x1); // H2C, irq_en=0
    for (int i = 0; i < 300 + lat_pad(); i++)
      tick();
    bool none = true;
    for (size_t i = log0; i < mwr_log.size(); i++)
      none &= mwr_log[i].dw0 != 0x99;
    ok &= none;
    dma_start(0xB0000000, 0x1600, 8, 0x5); // H2C + irq_en
    const MwrLog *e = nullptr;
    for (int i = 0; i < 300 + lat_pad() && !e; i++) {
      tick();
      for (size_t j = log0; j < mwr_log.size(); j++)
        if (mwr_log[j].addr == 0x00000001FEE03000ULL)
          e = &mwr_log[j];
    }
    ok &= e && e->hdr4dw && e->len_dw == 1 && e->fbe == 0xF && e->lbe == 0 &&
          e->dw0 == 0x99;
    printf("    irq_en=0: %s; 64-bit: %s\n", none ? "no msg" : "MSG SENT",
           e ? (e->hdr4dw ? "4DW ok" : "3DW (wrong)") : "none");
    if (ok) {
      printf("  [OK] PASS\n");
      pass++;
    } else {
      printf("  [X] FAIL\n");
      fail++;
    }
  }

  // Test 18: Address decode - 0x8000 no longer aliases DMA, unmapped reads 0
  //          (0x9000 is the DDR test block, 0xA000 the PCIe status page,
  //          0xB000 up unmapped)
  mark_test(18);
  printf("Test 18: Address decode (MSI-X region, unmapped space)\n");
  {
    bool ok = true;
    send_mwr(0x0010, 0x1122334455667788ULL); // DMA host_addr
    for (int i = 0; i < 10; i++)
      tick();
    send_mwr(0x8010, 0xFFFFFFFF00000000ULL); // table[1] addr, not DMA
    for (int i = 0; i < 10; i++)
      tick();
    send_mwr(0xB000, 0xDEADDEADDEADDEADULL); // unmapped: ignored
    for (int i = 0; i < 10; i++)
      tick();
    send_mwr(0xA010, 0xDEADDEADDEADDEADULL); // status page: read-only
    for (int i = 0; i < 10; i++)
      tick();
    uint64_t q = 0;
    send_mrd(0x0010, 0x67);
    ok &= wait_cpld_any(0x67, &q) && q == 0x1122334455667788ULL;
    send_mrd(0xB000, 0x68);
    ok &= wait_cpld_any(0x68, &q) && q == 0;
    send_mrd(0xA010, 0x6B); // CAPS: MAX_RD, a power of 2 from 1 to 64
    ok &= wait_cpld_any(0x6B, &q) && q >= 1 && q <= 64 && !(q & (q - 1));
    send_mrd(0xA040, 0x6C); // status page, unused offset
    ok &= wait_cpld_any(0x6C, &q) && q == 0;
    send_mrd(0xF008, 0x69);
    ok &= wait_cpld_any(0x69, &q) && q == 0;
    // 0x9000: DDR test STATUS: PLL, reset done, cal_success (local / AFI)
    // and ready once the DDR model has calibrated, afi_wlat of the model
    send_mrd(0x9000, 0x6A);
    ok &= wait_cpld_any(0x6A, &q) && (q & 0x7F) == 0x57 &&
          ((q >> 16) & 0x3F) == (uint64_t)ddr_m.wlat;
    if (ok) {
      printf("  [OK] PASS\n");
      pass++;
    } else {
      printf("  [X] FAIL\n");
      fail++;
    }
  }

  // Test 19: C2H with completion write-back
  // Record {seq, dir=1, done=1} lands at wb_addr after every data MWr.
  mark_test(19);
  printf("Test 19: C2H completion write-back\n");
  {
    bool ok = true;
    const uint64_t WB = 0x1C0000000ULL;
    uint64_t seq0 = 0;
    send_mrd(0x0038, 0x70);
    ok &= wait_cpld_any(0x70, &seq0);
    for (int q = 0; q < 32; q++) {
      send_mwr(0x1700 + q * 8, 0x1919000000000000ULL | q);
      for (int i = 0; i < 5; i++)
        tick();
    }
    host_mem.erase(WB);
    send_mwr(0x0030, WB);
    for (int i = 0; i < 5; i++)
      tick();
    size_t log0 = mwr_log.size();
    dma_start(0x1A0000000ULL, 0x1700, 256, 0xB); // start + C2H + wb_en
    int wb_idx = -1;
    for (int i = 0; i < 300 && wb_idx < 0; i++) {
      tick();
      for (size_t j = log0; j < mwr_log.size(); j++)
        if (mwr_log[j].addr == WB)
          wb_idx = (int)j;
    }
    uint64_t exp = ((seq0 + 1) << 32) | 0x3;
    ok &= wb_idx >= 0 && host_mem.count(WB) && host_mem[WB] == exp;
    int data_before = 0;
    for (size_t j = log0; j < mwr_log.size(); j++) {
      if (mwr_log[j].addr == WB || is_msi_addr(mwr_log[j].addr))
        continue;
      if ((int)j > wb_idx)
        ok = false; // data after the record
      else
        data_before++;
    }
    ok &= data_before == 1; // 256 B = one MWr (TLPs up to 512 B)
    for (int q = 0; q < 32; q++)
      ok &= host_mem[0x1A0000000ULL + q * 8] == (0x1919000000000000ULL | q);
    uint64_t seq1 = 0, st = 0;
    send_mrd(0x0038, 0x71);
    ok &= wait_cpld_any(0x71, &seq1) && seq1 == seq0 + 1;
    send_mrd(0x0008, 0x72);
    ok &= wait_cpld_any(0x72, &st) && (st & 2);
    printf("    record=0x%016lx (exp 0x%016lx), %d data MWr before it, "
           "seq %lu->%lu\n",
           host_mem.count(WB) ? host_mem[WB] : 0, exp, data_before, seq0, seq1);
    if (ok) {
      printf("  [OK] PASS\n");
      pass++;
    } else {
      printf("  [X] FAIL\n");
      fail++;
    }
  }

  // Test 20: H2C with write-back and MSI-X: data -> record -> interrupt
  mark_test(20);
  printf("Test 20: H2C write-back + MSI-X ordering\n");
  {
    bool ok = true;
    const uint64_t WB = 0x1C0000040ULL;
    msix_program(0, 0xFEE04000, 0x55, false);
    host_mem[0x1B0000000ULL] = 0x2020202020202020ULL;
    host_mem.erase(WB);
    send_mwr(0x0030, WB);
    for (int i = 0; i < 5; i++)
      tick();
    uint64_t seq0 = 0;
    send_mrd(0x0038, 0x73);
    ok &= wait_cpld_any(0x73, &seq0);
    size_t log0 = mwr_log.size();
    dma_start(0x1B0000000ULL, 0x1780, 8, 0xD); // start + H2C + irq + wb
    for (int i = 0; i < 400 + lat_pad() && find_msi(log0) < 0; i++)
      tick();
    int msi = find_msi(log0), wb_idx = -1;
    for (size_t j = log0; j < mwr_log.size(); j++)
      if (mwr_log[j].addr == WB)
        wb_idx = (int)j;
    ok &= wb_idx >= 0 && msi > wb_idx;
    ok &= host_mem.count(WB) && host_mem[WB] == (((seq0 + 1) << 32) | 0x1);
    ok &= msi >= 0 && mwr_log[msi].dw0 == 0x55;
    uint64_t q = 0;
    send_mrd(0x1780, 0x74);
    ok &= wait_cpld_any(0x74, &q) && q == 0x2020202020202020ULL;
    printf("    record@%d MSI-X@%d record=0x%016lx\n", wb_idx, msi,
           host_mem.count(WB) ? host_mem[WB] : 0);
    if (ok) {
      printf("  [OK] PASS\n");
      pass++;
    } else {
      printf("  [X] FAIL\n");
      fail++;
    }
  }

  // Test 21: wb_en=0 -> no record write (n-1 behaviour), seq still counts
  mark_test(21);
  printf("Test 21: write-back disabled\n");
  {
    bool ok = true;
    const uint64_t WB = 0x1C0000080ULL;
    host_mem.erase(WB);
    send_mwr(0x0030, WB);
    for (int i = 0; i < 5; i++)
      tick();
    uint64_t seq0 = 0, seq1 = 0, st = 0;
    send_mrd(0x0038, 0x75);
    ok &= wait_cpld_any(0x75, &seq0);
    size_t log0 = mwr_log.size();
    dma_start(0x1A0000000ULL, 0x1700, 32, 0x3); // C2H, no wb, no irq
    for (int i = 0; i < 300; i++)
      tick();
    for (size_t j = log0; j < mwr_log.size(); j++)
      ok &= mwr_log[j].addr != WB && !is_msi_addr(mwr_log[j].addr);
    ok &= !host_mem.count(WB);
    send_mrd(0x0008, 0x76);
    ok &= wait_cpld_any(0x76, &st) && (st & 2);
    send_mrd(0x0038, 0x77);
    ok &= wait_cpld_any(0x77, &seq1) && seq1 == seq0 + 1;
    if (ok) {
      printf("  [OK] PASS\n");
      pass++;
    } else {
      printf("  [X] FAIL\n");
      fail++;
    }
  }

  {
    //=========================================================================
    // Variable-length TLPs, byte-exact DMA (docs/2-pcie-bridge/tlp-rules.md)
    //=========================================================================
    // Guard bytes around every range must stay untouched; every TLP the DUT
    // sends is checked (MPS, 4 KB, byte enables, <= 512 B, TX credits).
    auto host_put = [](uint64_t a, uint8_t v) {
      uint64_t &q = host_mem[a & ~7ULL];
      int sh = (int)(a & 7) * 8;
      q = (q & ~(0xFFULL << sh)) | ((uint64_t)v << sh);
    };
    auto host_get = [](uint64_t a) -> uint8_t {
      auto it = host_mem.find(a & ~7ULL);
      return it == host_mem.end() ? 0 : (uint8_t)(it->second >> ((a & 7) * 8));
    };
    static uint8_t qtag = 0x90;
    auto bar_read = [&](uint32_t addr) -> uint64_t {
      uint8_t tag = qtag++;
      if (qtag > 0xEF)
        qtag = 0x90;
      CplInfo ci;
      send_mrd(addr, tag);
      // long enough for a CplD that waits for CPL credits (test 30)
      if (!wait_cpl_info(tag, ci, 3000))
        return 0xBAD0BAD0BAD0BAD0ULL;
      return ((uint64_t)ci.dw[1] << 32) | ci.dw[0];
    };
    auto ram_fill = [&](uint32_t lo, uint32_t hi, uint8_t (*f)(uint32_t)) {
      for (uint32_t q = lo & ~7u; q < hi; q += 8) {
        uint64_t v = 0;
        for (int b = 0; b < 8; b++)
          v |= (uint64_t)f(q + b) << (8 * b);
        send_mwr(q, v);
        for (int i = 0; i < 3; i++)
          tick();
      }
    };
    auto wait_done = [&](int timeout = 20000) -> uint64_t {
      for (int t = 0; t < timeout; t += 50) {
        for (int i = 0; i < 50; i++)
          tick();
        uint64_t st = bar_read(0x0008);
        if (st & 2)
          return st;
      }
      return 0;
    };
    auto check_tlps = [&](const char *what) {
      bool ok = tlp_violations.empty() && crdt_violations.empty();
      for (size_t i = 0; i < tlp_violations.size() && i < 5; i++)
        printf("    TLP RULE (%s): %s\n", what, tlp_violations[i].c_str());
      for (size_t i = 0; i < crdt_violations.size() && i < 5; i++)
        printf("    TX CREDIT (%s): %s\n", what, crdt_violations[i].c_str());
      tlp_violations.clear();
      crdt_violations.clear();
      return ok;
    };
    static uint32_t pat_seed = 0;
    auto pat = [](uint64_t a) -> uint8_t {
      return (uint8_t)((a * 131u + (a >> 8) * 7u + pat_seed) & 0xFF);
    };
    auto sentinel = [](uint32_t) -> uint8_t { return 0xEE; };

    // One H2C or C2H transfer of len bytes, host byte address h, local byte
    // address l (same offset in 8 bytes), checked byte by byte with 16 guard
    // bytes on each side. ctrl_extra: e.g. 0x10 = align64.
    auto xfer = [&](bool c2h, uint64_t h, uint32_t l, uint32_t len,
                    uint32_t ctrl_extra, std::string &why) -> bool {
      pat_seed++;
      uint32_t g_lo = (l >= 0x1010) ? l - 16 : 0x1000;
      uint32_t g_hi = (l + len + 16 <= 0x2000) ? l + len + 16 : 0x2000;
      if (c2h) {
        // RAM: pattern in range (indexed by host address), sentinel around
        ram_fill(g_lo, g_hi, sentinel);
        for (uint32_t q = l & ~7u; q < l + len; q += 8) {
          uint64_t v = 0;
          for (int b = 0; b < 8; b++) {
            uint32_t la = q + b;
            // outside the range: 0xA5, different from the host guard 0xEE,
            // so a write of the whole QW (ignored strobes) is detected
            uint8_t byte = (la >= l && la < l + len) ? pat(h + (la - l)) : 0xA5;
            v |= (uint64_t)byte << (8 * b);
          }
          send_mwr(q, v);
          for (int i = 0; i < 3; i++)
            tick();
        }
        for (uint64_t a = h - 16; a < h + len + 16; a++)
          host_put(a, 0xEE);
      } else {
        ram_fill(g_lo, g_hi, sentinel);
        for (uint64_t a = h - 16; a < h + len + 16; a++)
          host_put(a, (a >= h && a < h + len) ? pat(a) : 0x55);
      }
      for (int i = 0; i < 20; i++)
        tick();
      dma_start(h, l, len, (c2h ? 0x3 : 0x1) | ctrl_extra);
      uint64_t st = wait_done();
      if (!(st & 2)) {
        why = "timeout";
        return false;
      }
      if (st & 4) {
        why = "error bit set";
        return false;
      }
      if (c2h) {
        for (uint64_t a = h - 16; a < h + len + 16; a++) {
          uint8_t exp = (a >= h && a < h + len) ? pat(a) : 0xEE;
          if (host_get(a) != exp) {
            char m[96];
            snprintf(m, sizeof(m), "host byte 0x%lx = 0x%02x, expected 0x%02x",
                     (unsigned long)a, host_get(a), exp);
            why = m;
            return false;
          }
        }
      } else {
        for (uint32_t q = g_lo & ~7u; q < g_hi; q += 8) {
          uint64_t v = bar_read(q);
          for (int b = 0; b < 8; b++) {
            uint32_t la = q + b;
            if (la < g_lo || la >= g_hi)
              continue;
            uint8_t got = (uint8_t)(v >> (8 * b));
            uint8_t exp = (la >= l && la < l + len) ? pat(h + (la - l)) : 0xEE;
            if (got != exp) {
              char m[96];
              snprintf(m, sizeof(m), "RAM byte 0x%x = 0x%02x, expected 0x%02x",
                       la, got, exp);
              why = m;
              return false;
            }
          }
        }
      }
      return true;
    };

    // Test 22/23: byte-exact lengths, aligned and unaligned (same offset)
    for (int dir = 0; dir < 2; dir++) {
      bool c2h = dir == 1;
      mark_test(22 + dir);
      printf("Test %d: %s byte-exact lengths and offsets\n", 22 + dir,
             c2h ? "C2H" : "H2C");
      bool ok = true;
      int runs = 0;
      struct {
        uint32_t len, off;
      } cases[] = {{1, 0},   {3, 0},   {4, 0},   {8, 0},    {70, 0},  {72, 0},
                   {128, 0}, {1, 5},   {3, 1},   {13, 3},   {70, 6},  {130, 2},
                   {255, 7}, {512, 0}, {513, 1}, {1000, 5}, {4096, 0}};
      for (auto &c : cases) {
        uint64_t h = 0x1B0000000ULL + 0x200 + c.off;
        uint32_t l = (c.len == 4096) ? 0x1000 : 0x1200 + c.off;
        size_t mw0 = mwr_log.size(), mr0 = mrd_log.size();
        std::string why;
        bool r = xfer(c2h, h, l, c.len, 0, why);
        // TLP count: ceil(beats / 64) host requests (512 B TLPs)
        int beats = (int)((c.off + c.len + 7) / 8);
        int exp_tlps = (beats + 63) / 64;
        int got_tlps =
            c2h ? (int)(mwr_log.size() - mw0) : (int)(mrd_log.size() - mr0);
        if (r && got_tlps != exp_tlps) {
          r = false;
          why = "host TLPs " + std::to_string(got_tlps) + ", expected " +
                std::to_string(exp_tlps);
        } else if (!r) {
          why += " (host TLPs " + std::to_string(got_tlps) + ")";
        }
        r &= check_tlps(c2h ? "C2H" : "H2C");
        runs++;
        if (!r)
          printf("    len=%u off=%u: %s\n", c.len, c.off, why.c_str());
        ok &= r;
      }
      if (ok) {
        printf("  [OK] PASS (%d transfers, guards intact, %s)\n", runs,
               c2h ? "MWr BEs exact" : "RAM strobes exact");
        pass++;
      } else {
        printf("  [X] FAIL\n");
        fail++;
      }
    }

    // Test 24: transfers crossing a 4 KB host boundary are split there
    mark_test(24);
    printf("Test 24: 4 KB boundary split\n");
    {
      bool ok = true;
      for (int dir = 0; dir < 2; dir++) {
        bool c2h = dir == 1;
        uint64_t h = 0x1C0000F00ULL + 3; // 0x100 bytes before the boundary
        size_t mw0 = mwr_log.size(), mr0 = mrd_log.size();
        std::string why;
        bool r = xfer(c2h, h, 0x1403, 600, 0, why);
        bool split_at_4k = false;
        if (c2h) {
          for (size_t i = mw0; i < mwr_log.size(); i++)
            split_at_4k |=
                (mwr_log[i].addr + mwr_log[i].len_dw * 4) == 0x1C0001000ULL;
        } else {
          for (size_t i = mr0; i < mrd_log.size(); i++)
            split_at_4k |=
                (mrd_log[i].addr + mrd_log[i].bytes) == 0x1C0001000ULL;
        }
        r &= split_at_4k && check_tlps("4K");
        if (!r)
          printf("    %s: %s split_at_4k=%d\n", c2h ? "C2H" : "H2C",
                 why.c_str(), split_at_4k);
        ok &= r;
      }
      if (ok) {
        printf("  [OK] PASS (H2C and C2H end a TLP exactly at the boundary)\n");
        pass++;
      } else {
        printf("  [X] FAIL\n");
        fail++;
      }
    }

    // Test 25: different byte offsets -> refused, error + done, no TLPs
    mark_test(25);
    printf("Test 25: misaligned offsets refused\n");
    {
      bool ok = true;
      const uint64_t WB = 0x1C0002000ULL;
      send_mwr(0x0030, WB);
      for (int i = 0; i < 5; i++)
        tick();
      host_mem.erase(WB);
      size_t mw0 = mwr_log.size(), mr0 = mrd_log.size();
      dma_start(0x1B0000001ULL, 0x1202, 16, 0x9); // H2C + wb_en, 1 vs 2
      uint64_t st = wait_done();
      ok &= (st & 2) && (st & 4);
      size_t data_mwr = 0;
      for (size_t i = mw0; i < mwr_log.size(); i++)
        data_mwr += mwr_log[i].addr != WB;
      ok &= data_mwr == 0 && mrd_log.size() == mr0;
      ok &= host_mem.count(WB) && (host_mem[WB] & 0x7) == 0x5; // err, H2C, done
      std::string why;
      ok &= xfer(false, 0x1B0000000ULL + 0x300, 0x1300, 16, 0, why); // recovers
      printf("    status=0x%lx record=0x%016lx\n", (unsigned long)st,
             (unsigned long)(host_mem.count(WB) ? host_mem[WB] : 0));
      if (ok) {
        printf("  [OK] PASS\n");
        pass++;
      } else {
        printf("  [X] FAIL (%s)\n", why.c_str());
        fail++;
      }
    }

    // Test 26: host completion splitting variants (RCB multiples, whole)
    mark_test(26);
    printf("Test 26: H2C with random and whole-request completions\n");
    {
      bool ok = true;
      for (int pol = 1; pol <= 2; pol++) {
        cpl_policy = pol;
        for (int rep = 0; rep < 3; rep++) {
          std::string why;
          bool r = xfer(false, 0x1B0000000ULL + 0x40 * rep + rep, 0x1100 + rep,
                        1000 + rep * 17, 0, why);
          r &= check_tlps("split");
          if (!r)
            printf("    policy %d rep %d: %s\n", pol, rep, why.c_str());
          ok &= r;
        }
      }
      // Host start not 64 B aligned (8 / 24 / 40 B into a block, plus a byte
      // offset): the first CplD ends at the RCB after 7 / 5 / 3 QWs, so later
      // CplD beats land at buffer positions that are not a multiple of 4
      for (int pol = 0; pol <= 2; pol++) {
        cpl_policy = pol;
        for (int q : {8, 24, 40}) {
          std::string why;
          bool r =
              xfer(false, 0x1B0001000ULL + q + 3, 0x1100 + q + 3, 777, 0, why);
          r &= check_tlps("split, unaligned start");
          if (!r)
            printf("    policy %d start +%d: %s\n", pol, q + 3, why.c_str());
          ok &= r;
        }
      }
      cpl_policy = 0;
      if (ok) {
        printf("  [OK] PASS\n");
        pass++;
      } else {
        printf("  [X] FAIL\n");
        fail++;
      }
    }

    // Test 27: align64 - first TLP ends on a 64 B boundary
    mark_test(27);
    printf("Test 27: align64 chunking\n");
    {
      bool ok = true;
      size_t mw0 = mwr_log.size();
      std::string why;
      ok &= xfer(true, 0x1B0000020ULL, 0x1220, 256, 0x10, why);
      std::vector<int> lens;
      for (size_t i = mw0; i < mwr_log.size(); i++)
        lens.push_back(mwr_log[i].len_dw * 4);
      ok &= lens.size() == 2 && lens[0] == 32 && lens[1] == 224;
      ok &= mwr_log.size() > mw0 + 1 && (mwr_log[mw0 + 1].addr & 63) == 0;
      size_t mw1 = mwr_log.size();
      ok &= xfer(true, 0x1B0000020ULL, 0x1220, 256, 0, why); // without align64
      ok &= (mwr_log.size() - mw1) == 1;
      ok &= check_tlps("align64");
      printf("    align64 MWr sizes:");
      for (int x : lens)
        printf(" %d", x);
      printf(" B; without: %zu MWr\n", mwr_log.size() - mw1);
      if (ok) {
        printf("  [OK] PASS\n");
        pass++;
      } else {
        printf("  [X] FAIL (%s)\n", why.c_str());
        fail++;
      }
    }

    // Test 28: 512 B TLPs (multi-beat TX) and burst_len
    mark_test(28);
    printf("Test 28: 512 B TLPs and burst_len\n");
    {
      bool ok = true;
      std::string why;
      for (int dir = 0; dir < 2; dir++) {
        bool c2h = dir == 1;
        size_t mw0 = mwr_log.size(), mr0 = mrd_log.size();
        uint64_t mb0 = tx_multi_beat;
        bool r = xfer(c2h, 0x1D0000000ULL, 0x1000, 4096, 0, why);
        std::vector<int> lens;
        if (c2h)
          for (size_t i = mw0; i < mwr_log.size(); i++)
            lens.push_back(mwr_log[i].len_dw * 4);
        else
          for (size_t i = mr0; i < mrd_log.size(); i++)
            lens.push_back(mrd_log[i].bytes);
        bool all512 = lens.size() == 8;
        for (int x : lens)
          all512 &= x == 512;
        r &= all512 && check_tlps("512");
        if (c2h)
          r &= tx_multi_beat - mb0 == 8; // every 512 B MWr is 4 beats
        printf(
            "    %s 4 KB: %zu TLPs of %d B%s\n", c2h ? "C2H" : "H2C",
            lens.size(), lens.empty() ? 0 : lens[0],
            c2h ? (", " + std::to_string(tx_multi_beat - mb0) + " multi-beat")
                      .c_str()
                : "");
        ok &= r;
      }
      // burst_len caps the TLP size; 100 is clamped to 64
      for (int bl : {4, 16, 33, 64, 100}) {
        send_mwr(0x0028, bl);
        for (int i = 0; i < 5; i++)
          tick();
        int eff = bl > 64 ? 64 : bl;
        uint64_t rb = bar_read(0x0028);
        for (int dir = 0; dir < 2; dir++) {
          bool c2h = dir == 1;
          size_t mw0 = mwr_log.size(), mr0 = mrd_log.size();
          bool r = xfer(c2h, 0x1D0000100ULL + 5, 0x1105, 1000, 0, why);
          int beats = (5 + 1000 + 7) / 8, exp_n = (beats + eff - 1) / eff;
          int n = 0, maxb = 0;
          if (c2h)
            for (size_t i = mw0; i < mwr_log.size(); i++, n++)
              maxb = std::max(maxb, (int)mwr_log[i].len_dw * 4);
          else
            for (size_t i = mr0; i < mrd_log.size(); i++, n++)
              maxb = std::max(maxb, mrd_log[i].bytes);
          r &= rb == (uint64_t)eff && n == exp_n && maxb <= eff * 8 &&
               check_tlps("burst_len");
          if (!r)
            printf("    burst_len %d (reads %lu) %s: %d TLPs (exp %d), max %d "
                   "B %s\n",
                   bl, (unsigned long)rb, c2h ? "C2H" : "H2C", n, exp_n, maxb,
                   why.c_str());
          ok &= r;
        }
      }
      send_mwr(0x0028, 64);
      for (int i = 0; i < 5; i++)
        tick();
      if (ok) {
        printf("  [OK] PASS\n");
        pass++;
      } else {
        printf("  [X] FAIL\n");
        fail++;
      }
    }

    // Test 29: TX backpressure inside multi-beat TLPs
    mark_test(29);
    printf("Test 29: TX backpressure (tx_st_ready low 40%% of cycles)\n");
    {
      bool ok = true;
      std::string why;
      tx_bp_pct = 40;
      uint64_t mb0 = tx_multi_beat;
      ok &= xfer(true, 0x1D0000000ULL, 0x1000, 4096, 0, why);
      ok &= xfer(false, 0x1D0001000ULL + 3, 0x1003, 2000, 0, why);
      ok &= xfer(true, 0x1D0002000ULL + 7, 0x1407, 1001, 0, why);
      ok &= check_tlps("backpressure");
      tx_bp_pct = 0;
      ok &= tx_multi_beat > mb0;
      if (ok) {
        printf("  [OK] PASS (%lu multi-beat TLPs under backpressure)\n",
               (unsigned long)(tx_multi_beat - mb0));
        pass++;
      } else {
        printf("  [X] FAIL (%s)\n", why.c_str());
        fail++;
      }
    }

    // Test 30: finite TX credits (re-init), status register 0xA000
    mark_test(30);
    printf("Test 30: finite TX credits\n");
    {
      bool ok = true;
      std::string why;
      auto reinit = [&](rtile::TxCredits::Grant p, rtile::TxCredits::Grant np,
                        rtile::TxCredits::Grant cpl, int delay) {
        for (int i = 0; i < 200; i++)
          tick(); // idle
        tx_crdt = rtile::TxCredits(p, np, cpl, delay);
        for (int i = 0; i < 500 && !tx_crdt.init_done(); i++)
          tick();
        for (int i = 0; i < 10; i++)
          tick();
        return tx_crdt.init_done();
      };
      rtile::TxCredits::Grant gp, gnp, gcpl, inf;
      gp.infinite = gnp.infinite = gcpl.infinite = false;
      gp.hdr = 2;
      gp.data = 40; // one 512 B MWr (32) at a time
      gnp.hdr = 1;
      gnp.data = 1;
      gcpl.hdr = 2;
      gcpl.data = 8; // two 64 B CplDs
      printf("    before re-init: early=%lu\n",
             (unsigned long)(bar_read(0xA008) & 0xFFFF));
      ok &= reinit(gp, gnp, gcpl, 300);
      uint64_t st0 = bar_read(0xA000);
      auto fld = [&](int t) { return (st0 >> (t * 20)) & 0xFFFFF; };
      // P and NP: done_h, done_d set, inf clear; P holds 2 hdr / 40 data
      bool st_ok = ((fld(0) >> 16) == 0xC) && ((fld(0) >> 10 & 0x3F) == 2) &&
                   ((fld(0) & 0x3FF) == 40) && ((fld(1) >> 16) == 0xC);
      printf("    status 0xA000 = 0x%016lx (P: hdr %lu data %lu)\n",
             (unsigned long)st0, (unsigned long)(fld(0) >> 10 & 0x3F),
             (unsigned long)(fld(0) & 0x3FF));
      ok &= st_ok;
      {
        bool a = xfer(true, 0x1D0000000ULL, 0x1000, 4096, 0, why);
        printf("    C2H 4 KB: %s %s\n", a ? "ok" : "FAIL", why.c_str());
        bool b = xfer(false, 0x1D0001000ULL + 1, 0x1001, 3000, 0, why);
        printf("    H2C 3000 B: %s %s\n", b ? "ok" : "FAIL", why.c_str());
        bool c = xfer(true, 0x1D0002000ULL + 6, 0x1006, 777, 0, why);
        printf("    C2H 777 B: %s %s\n", c ? "ok" : "FAIL", why.c_str());
        ok &= a && b && c;
      }
      ok &= check_tlps("finite credits");
      uint64_t early = bar_read(0xA008) & 0xFFFF;
      ok &= reinit(inf, inf, inf, 0);
      uint64_t st1 = bar_read(0xA000);
      ok &= ((st1 >> 16) & 0xF) == 0xF; // P: done_h, done_d, inf_h, inf_d
      ok &= xfer(true, 0x1D0000000ULL, 0x1000, 4096, 0, why);
      ok &= check_tlps("infinite again");
      printf("    TLPs sent before credit init: %lu\n", (unsigned long)early);
      if (ok) {
        printf("  [OK] PASS (no TLP without credits)\n");
        pass++;
      } else {
        printf("  [X] FAIL (%s)\n", why.c_str());
        fail++;
      }
    }
    // Test 31: host and local in different lanes of a wide AXI beat (the
    // DMA datapath width DMA_DATA_W: with 512 bits a beat is 8 QWs), and a
    // write-back record in every lane
    mark_test(31);
    printf("Test 31: host / local lane combinations, write-back lanes\n");
    {
      bool ok = true;
      int runs = 0;
      std::string why;
      const uint32_t lens[] = {1, 9, 64, 200, 513, 1000};
      for (int hq = 0; hq < 8 && ok; hq++)
        for (int lq = 0; lq < 8 && ok; lq++) {
          uint32_t b = ((hq + lq) & 1) ? 3 : 0; // same byte offset both sides
          uint32_t len = lens[(hq * 8 + lq) % 6];
          bool c2h = ((hq * 8 + lq) / 6) & 1;
          uint64_t h = 0x1E0000000ULL + 0x100 + 8 * hq + b;
          uint32_t l = 0x1200 + 8 * lq + b;
          bool r = xfer(c2h, h, l, len, 0, why);
          r &= check_tlps("lanes");
          runs++;
          if (!r)
            printf("    host lane %d local lane %d +%u, %u B %s: %s\n", hq, lq,
                   b, len, c2h ? "C2H" : "H2C", why.c_str());
          ok &= r;
        }
      // Write-back record at QW lane 0..7 of a 64 B block
      for (int q = 0; q < 8 && ok; q++) {
        const uint64_t WB = 0x1E0004000ULL + 8 * q;
        send_mwr(0x0030, WB);
        for (int i = 0; i < 5; i++)
          tick();
        for (int k = 0; k < 8; k++)
          host_mem[0x1E0004000ULL + 8 * k] = 0x5A5A5A5A5A5A5A5AULL;
        bool r = xfer(true, 0x1E0000000ULL, 0x1000, 64, 0x8, why); // wb_en
        for (int k = 0; k < 8; k++) {
          uint64_t v = host_mem[0x1E0004000ULL + 8 * k];
          if (k == q)
            r &= (v & 0x7) == 0x3 && (v >> 32) != 0; // C2H, done, seq
          else
            r &= v == 0x5A5A5A5A5A5A5A5AULL; // neighbours untouched
        }
        if (!r)
          printf("    record lane %d: %s\n", q, why.c_str());
        ok &= r && check_tlps("wb lanes");
      }
      send_mwr(0x0030, 0);
      for (int i = 0; i < 5; i++)
        tick();
      if (ok) {
        printf("  [OK] PASS (%d transfers, records in all 8 lanes)\n", runs);
        pass++;
      } else {
        printf("  [X] FAIL\n");
        fail++;
      }
    }

    // Test 32: DMA to / from the DDR4 window (local address bit 33,
    // ddr_test DMA port, tb/ddr4_model.h): byte-exact both ways with 16
    // guard bytes, sizes 1 B - 64 KB, host and local lanes differ
    mark_test(32);
    printf("Test 32: DMA to / from DDR4 (local 0x2_0000_0000)\n");
    {
      const uint64_t DDR = 0x200000000ULL;
      struct C {
        uint32_t len;
        uint64_t h, l;
      };
      const C cs[] = {
          {1, 0x1F0000003ULL, 0x3},        {7, 0x1F0001001ULL, 0x1041},
          {64, 0x1F0002000ULL, 0x2000},    {100, 0x1F0003008ULL, 0x3048},
          {511, 0x1F0004005ULL, 0x4FC5},   {4096, 0x1F0010000ULL, 0x10000},
          {5000, 0x1F0020006ULL, 0x2003E}, {20000, 0x1F0030000ULL, 0x31FC0},
          {65536, 0x1F0040000ULL, 0x80000}};
      bool ok = true;
      int runs = 0;
      for (const C &c : cs) {
        for (int dir = 0; dir < 2 && ok; dir++) {
          bool c2h = dir == 1;
          pat_seed++;
          if (!c2h) {
            for (uint64_t a = c.h - 16; a < c.h + c.len + 16; a++)
              host_put(a, (a >= c.h && a < c.h + c.len) ? pat(a) : 0x55);
            for (uint64_t a = c.l - 16; a < c.l + c.len + 16; a++)
              ddr_m.put(a, 0x5A);
          } else {
            for (uint64_t a = c.l; a < c.l + c.len; a++)
              ddr_m.put(a, pat(c.h + (a - c.l)));
            for (uint64_t a = c.h - 16; a < c.h + c.len + 16; a++)
              host_put(a, 0xEE);
          }
          for (int i = 0; i < 20; i++)
            tick();
          dma_start(c.h, DDR + c.l, c.len, c2h ? 0x3 : 0x1);
          uint64_t st = wait_done(400000);
          std::string why;
          if (!(st & 2) || (st & 4))
            why = "not done or error";
          // Posted DDR writes: wait until no more lines land
          for (int quiet = 0, t = 0; !c2h && quiet < 400 && t < 200000; t++) {
            int w = ddr_m.writes;
            tick();
            quiet = (ddr_m.writes == w) ? quiet + 1 : 0;
          }
          if (c2h) {
            for (uint64_t a = c.h - 16; why.empty() && a < c.h + c.len + 16;
                 a++) {
              uint8_t exp = (a >= c.h && a < c.h + c.len) ? pat(a) : 0xEE;
              if (host_get(a) != exp) {
                char m[96];
                snprintf(m, sizeof(m),
                         "host byte 0x%lx = 0x%02x, expected 0x%02x",
                         (unsigned long)a, host_get(a), exp);
                why = m;
              }
            }
          } else {
            for (uint64_t a = c.l - 16; why.empty() && a < c.l + c.len + 16;
                 a++) {
              uint8_t exp =
                  (a >= c.l && a < c.l + c.len) ? pat(c.h + (a - c.l)) : 0x5A;
              if (ddr_m.get(a) != exp) {
                char m[96];
                snprintf(m, sizeof(m),
                         "DDR byte 0x%lx = 0x%02x, expected 0x%02x",
                         (unsigned long)a, ddr_m.get(a), exp);
                why = m;
              }
            }
          }
          runs++;
          bool r = why.empty() && check_tlps("ddr");
          if (!r)
            printf("    %s %u B host 0x%lx DDR 0x%lx: %s\n",
                   c2h ? "C2H" : "H2C", c.len, (unsigned long)c.h,
                   (unsigned long)c.l, why.c_str());
          ok &= r;
        }
      }
      ok &= ddr_m.violations == 0;
      if (ok) {
        printf("  [OK] PASS (%d transfers, %d DDR line writes / %d reads, no "
               "DDR4 timing "
               "violation)\n",
               runs, ddr_m.writes, ddr_m.reads);
        pass++;
      } else {
        printf("  [X] FAIL (DDR4 violations %d)\n", ddr_m.violations);
        fail++;
      }
    }

    // Test 33: host reads in flight. With host latency and reordered
    // completions, an H2C keeps min(MAX_RD, reads of the transfer) reads
    // in flight and still lands byte-exact (CAPS at 0xA010 = MAX_RD)
    mark_test(33);
    printf("Test 33: H2C with reads in flight, reordered completions\n");
    {
      bool ok = true;
      uint64_t caps = bar_read(0xA010);
      int lat0 = cpl_lat, jit0 = cpl_jit, ro0 = cpl_reorder;
      int max0 = max_reads_in_flight;
      uint64_t ooo0 = reads_out_of_order;
      cpl_lat = 400;
      cpl_jit = 200;
      cpl_reorder = 1;
      struct {
        uint64_t h;
        uint32_t l, len;
      } cases[] = {{0x1B0002000ULL, 0x1000, 4096},
                   {0x1B0004005ULL, 0x1005, 3000}};
      for (auto &c : cases) {
        max_reads_in_flight = 0;
        size_t mr0 = mrd_log.size();
        std::string why;
        bool r = xfer(false, c.h, c.l, c.len, 0, why);
        r &= check_tlps("reads in flight");
        int reads = (int)(mrd_log.size() - mr0);
        int exp = reads < (int)caps ? reads : (int)caps;
        r &= max_reads_in_flight == exp;
        printf("    %u B: %d reads, at most %d in flight (exp %d) %s\n", c.len,
               reads, max_reads_in_flight, exp, why.c_str());
        ok &= r;
        if (max_reads_in_flight > max0)
          max0 = max_reads_in_flight;
      }
      // more than one read in flight: the host must have reordered some
      ok &= caps == 1 || reads_out_of_order > ooo0;
      ok &= host_reads.empty();
      // debug counters (0xA028 / 0xA030): every MRd counted, no CplD dropped
      // or without data, no bad status, no RX FIFO overflow
      uint64_t cnt = bar_read(0xA028), d3 = bar_read(0xA030);
      ok &= (d3 >> 32) == (uint64_t)mrd_log.size();
      ok &= (cnt & 0xFFFFFFFFULL) == 0 && (d3 & 0xFFFFFFFFULL) == 0;
      printf("    debug: %lu MRds (tb saw %zu), %lu CplD headers, dropped %lu, "
             "no data %lu, bad status %lu\n",
             (unsigned long)(d3 >> 32), mrd_log.size(),
             (unsigned long)(cnt >> 32), (unsigned long)((cnt >> 16) & 0xFFFF),
             (unsigned long)(cnt & 0xFFFF),
             (unsigned long)((d3 >> 16) & 0xFFFF));
      cpl_lat = lat0;
      cpl_jit = jit0;
      cpl_reorder = ro0;
      max_reads_in_flight = max0;
      if (ok) {
        printf("  [OK] PASS (MAX_RD %lu, %lu CplDs out of request order)\n",
               (unsigned long)caps, (unsigned long)(reads_out_of_order - ooo0));
        pass++;
      } else {
        printf("  [X] FAIL\n");
        fail++;
      }
    }

    // Test 34: streaming rate. 4 KB H2C into the local RAM with immediate
    // host completions, timed in cycles from the start write to the MSI-X
    // message. The RX path takes 32 B per cycle, the local side DW / 8 B:
    // the transfer may take the slower of the two plus a fixed cost. Up to
    // v7 every chunk waited for its R beats, then its W beats, then B
    // (about 26 cycles per 512 B at 512 bits), which this bound rejects.
    // C2H is timed too (printed).
    mark_test(34);
    printf("Test 34: H2C streaming rate (4 KB, local RAM)\n");
    {
      bool ok = true;
      const char *ew = getenv("DMA_W");
      int dw = ew ? atoi(ew) : 512;
      // immediate, in-order completions (the rate, not the host latency)
      int lat0 = cpl_lat, jit0 = cpl_jit, ro0 = cpl_reorder;
      cpl_lat = cpl_jit = cpl_reorder = 0;
      uint64_t caps = bar_read(0xA010);
      const uint64_t H = 0x1D0000000ULL;
      for (int q = 0; q < 512; q++)
        host_mem[H + 8 * q] = 0x3434000000000000ULL | ((uint64_t)q << 8) | q;
      msix_program(0, 0xFEE05000, 0x34, false);
      int cyc[2] = {0, 0};
      for (int dir = 0; dir < 2; dir++) {
        size_t log0 = mwr_log.size();
        dma_start(dir ? H + 0x10000 : H, 0x1000, 4096, dir ? 0x7 : 0x5);
        int c0 = cycle;
        int m = -1;
        for (int i = 0; i < 20000 && m < 0; i++) {
          tick();
          m = find_msi(log0);
        }
        ok &= m >= 0 && mwr_log[m].dw0 == 0x34;
        cyc[dir] = m >= 0 ? mwr_log[m].cycle - c0 : -1;
        for (int i = 0; i < 50; i++)
          tick();
      }
      for (int q = 0; q < 512; q += 37)
        ok &= bar_read(0x1000 + 8 * q) ==
              (0x3434000000000000ULL | ((uint64_t)q << 8) | q);
      for (int q = 0; q < 512; q += 41)
        ok &= host_mem[H + 0x10000 + 8 * q] ==
              (0x3434000000000000ULL | ((uint64_t)q << 8) | q);
      int ideal = std::max(4096 / 32, 4096 / (dw / 8));
      int bound = ideal + ideal / 4 + 40;
      // the bound needs reads in flight; with fewer than 8 the H2C rate is
      // the read round trip (reported only)
      bool rated = caps >= 8;
      ok &= cyc[0] > 0 && (!rated || cyc[0] <= bound);
      cpl_lat = lat0;
      cpl_jit = jit0;
      cpl_reorder = ro0;
      printf("    DMA_W %d, MAX_RD %lu: H2C %d cycles (bound %d%s, RX path "
             "%d), C2H %d cycles\n",
             dw, (unsigned long)caps, cyc[0], bound,
             rated ? "" : " not applied", 4096 / 32, cyc[1]);
      if (ok) {
        printf("  [OK] PASS\n");
        pass++;
      } else {
        printf("  [X] FAIL\n");
        fail++;
      }
    }

    // Test 35: C2H rate from DDR4. 64 KB from the DDR4 window to the host,
    // byte-exact, timed in cycles from the start write to the MSI-X
    // message (printed with the cycles per 512 B chunk). Up to v7 each
    // chunk was read, then written, then its B awaited.
    mark_test(35);
    printf("Test 35: C2H rate from DDR4 (64 KB)\n");
    {
      bool ok = true;
      const uint64_t DDR = 0x200000000ULL;
      const uint64_t H = 0x1E0000000ULL, L = 0x100000;
      const uint32_t len = 65536;
      pat_seed++;
      for (uint64_t a = L; a < L + len; a++)
        ddr_m.put(a, pat(H + (a - L)));
      for (uint64_t a = H - 16; a < H + len + 16; a++)
        host_put(a, 0xEE);
      msix_program(0, 0xFEE05000, 0x35, false);
      size_t log0 = mwr_log.size();
      dma_start(H, DDR + L, len, 0x7);
      int c0 = cycle;
      int m = -1;
      for (int i = 0; i < 400000 && m < 0; i++) {
        tick();
        m = find_msi(log0);
      }
      ok &= m >= 0 && mwr_log[m].dw0 == 0x35;
      int cyc = m >= 0 ? mwr_log[m].cycle - c0 : -1;
      for (int i = 0; i < 50; i++)
        tick();
      for (uint64_t a = H - 16; ok && a < H + len + 16; a++) {
        uint8_t exp = (a >= H && a < H + len) ? pat(a) : 0xEE;
        if (host_get(a) != exp) {
          printf("    host byte 0x%lx = 0x%02x, expected 0x%02x\n",
                 (unsigned long)a, host_get(a), exp);
          ok = false;
        }
      }
      ok &= check_tlps("C2H rate");
      // Perf counters (DMA 0x40-0x70): the transfer's busy cycles, every
      // stall count at most that
      {
        uint64_t pbusy = bar_read(0x40);
        static const char *pn[6] = {"src wait", "src held", "dst W",
                                    "dst AW",   "rd limit", "DDR lines"};
        bool pok = pbusy > 0 && (int)pbusy <= cyc;
        printf("    perf: busy %lu", (unsigned long)pbusy);
        for (int i = 0; i < 6; i++) {
          uint64_t v = bar_read(0x48 + 8 * i);
          pok &= v <= pbusy;
          printf(", %s %.1f %%", pn[i], pbusy ? 100.0 * v / pbusy : 0.0);
        }
        printf("%s\n", pok ? "" : "  [X] perf counters");
        ok &= pok;
      }
      // DDR4: one 64 B line per afi cycle (1.5 core cycles); the DMA side
      // DW / 8 B per cycle plus about 6 cycles per 512 B MWr (the bridge
      // takes the next AW once the previous write is in its buffer). Up to
      // v7 (66.7 cycles per 512 B at 512 bits) and with reads ahead but one
      // pending DDR4 burst (22) this fails.
      const char *ew = getenv("DMA_W");
      int dw = ew ? atoi(ew) : 512;
      int ideal = std::max((int)len / 64 * 3 / 2,
                           (int)len / 512 * (512 / (dw / 8) + 6));
      int bound = ideal + ideal / 4 + 300;
      ok &= cyc > 0 && cyc <= bound;
      printf("    DMA_W %d: C2H 64 KB from DDR4 %d cycles, %.1f per 512 B "
             "(bound %d)\n",
             dw, cyc, cyc / 128.0, bound);
      if (ok) {
        printf("  [OK] PASS\n");
        pass++;
      } else {
        printf("  [X] FAIL\n");
        fail++;
      }
    }

    // Test 36: BAR reads with 10-bit tags, TC and Attr. A root port with
    // 10-Bit Tag Requester enabled (dut19) may send tags 256-1023: T9 in
    // DW0 bit 23, T8 in bit 19. Every CplD must return the full tag and
    // the request's TC (DW0 [22:20]) and Attr (bit 18, [13:12]) (PCIe 6.0
    // 2.2.6.2, 2.2.9). Up to 0x63 these bits were 0 and the host could not
    // match the completion. One 2-DW read and one 128 B read (2 CplDs,
    // split at the RCB).
    mark_test(36);
    printf("Test 36: BAR reads with 10-bit tags, TC and Attr\n");
    {
      bool ok = true;
      for (int q = 0; q < 16; q++)
        send_mwr(0x1600 + 8 * q, 0x3636000000000000ULL | q);
      struct R {
        uint16_t tag;
        uint8_t tc, attr; // attr = {Attr[2], Attr[1:0]}
        uint16_t len_dw;
      };
      const R rs[] = {
          {0x2A5, 3, 0b110, 2}, {0x1FF, 0, 0b001, 32}, {0x300, 7, 0b111, 2}};
      for (const R &r : rs) {
        RxBeat b;
        b.hvalid = b.sop = b.eop = true;
        b.hdr[3] = (0b001u << 29) | (0b00000u << 24) |
                   ((uint32_t)(r.tag >> 9 & 1) << 23) | ((uint32_t)r.tc << 20) |
                   ((uint32_t)(r.tag >> 8 & 1) << 19) |
                   ((uint32_t)(r.attr >> 2 & 1) << 18) |
                   ((uint32_t)(r.attr & 3) << 12) | (r.len_dw & 0x3FF);
        b.hdr[2] = (0x0200u << 16) | ((uint32_t)(r.tag & 0xFF) << 8) | 0xFF;
        b.hdr[0] = 0x1600;
        rx_send(b);
        int got = 0, want = r.len_dw > 16 ? 2 : 1;
        for (int i = 0; i < 200 && got < want; i++) {
          tick();
          if (!(dut->tx_st_hvalid && dut->tx_st_sop))
            continue;
          uint32_t dw0 = dut->tx_st_hdr[3];
          if (((dw0 >> 29) & 7) != 0b010 || ((dw0 >> 24) & 0x1F) != 0b01010)
            continue;
          uint16_t tag =
              (uint16_t)((dw0 >> 23 & 1) << 9 | (dw0 >> 19 & 1) << 8 |
                         ((dut->tx_st_hdr[1] >> 8) & 0xFF));
          uint8_t tc = (dw0 >> 20) & 7;
          uint8_t attr = (uint8_t)((dw0 >> 18 & 1) << 2 | ((dw0 >> 12) & 3));
          bool m = tag == r.tag && tc == r.tc && attr == r.attr;
          if (!m)
            printf("    CplD %d of tag 0x%03x: tag 0x%03x TC %u Attr %u "
                   "(expected TC %u Attr %u)\n",
                   got, r.tag, tag, tc, attr, r.tc, r.attr);
          ok &= m && dut->tx_st_data[0] == (uint32_t)(got * 8) &&
                dut->tx_st_data[1] == 0x36360000u;
          got++;
        }
        ok &= got == want;
      }
      ok &= check_tlps("10-bit tags");
      if (ok) {
        printf("  [OK] PASS\n");
        pass++;
      } else {
        printf("  [X] FAIL\n");
        fail++;
      }
    }

    // Test 37: Byte Count and Lower Address of BAR read CplDs count the
    // enabled bytes only (PCIe 6.0 2.3.1.1, Tables 2-39 / 2-40). Up to
    // 0x63 the bridge reported whole DWs. Per case: Length, First / Last DW
    // BE, address, and per CplD the expected Byte Count and Lower Address.
    mark_test(37);
    printf("Test 37: BAR read Byte Count / Lower Address with byte enables\n");
    {
      bool ok = true;
      struct C {
        uint16_t len_dw;
        uint8_t fbe, lbe;
        uint32_t addr;
        int ncpl;
        uint16_t bc[3];
        uint8_t la[3];
      };
      const C cs[] = {
          {1, 0x6, 0x0, 0x1604, 1, {2}, {0x05}}, // bytes 1-2 of a DW
          {1, 0x0, 0x0, 0x1604, 1, {1}, {0x04}}, // zero-length read
          {1, 0x9, 0x0, 0x1600, 1, {4}, {0x00}}, // 1xx1: whole DW
          {2, 0xC, 0x3, 0x1608, 1, {4}, {0x0A}}, // 2 + 2 bytes
          // 128 B from 0x1620: CplDs of 8 DW (to the RCB), 16 DW (the most
          // the bridge collects), 8 DW
          {32, 0xE, 0x7, 0x1620, 3, {126, 95, 31}, {0x21, 0x40, 0x00}},
      };
      int k = 0;
      for (const C &c : cs) {
        RxBeat b;
        b.hvalid = b.sop = b.eop = true;
        b.hdr[3] = (0b001u << 29) | (0b00000u << 24) | (c.len_dw & 0x3FF);
        b.hdr[2] = (0x0200u << 16) | ((uint32_t)(0x40 + k) << 8) |
                   ((uint32_t)c.lbe << 4) | c.fbe;
        b.hdr[0] = c.addr;
        rx_send(b);
        int got = 0;
        for (int i = 0; i < 300 && got < c.ncpl; i++) {
          tick();
          if (!(dut->tx_st_hvalid && dut->tx_st_sop))
            continue;
          uint32_t dw0 = dut->tx_st_hdr[3];
          if (((dw0 >> 29) & 7) != 0b010 || ((dw0 >> 24) & 0x1F) != 0b01010)
            continue;
          uint16_t bc = dut->tx_st_hdr[2] & 0xFFF;
          uint8_t la = dut->tx_st_hdr[1] & 0x7F;
          bool m = bc == c.bc[got] && la == c.la[got];
          if (!m)
            printf("    case %d CplD %d: Byte Count %u Lower Address 0x%02x "
                   "(expected %u, 0x%02x)\n",
                   k, got, bc, la, c.bc[got], c.la[got]);
          ok &= m;
          got++;
        }
        ok &= got == c.ncpl;
        k++;
      }
      ok &= check_tlps("byte enables");
      if (ok) {
        printf("  [OK] PASS\n");
        pass++;
      } else {
        printf("  [X] FAIL\n");
        fail++;
      }
    }
  }

done:
  if (cpl_lat || cpl_jit || cpl_reorder)
    printf(
        "\nHost reads: at most %d in flight, %lu CplDs out of request order, "
        "%zu still open\n",
        max_reads_in_flight, (unsigned long)reads_out_of_order,
        host_reads.size());
  printf("\n=== Results: %d passed, %d failed ===\n", pass, fail);

  if (trace) {
    trace->close();
    delete trace;
  }
  delete dut;
  return fail > 0 ? 1 : 0;
}
