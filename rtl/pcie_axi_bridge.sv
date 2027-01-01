//-----------------------------------------------------------------------------
// pcie_axi_bridge.sv - Bidirectional PCIe to AXI Bridge
//
// Handles both directions:
//   1. PCIe -> AXI Slave: Host BAR access to FPGA registers/memory
//   2. AXI Master -> PCIe: FPGA-initiated access to host memory
//
// Features:
//   - TX arbitration between BAR completions, host MRd, host MWr, MSI-X
//   - Credit management via rtile_crdt
//   - CplD routing back to AXI master initiator
//   - Variable-length TLPs up to 512 B (docs/2-pcie-bridge/tlp-rules.md):
//       RX: one 256-bit segment beat per cycle; a TLP longer than one
//           segment arrives as a header beat (hvalid, sop) followed by
//           data-only beats up to eop
//       TX: one 1024-bit beat per handshake (four segments); a TLP of up to
//           512 B is 1..4 beats: the first with hvalid/sop and the header,
//           all with dvalid, the last with eop. tx_rl_adapter only starts a
//           TLP on the link once all its beats are buffered.
//       host MWr: DW-exact length and First/Last DW BE from the AXI write
//           strobes; host MRd up to 64 beats; 3DW header below 4 GB
//       BAR read completions split at the 64 B Read Completion Boundary
//   - TX credits (UG-20316 4.3.1.2): a TLP source is only chosen when
//       rtile_crdt has a header credit and enough data credits of its type
//
// The AXI master port can be used by any module needing host memory access
// (DMA engines, scatter-gather controllers, etc.)
//-----------------------------------------------------------------------------
module pcie_axi_bridge
  import rtile_pkg::*;
#(
    parameter int AXI_ADDR_W = 32,
    parameter int AXI_DATA_W = 64,  // BAR (slave) port
    parameter int M_DATA_W   = 64,  // host (master) port: 64..1024
    parameter int MAX_RD     = 1    // host reads in flight (tags): 1..64, power of 2
) (
    input logic clk,
    input logic rst_n,

    //=========================================================================
    // PCIe R-Tile Interface (directly connects to R-Tile IP)
    //=========================================================================
    input  logic [127:0] rx_st_hdr,
    input  logic [255:0] rx_st_data,
    input  logic         rx_st_sop,
    input  logic         rx_st_eop,
    input  logic         rx_st_hvalid,
    input  logic         rx_st_dvalid,
    input  logic [  2:0] rx_st_bar,
    input  logic         rx_st_req,     // beat is a header other than CplD
    output logic         rx_st_ready,

    output logic [ 127:0] tx_st_hdr,
    output logic [1023:0] tx_st_data,
    output logic          tx_st_sop,
    output logic          tx_st_eop,
    output logic          tx_st_hvalid,
    output logic          tx_st_dvalid,
    input  logic          tx_st_ready,

    // Credits (directly connects to R-Tile IP)
    output logic [ 2:0] rx_hcrdt_init,
    input  logic [ 2:0] rx_hcrdt_init_ack,
    output logic [ 2:0] rx_hcrdt_update,
    output logic [ 5:0] rx_hcrdt_update_cnt,
    output logic [ 2:0] rx_dcrdt_init,
    input  logic [ 2:0] rx_dcrdt_init_ack,
    output logic [ 2:0] rx_dcrdt_update,
    output logic [11:0] rx_dcrdt_update_cnt,
    input  logic [ 2:0] tx_hcrdt_init,
    output logic [ 2:0] tx_hcrdt_init_ack,
    input  logic [ 2:0] tx_hcrdt_update,
    input  logic [ 5:0] tx_hcrdt_update_cnt,
    input  logic [ 2:0] tx_dcrdt_init,
    output logic [ 2:0] tx_dcrdt_init_ack,
    input  logic [ 2:0] tx_dcrdt_update,
    input  logic [11:0] tx_dcrdt_update_cnt,

    input logic       link_up,
    input logic [5:0] ltssm_state,

    //=========================================================================
    // AXI Slave Interface - BAR access (host reads/writes FPGA)
    // Connect to: register files, SRAM, FIFOs, etc.
    //=========================================================================
    output logic [  AXI_ADDR_W-1:0] s_axi_awaddr,
    output logic                    s_axi_awvalid,
    input  logic                    s_axi_awready,
    output logic [  AXI_DATA_W-1:0] s_axi_wdata,
    output logic [AXI_DATA_W/8-1:0] s_axi_wstrb,
    output logic                    s_axi_wvalid,
    input  logic                    s_axi_wready,
    input  logic [             1:0] s_axi_bresp,
    input  logic                    s_axi_bvalid,
    output logic                    s_axi_bready,
    output logic [  AXI_ADDR_W-1:0] s_axi_araddr,
    output logic                    s_axi_arvalid,
    input  logic                    s_axi_arready,
    input  logic [  AXI_DATA_W-1:0] s_axi_rdata,
    input  logic [             1:0] s_axi_rresp,
    input  logic                    s_axi_rvalid,
    output logic                    s_axi_rready,

    //=========================================================================
    // AXI Master Interface - Host memory access (FPGA reads/writes host)
    // Connect to: DMA engines, scatter-gather controllers, etc.
    // Bursts of up to 64 beats (512 B, one TLP), 8-byte beats, INCR, aligned
    // to 8 bytes; write strobes select the bytes (contiguous per burst).
    //=========================================================================
    input  logic [          63:0] m_axi_awaddr,
    input  logic [           7:0] m_axi_awlen,    // Burst length - 1 (beats)
    input  logic [           6:0] m_axi_awuser,   // QWs written (1..64)
    input  logic [           2:0] m_axi_awsize,   // Beat size (ignored, uses 8 bytes)
    input  logic [           1:0] m_axi_awburst,  // Burst type (ignored)
    input  logic                  m_axi_awvalid,
    output logic                  m_axi_awready,
    input  logic [  M_DATA_W-1:0] m_axi_wdata,
    input  logic [M_DATA_W/8-1:0] m_axi_wstrb,
    input  logic                  m_axi_wlast,    // Last write beat (ignored)
    input  logic                  m_axi_wvalid,
    output logic                  m_axi_wready,
    output logic [           1:0] m_axi_bresp,
    output logic                  m_axi_bvalid,
    input  logic                  m_axi_bready,
    input  logic [          63:0] m_axi_araddr,
    input  logic [           7:0] m_axi_arlen,    // Burst length - 1 (beats)
    input  logic [           6:0] m_axi_aruser,   // QWs read (1..64)
    input  logic [           2:0] m_axi_arsize,   // Beat size (ignored, uses 8 bytes)
    input  logic [           1:0] m_axi_arburst,  // Burst type (ignored)
    input  logic                  m_axi_arvalid,
    output logic                  m_axi_arready,
    output logic [  M_DATA_W-1:0] m_axi_rdata,
    output logic                  m_axi_rlast,    // Last read beat
    output logic [           1:0] m_axi_rresp,
    output logic                  m_axi_rvalid,
    input  logic                  m_axi_rready,

    //=========================================================================
    // MSI-X Interface (directly connects to interrupt controller)
    //=========================================================================
    input  logic        msix_valid,
    output logic        msix_ready,
    input  logic [63:0] msix_addr,
    input  logic [31:0] msix_data,

    // TX credit status for the debug registers (rtile_crdt tx_status)
    output logic [127:0] tx_crdt_status,
    // Host read path state and counters for the debug registers
    // (pcie_status 0x018-0x030, docs/2-pcie-bridge/spec.md 2.1.7)
    output logic [255:0] rd_dbg
);

  localparam int MAXB = 64;  // max QWs (8 B) per host TLP = 512 B
  // Host port beats: MQ QWs; a burst starts at its address, lane j of beat k
  // holds request QW k*MQ + j - off (off = address QW mod MQ). The exact QW
  // count comes on *user (docs/3-dma-engine/mas.md 3.2.6).
  localparam int MQ = M_DATA_W / 64;
  localparam int MLQ = $clog2(MQ);
  initial begin
    if (M_DATA_W < 64 || M_DATA_W > 1024 || (M_DATA_W & (M_DATA_W - 1)) != 0)
      $error("pcie_axi_bridge: M_DATA_W must be 64..1024");
  end

  //=========================================================================
  // Credit Manager
  //=========================================================================
  logic [2:0] tx_h_ok, tx_d_inf;
  logic [2:0][15:0] tx_d_avail;
  logic tx_use;
  logic [1:0] tx_use_type;
  logic [5:0] tx_use_d;

  rtile_crdt u_crdt (
      .clk,
      .rst_n,
      .rx_hcrdt_init,
      .rx_hcrdt_init_ack,
      .rx_hcrdt_update,
      .rx_hcrdt_update_cnt,
      .rx_dcrdt_init,
      .rx_dcrdt_init_ack,
      .rx_dcrdt_update,
      .rx_dcrdt_update_cnt,
      .tx_hcrdt_init,
      .tx_hcrdt_init_ack,
      .tx_hcrdt_update,
      .tx_hcrdt_update_cnt,
      .tx_dcrdt_init,
      .tx_dcrdt_init_ack,
      .tx_dcrdt_update,
      .tx_dcrdt_update_cnt,
      .tx_h_ok,
      .tx_d_inf,
      .tx_d_avail,
      .tx_use,
      .tx_use_type,
      .tx_use_d,
      .tx_status(tx_crdt_status),
      .init_done()
  );

  //=========================================================================
  // RX: Decode incoming TLPs
  //=========================================================================
  wire  [ 2:0] rx_fmt = hdr_fmt(rx_st_hdr);
  wire  [ 4:0] rx_type = hdr_type(rx_st_hdr);
  wire  [ 9:0] rx_len = hdr_len(rx_st_hdr);
  wire  [15:0] rx_rid = hdr_rid(rx_st_hdr);
  wire  [ 3:0] rx_fbe = hdr_fbe(rx_st_hdr);
  wire  [ 3:0] rx_lbe = hdr_lbe(rx_st_hdr);
  wire  [63:0] rx_addr = is_4dw(rx_fmt) ? hdr_addr64(rx_st_hdr) : {32'b0, hdr_addr32(rx_st_hdr)};

  wire         rx_is_mrd = rx_st_hvalid && rx_st_sop && (rx_type == 5'b00000) && !has_data(rx_fmt);
  wire         rx_is_mwr = rx_st_hvalid && rx_st_sop && (rx_type == 5'b00000) && has_data(rx_fmt);
  wire         rx_is_cpld = rx_st_hvalid && rx_st_sop && (rx_type == 5'b01010) && has_data(rx_fmt);

  wire  [ 7:0] cpl_rx_tag = rx_st_hdr[47:40];
  wire  [ 7:0] wstrb_from_be = {rx_lbe, rx_fbe};
  // 1-DW request to the upper DW of a 64-bit word (offset +4)
  wire         rx_dw1_hi = (rx_len == 10'd1) && rx_addr[2];

  //=========================================================================
  // Completer ID Auto-Capture
  // Capture our BDF from the first incoming TLP after link_up.
  // Host's Requester ID tells us our bus number (we're bus = host_bus + 1).
  //=========================================================================
  logic [15:0] completer_id;
  logic        completer_id_valid;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      completer_id <= 16'h0000;
      completer_id_valid <= 0;
    end else if (!link_up) begin
      // Reset on link down so we re-capture after re-enumeration
      completer_id_valid <= 0;
    end else if (!completer_id_valid && rx_st_hvalid && rx_st_sop) begin
      // First TLP after link_up - capture our BDF
      // Host's bus is rx_rid[15:8], we're typically on the next bus
      // Device and function are 0 for single-function endpoint
      completer_id <= {rx_rid[15:8] + 8'd1, 8'h00};
      completer_id_valid <= 1;
    end
  end

  //=========================================================================
  // Host Memory Read: up to MAX_RD reads in flight
  // (AXI AR -> PCIe MRd -> CplD(s) -> AXI R, docs/2-pcie-bridge/mas.md 2.2.4)
  //
  // Slots 0..MAX_RD-1 form a ring: an AR takes slot alloc_ptr (its MRd tag
  // is the slot number), the MRd of slot send_ptr is sent next, and R beats
  // leave from slot ret_ptr, so read data returns in request order. CplDs
  // of different tags may interleave and arrive in any order (PCIe 6.0
  // 2.3.1.1; one tag's CplDs stay in address order). Each CplD beat is
  // written into its tag's part of the read buffer; a slot is free again
  // once its last R beat has been read from the buffer.
  //
  // Read buffer: NB banks of 64-bit QWs (block RAM), bank depth MAX_RD x
  // NRS rows. Entry q of a slot (= request QW + start lane off) is bank
  // q mod NB, row q / NB. NB >= 4, so the up to 4 QWs of a CplD beat hit
  // different banks; NB >= MQ, so the MQ QWs of an R beat do too.
  //=========================================================================
  localparam int LMR = (MAX_RD > 1) ? $clog2(MAX_RD) : 1;  // slot index bits
  localparam logic [LMR-1:0] SMASK = LMR'(MAX_RD - 1);
  localparam int NB = (MQ > 4) ? MQ : 4;  // banks
  localparam int LNB = $clog2(NB);
  localparam int NRS = (MAXB + MQ + NB - 1) / NB;  // rows per slot
  localparam int LNRS = (NRS > 1) ? $clog2(NRS) : 1;
  localparam int BD = 1 << (LMR + LNRS);  // bank depth
  initial begin
    if (MAX_RD < 1 || MAX_RD > 64 || (MAX_RD & (MAX_RD - 1)) != 0)
      $error("pcie_axi_bridge: MAX_RD must be a power of 2, 1..64");
  end

  // Registered AR handshake (timing, as before)
  logic        ar_handshake_r;
  logic [63:0] ar_addr_r;
  logic [ 7:0] ar_len_r;
  logic [ 6:0] ar_user_r;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ar_handshake_r <= 0;
      ar_addr_r <= 0;
      ar_len_r <= 0;
      ar_user_r <= 0;
    end else begin
      ar_handshake_r <= m_axi_arvalid && m_axi_arready;
      if (m_axi_arvalid && m_axi_arready) begin
        ar_addr_r <= m_axi_araddr;
        ar_len_r  <= m_axi_arlen;
        ar_user_r <= m_axi_aruser;
      end
    end
  end

  // QWs of an incoming read: aruser, or full beats when aruser is 0 (a master
  // that does not drive it), at most 64 (512 B)
  wire [8:0] mrd_full_qws = 9'((10'(ar_len_r) + 10'd1) << MLQ);
  wire [6:0] mrd_qws_in = (ar_user_r != 7'd0) ? ((ar_user_r > 7'(MAXB)) ? 7'(MAXB) : ar_user_r) :
                          ((mrd_full_qws > 9'(MAXB)) ? 7'(MAXB) : 7'(mrd_full_qws));

  // Slot state (registers, not RAM: without a reset, 0x48 put s_addr in a
  // RAM whose output into the MRd header failed by 0.049 ns)
  (* ramstyle = "logic" *) logic [63:0] s_addr[MAX_RD];
  (* ramstyle = "logic" *) logic [6:0] s_qws[MAX_RD];  // QWs requested
  (* ramstyle = "logic" *) logic [5:0] s_off[MAX_RD];  // lane of the first QW on the host port
  (* ramstyle = "logic" *) logic [7:0] s_beats[MAX_RD];  // R beats (arlen + 1)
  // entry of the next CplD's first QW (lane + QWs received)
  (* ramstyle = "logic" *) logic [6:0] s_next[MAX_RD];
  (* ramstyle = "logic" *) logic [6:0] s_done[MAX_RD];  // QWs written to the buffer
  logic [MAX_RD-1:0] s_sent;  // MRd sent, CplDs expected
  logic [LMR:0] alloc_ptr, send_ptr, ret_ptr;
  wire [LMR-1:0] a_slot = alloc_ptr[LMR-1:0] & SMASK;
  wire [LMR-1:0] t_slot = send_ptr[LMR-1:0] & SMASK;  // next MRd to send
  wire [LMR-1:0] h_slot = ret_ptr[LMR-1:0] & SMASK;  // R beats from here
  wire [LMR:0] occ = alloc_ptr - ret_ptr;
  // MRd to send, and its header fields, in registers (timing: on 0x44
  // send_ptr -> compare / 32-way mux -> TX_IDLE decision failed by 0.219
  // ns). host_mrd_pending is the exact next state; the fields are copied
  // every cycle and are current again 2 cycles after send_ptr moved or an
  // AR wrote the slot, before TX_HOST_MRD can use them (TX_IDLE needs
  // crd_settle after a send, and a new slot needs pending first).
  logic host_mrd_pending;
  logic host_mrd_ready_pulse;  // TX handed the MRd of slot t_slot over
  logic [63:0] host_mrd_addr;
  logic [6:0] host_mrd_qws;
  wire [7:0] host_mrd_tag = 8'(t_slot);
  wire mrd_sent = host_mrd_pending && host_mrd_ready_pulse;
  wire [LMR:0] alloc_ptr_n = alloc_ptr + (LMR + 1)'(ar_handshake_r);
  wire [LMR:0] send_ptr_n = send_ptr + (LMR + 1)'(mrd_sent);
  always_ff @(posedge clk) begin
    host_mrd_addr <= s_addr[t_slot];
    host_mrd_qws  <= s_qws[t_slot];
  end

  // Completion(s): the first beat carries the header and up to 8 DW,
  // data-only beats continue up to EOP; each beat carries up to 4 QWs.
  // Stage R registers every taken RX beat that may belong to a CplD (tag,
  // QW counts from Length, EOP, data) before the slot lookup (timing: on
  // 0x43, 32 slots, rx_seg_fifo output -> tag -> s_recv mux -> add ->
  // s_recv failed by 0.433 ns). A beat counts only when taken
  // (rx_st_ready). Since v8 CplD and data beats are taken in every TX
  // state; a request beat waits in the RX FIFO while TX sends.
  logic cr_hdr;  // CplD header beat
  logic cr_dat;  // data-only beat (a continuation if a CplD is active)
  logic cr_eop;
  logic [LMR-1:0] cr_tag;  // slot bits of the tag (cr_oh checks the range)
  logic [2:0] cr_fbeat;  // QWs on the header beat: min(Length / 2, 4)
  logic [6:0] cr_fleft;  // QWs after the header beat
  logic [2:0] cr_fnbeat;  // QWs on the beat after that
  logic [6:0] cr_fleft2;  // QWs left after that beat
  logic [6:0] cr_avail;  // QWs of the CplD
  logic [MAX_RD-1:0] cr_oh;  // tag one-hot (0 for a tag >= MAX_RD)
  logic [255:0] cr_data;
  // QWs a CplD carries: Length/2 on the header beat (DMA reads are
  // QW-aligned, so completions are whole QWs; at most 64 QW here)
  wire [6:0] cplf_avail = rx_len[7:1];
  wire [2:0] cplf_beat = (cplf_avail > 7'd4) ? 3'd4 : cplf_avail[2:0];
  wire [6:0] cplf_left = cplf_avail - 7'(cplf_beat);
  wire [2:0] cplf_nbeat = (cplf_left > 7'd4) ? 3'd4 : cplf_left[2:0];
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      cr_hdr <= 1'b0;
      cr_dat <= 1'b0;
    end else begin
      cr_hdr <= rx_is_cpld && rx_st_ready;
      cr_dat <= rx_st_dvalid && !rx_st_hvalid && rx_st_ready;
    end
  end
  always_ff @(posedge clk) begin
    cr_eop    <= rx_st_eop;
    cr_tag    <= cpl_rx_tag[LMR-1:0];
    cr_fbeat  <= cplf_beat;
    cr_fleft  <= cplf_left;
    cr_fnbeat <= cplf_nbeat;
    cr_fleft2 <= cplf_left - 7'(cplf_nbeat);
    cr_avail  <= cplf_avail;
    for (int i = 0; i < MAX_RD; i++) cr_oh[i] <= cpl_rx_tag == 8'(i);
    cr_data <= rx_st_data;
  end

  // Stage A: the tag selects the slot (one-hot: AND-OR mux, no decode on
  // the s_next write)
  wire [LMR-1:0] rt_slot = cr_tag & SMASK;
  wire rx_tag_ok = |(cr_oh & s_sent);
  logic [6:0] rt_next;  // s_next of the tag's slot
  always_comb begin
    rt_next = '0;
    for (int i = 0; i < MAX_RD; i++) rt_next |= cr_oh[i] ? s_next[i] : 7'd0;
  end
  logic cpl_active;  // a CplD is in progress (its continuation beats follow)
  logic [LMR-1:0] cpl_slot;  // its slot
  // entry of its next QW: last beat's entry + its QWs, added on use
  // (timing: 0x52 failed by 0.028 ns on s_next -> rt_next mux -> add)
  logic [6:0] cpl_qb;
  logic [2:0] cpl_qn;
  wire [6:0] cpl_q = cpl_qb + 7'(cpl_qn);
  // For the next continuation beat (registers, timing): QWs it carries
  // (min(left, 4)) and QWs left after it
  logic [2:0] cpl_cbeat;
  logic [6:0] cpl_cleft;
  wire rx_cpl_first = cr_hdr && rx_tag_ok;
  wire rx_cpl_cont = cpl_active && cr_dat;
  wire [2:0] cplc_nbeat = (cpl_cleft > 7'd4) ? 3'd4 : cpl_cleft[2:0];
  wire [2:0] cpl_qw_beat = rx_cpl_first ? cr_fbeat : cpl_cbeat;
  wire [LMR-1:0] cpl_beat_slot = rx_cpl_first ? rt_slot : cpl_slot;
  wire [6:0] cpl_beat_q = rx_cpl_first ? rt_next : cpl_q;

  // CplD write pipeline (timing): A = beat, slot and entry registered;
  // B = per-bank lane, row and enable; C = RAM write, s_done updated
  logic cpla_valid;
  logic [LMR-1:0] cpla_slot;
  logic [6:0] cpla_q;
  logic [2:0] cpla_n;
  logic [255:0] cpla_data;
  logic cplw_valid;
  logic [LMR-1:0] cplw_slot;
  logic [MAX_RD-1:0] cplw_oh;  // cplw_slot one-hot (s_done update)
  logic [2:0] cplw_n;
  logic [255:0] cplw_data;
  logic [1:0] cplw_bsel[NB];  // CplD lane for bank b
  logic [LNRS-1:0] cplw_brow[NB];  // row in the slot
  logic [NB-1:0] cplw_bv;

  // R side: beat rk of the head slot is read from the buffer once all its
  // QWs are written; a 2-entry queue holds the beats for AXI R.
  // The head slot's state is copied into registers every cycle and the QWs
  // beat rk needs are registered (timing: 0x40 failed by 0.342 ns on the
  // slot mux + compare from ret_ptr to ret_ptr / rk). The copies are used
  // from the second cycle after the head moved (h_fresh); s_done only grows
  // while a slot is the head, so a copy one cycle old is conservative.
  logic [7:0] rk;  // beat of the head slot to fetch next
  logic h_sent;
  logic [6:0] h_done, h_qws;
  logic [5:0] h_off;
  logic [7:0] h_lastb;  // last beat (arlen)
  logic [1:0] h_fresh;  // 2'b11: copies and r_need_r belong to this head
  logic [6:0] r_need_r;  // QWs written that beat rk needs
  function automatic logic [6:0] beat_need(input logic [7:0] k, input logic [5:0] off,
                                           input logic [6:0] qws);
    logic signed [9:0] e;
    e = 10'((11'(k) + 11'd1) << MLQ) - 10'(off);
    return (e > 10'(qws)) ? qws : 7'(e);
  endfunction
  logic [1:0] rq_cnt;  // beats in the R queue (0..3)
  logic r_fetch_d;  // a beat was fetched last cycle (data arrives now)
  // Room in the 3-entry R queue for the beat fetched now, from registers
  // only: the entries plus the beat arriving (r_fetch_d), without this
  // cycle's pop. One beat per cycle still leaves (1 queued + 1 arriving <
  // 3). Up to v7 the queue had 2 entries without the pop counted and beats
  // left every other cycle (16 GB/s at 512 bits); 0x52-0x5D counted the pop
  // (2 entries), which put the DMA engine's rready on the fetch: 0x5E
  // failed by 0.012 ns from r_out_v to ret_ptr.
  wire r_pop = m_axi_rvalid && m_axi_rready;
  wire r_fetch = h_fresh[1] && h_sent && (h_done >= r_need_r) &&
                 ({1'b0, rq_cnt} + {2'b0, r_fetch_d} < 3'd3);
  wire r_last = rk == h_lastb;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      m_axi_arready <= 1;
      alloc_ptr <= '0;
      send_ptr <= '0;
      ret_ptr <= '0;
      s_sent <= '0;
      host_mrd_pending <= 1'b0;
      cpl_active <= 0;
      cpl_slot <= '0;
      cpl_qb <= '0;
      cpl_qn <= '0;
      cpl_cbeat <= 0;
      cpl_cleft <= 0;
      cpla_valid <= 0;
      cplw_valid <= 0;
      rk <= '0;
      r_fetch_d <= 0;
      h_sent <= 0;
      h_done <= '0;
      h_qws <= '0;
      h_off <= '0;
      h_lastb <= '0;
      h_fresh <= '0;
      r_need_r <= '0;
    end else begin
      // AR: room for the handshake of this cycle and the one being
      // registered (conservative; retires only add room)
      m_axi_arready <= (occ + (LMR + 1)'(ar_handshake_r) +
                        (LMR + 1)'(m_axi_arvalid && m_axi_arready)) < (LMR + 1)'(MAX_RD);
      if (ar_handshake_r) alloc_ptr <= alloc_ptr + 1'b1;
      host_mrd_pending <= alloc_ptr_n != send_ptr_n;

      // TX sent the MRd of slot t_slot
      if (mrd_sent) begin
        s_sent[t_slot] <= 1'b1;
        send_ptr <= send_ptr + 1'b1;
      end

      // CplD beat -> stage A; the slot's write position advances now, so
      // a following CplD of the same tag starts after this one
      cpla_valid <= 1'b0;
      if (rx_cpl_first || rx_cpl_cont) begin
        cpla_valid <= 1'b1;
        cpla_slot <= cpl_beat_slot;
        cpla_q <= cpl_beat_q;
        cpla_n <= cpl_qw_beat;
        cpl_slot <= cpl_beat_slot;
        cpl_qb <= cpl_beat_q;
        cpl_qn <= cpl_qw_beat;
        if (rx_cpl_first) begin
          cpl_cbeat  <= cr_fnbeat;
          cpl_cleft  <= cr_fleft2;
          cpl_active <= !cr_eop && (cr_fleft != 7'd0);
        end else begin
          cpl_cbeat  <= cplc_nbeat;
          cpl_cleft  <= cpl_cleft - 7'(cplc_nbeat);
          cpl_active <= !cr_eop && (cpl_cleft != 7'd0);
        end
      end

      // Stage B -> C bookkeeping (s_done: slot block below)
      cplw_valid <= cpla_valid;

      // R side
      r_fetch_d <= r_fetch;
      h_sent <= s_sent[h_slot];
      h_done <= s_done[h_slot];
      h_qws <= s_qws[h_slot];
      h_off <= s_off[h_slot];
      h_lastb <= s_beats[h_slot] - 8'd1;
      r_need_r <= beat_need(r_fetch ? rk + 8'd1 : rk, h_off, h_qws);
      h_fresh <= (r_fetch && r_last) ? 2'b00 : {h_fresh[0], 1'b1};
      if (r_fetch) begin
        if (r_last) begin
          rk <= '0;
          s_sent[h_slot] <= 1'b0;
          ret_ptr <= ret_ptr + 1'b1;
        end else rk <= rk + 8'd1;
      end
    end
  end

  // Slot state without reset (timing: 0x46 with 32 slots failed recovery
  // by 0.108 ns, the core reset reaching ~2000 slot registers). Every field
  // is set when the slot is allocated; nothing reads a slot before s_sent
  // (reset) marks it.
  always_ff @(posedge clk) begin
    if (ar_handshake_r) begin
      s_addr[a_slot]  <= ar_addr_r;
      s_qws[a_slot]   <= mrd_qws_in;
      s_off[a_slot]   <= 6'((ar_addr_r >> 3) & (64'(MQ) - 64'd1));
      s_beats[a_slot] <= ar_len_r + 8'd1;
      s_next[a_slot]  <= 7'((ar_addr_r >> 3) & (64'(MQ) - 64'd1));
      s_done[a_slot]  <= '0;
    end
    // header beat: the next CplD of this tag starts after this whole one
    // (each slot adds to its own s_next and checks its own s_sent: no slot
    // mux or 64-wide OR in the write path, timing 0x52 with 64 slots)
    for (int i = 0; i < MAX_RD; i++)
    if (cr_hdr && cr_oh[i] && s_sent[i]) s_next[i] <= s_next[i] + cr_avail;
    // stage C: QWs written, each slot adds to its own s_done (one-hot
    // cplw_oh: 0x52 failed by 0.081 ns on the read-add-write through a
    // 64-way mux)
    if (cplw_valid)
      for (int i = 0; i < MAX_RD; i++) if (cplw_oh[i]) s_done[i] <= s_done[i] + 7'(cplw_n);
  end

  // Data-only registers without reset (timing: wide; the valid flags are
  // reset)
  always_ff @(posedge clk) begin
    cpla_data <= cr_data;
    cplw_slot <= cpla_slot;
    for (int i = 0; i < MAX_RD; i++) cplw_oh[i] <= cpla_slot == LMR'(i);
    cplw_n    <= cpla_n;
    cplw_data <= cpla_data;
    for (int b = 0; b < NB; b++) begin
      int sel;
      sel = (b - int'(cpla_q)) & (NB - 1);  // CplD lane for bank b
      cplw_bsel[b] <= 2'(sel);
      cplw_brow[b] <= LNRS'((int'(cpla_q) + sel) >> LNB);
      cplw_bv[b]   <= cpla_valid && (sel < int'(cpla_n));
    end
  end

  // Read buffer banks (block RAM): write from stage C, read for the R side
  logic [63:0] rbuf[NB][BD];
  logic [LMR+LNRS-1:0] r_addr[NB];
  logic [63:0] r_q[NB];
  logic [LNB-1:0] r_lbank[MQ];  // bank of each R lane (for the fetched beat)
  always_comb begin
    for (int b = 0; b < NB; b++) r_addr[b] = '0;
    for (int j = 0; j < MQ; j++) begin
      int e;
      e = int'(rk) * MQ + j;  // entry of lane j of beat rk
      r_addr[e%NB] = {h_slot, LNRS'(e / NB)};
    end
  end
  always_ff @(posedge clk) begin
    for (int b = 0; b < NB; b++) begin
      if (cplw_bv[b]) rbuf[b][{cplw_slot, cplw_brow[b]}] <= cplw_data[cplw_bsel[b]*64+:64];
      r_q[b] <= rbuf[b][r_addr[b]];
    end
    for (int j = 0; j < MQ; j++) r_lbank[j] <= LNB'((int'(rk) * MQ + j) % NB);
  end

  // R queue: fetched beat (RAM output) in, AXI R out: a 3-entry shift
  // register, m_axi_rdata straight from its head register. Registers, not
  // a RAM (timing: 0x3F failed by 0.080 ns from an inferred RAM's output
  // into the DMA buffer; 0x52 by 0.054 ns from the 2-entry queue's read
  // mux into the DMA W queue). Next value with and without a pop from
  // registers, r_pop only picks (as the DMA engine's W queue).
  localparam int RQD = 3;
  logic [M_DATA_W-1:0] rq_d[RQD];
  logic rq_l[RQD];
  logic rq_v;  // rq_cnt != 0, a register (rvalid)
  logic r_last_d;
  logic [M_DATA_W-1:0] r_beat;
  always_comb begin
    for (int j = 0; j < MQ; j++) r_beat[j*64+:64] = r_q[r_lbank[j]];
  end
  always_ff @(posedge clk) begin
    for (int i = 0; i < RQD; i++) begin
      logic ld_pop, ld_stay;
      ld_pop  = r_fetch_d && 2'(i) == rq_cnt - 2'd1;
      ld_stay = r_fetch_d && 2'(i) == rq_cnt;
      if (r_pop) begin
        rq_d[i] <= ld_pop ? r_beat : rq_d[(i<RQD-1)?i+1 : i];
        rq_l[i] <= ld_pop ? r_last_d : rq_l[(i<RQD-1)?i+1 : i];
      end else if (ld_stay) begin
        rq_d[i] <= r_beat;
        rq_l[i] <= r_last_d;
      end
    end
  end
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rq_cnt   <= '0;
      rq_v     <= 1'b0;
      r_last_d <= 1'b0;
    end else begin
      r_last_d <= r_last;
      rq_cnt   <= rq_cnt + 2'(r_fetch_d) - 2'(r_pop);
      rq_v     <= rq_cnt + 2'(r_fetch_d) - 2'(r_pop) != 2'd0;
    end
  end
  assign m_axi_rvalid = rq_v;
  assign m_axi_rdata  = rq_d[0];
  assign m_axi_rlast  = rq_l[0];
  assign m_axi_rresp  = AXI_OKAY;

  //=========================================================================
  // Host Memory Write (AXI Master AW+W -> PCIe MWr -> AXI Master B)
  // Supports burst: up to 64 beats buffered, sent as one MWr TLP (512 B)
  // with DW-exact length and First/Last DW BE from the first/last strobes.
  // Two buffers: AW and W fill the fill buffer (f_*); once the TX buffer
  // (host_mwr_*) is free it is copied there in one cycle and the next
  // write can start while TX sends this one (v8; up to v7 AW / W waited
  // for the B of the previous write). B responses follow in order.
  //=========================================================================
  // TX buffer: the MWr being sent or waiting for TX
  logic [63:0] host_mwr_addr;
  logic [6:0] host_mwr_qws;  // QWs of the write (from awuser, 1..64)
  logic [63:0] host_mwr_buf[MAXB];  // QWs of the write (512 B)
  logic [7:0] host_mwr_first_strb;  // strobe of the first QW
  logic [7:0] host_mwr_last_strb;  // strobe of the last QW
  logic host_mwr_pending;  // ready to send TLP
  // Fill buffer: the write being received
  logic [63:0] f_addr;
  logic [6:0] f_qws;
  logic [63:0] f_buf[MAXB];
  logic [7:0] f_first_strb, f_last_strb;
  logic f_full;  // all beats received, waiting for the TX buffer
  logic [5:0] host_mwr_off;  // lane of the first QW on the host port
  logic [7:0] host_mwr_lastb;  // beat that holds the last QW
  logic [5:0] host_mwr_lastl;  // its lane
  logic [7:0] host_mwr_wbeat;  // W beats taken so far
  logic host_mwr_aw_rcvd;  // AW received
  // Copy fill -> TX buffer; host_mwr_pending rises 2 cycles later, when
  // mwr_ok_r (registered from host_mwr_qws) belongs to the new write
  logic mwr_copy_d;
  wire mwr_copy = f_full && !host_mwr_pending && !mwr_copy_d;
  // AW queue (v8): AWs are taken ahead into a 2-entry queue of their
  // geometry; the fill buffer loads the next one in the cycle it is copied
  // out (or as soon as one arrives when it is free), so the next write's
  // W beats follow its predecessor's without the AW -> W gap (C2H, 0x5F:
  // the bridge took the next AW only after the copy, about 14 cycles per
  // 512 B; simulation showed the engine's AW stalled 76 % of the time)
  typedef struct packed {
    logic [63:0] addr;
    logic [6:0]  qws;
    logic [5:0]  off;
    logic [7:0]  lastb;
    logic [5:0]  lastl;
  } aw_geo_t;
  aw_geo_t aq[2];
  logic aq_rp, aq_wp;
  logic [1:0] aq_cnt;
  aw_geo_t aw_in;  // geometry of the AW registered last cycle
  wire [1:0] b_pend_n = b_pend + 2'(host_mwr_pending && host_mwr_ready_pulse) -
                        2'(m_axi_bvalid && m_axi_bready);
  logic [1:0] b_pend;  // B responses owed (TLP sent, B not yet taken)
  logic host_mwr_ready_pulse;  // TX sent the MWr of the TX buffer

  // Registered handshake signals for AW+W (consistency with AR)
  logic aw_handshake_r;
  logic [63:0] aw_addr_r;
  logic [7:0] aw_len_r;
  logic [6:0] aw_user_r;
  logic w_handshake_r;
  logic [M_DATA_W-1:0] w_data_r;
  logic [M_DATA_W/8-1:0] w_strb_r;
  logic w_last_r;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      aw_handshake_r <= 0;
      aw_addr_r <= 0;
      aw_len_r <= 0;
      aw_user_r <= 0;
      w_handshake_r <= 0;
      w_last_r <= 0;
    end else begin
      aw_handshake_r <= m_axi_awvalid && m_axi_awready;
      if (m_axi_awvalid && m_axi_awready) begin
        aw_addr_r <= m_axi_awaddr;
        aw_len_r  <= m_axi_awlen;
        aw_user_r <= m_axi_awuser;
      end
      w_handshake_r <= m_axi_wvalid && m_axi_wready;
      if (m_axi_wvalid && m_axi_wready) begin
        w_last_r <= m_axi_wlast;
      end
    end
  end

  // W beat data (no reset, see above)
  always_ff @(posedge clk) begin
    if (m_axi_wvalid && m_axi_wready) begin
      w_data_r <= m_axi_wdata;
      w_strb_r <= m_axi_wstrb;
    end
  end

  // Lane of the first QW and burst position of the last QW of an incoming AW
  wire [5:0] mwr_off_in = 6'((aw_addr_r >> 3) & (64'(MQ) - 64'd1));
  // QWs of an incoming write: awuser, or full beats when awuser is 0
  wire [8:0] mwr_full_qws = 9'((10'(aw_len_r) + 10'd1) << MLQ);
  wire [6:0] mwr_qws_in = (aw_user_r != 7'd0) ? ((aw_user_r > 7'(MAXB)) ? 7'(MAXB) : aw_user_r) :
                          ((mwr_full_qws > 9'(MAXB)) ? 7'(MAXB) : 7'(mwr_full_qws));
  wire [7:0] mwr_last_in = 8'(mwr_off_in) + 8'(mwr_qws_in) - 8'd1;
  always_comb begin
    aw_in.addr  = aw_addr_r;
    aw_in.qws   = mwr_qws_in;
    aw_in.off   = mwr_off_in;
    aw_in.lastb = 8'(mwr_last_in >> MLQ);
    aw_in.lastl = 6'(mwr_last_in & 8'(MQ - 1));
  end
  // The fill buffer takes the next write's geometry: when it is free or
  // copied out this cycle, from the queue head, else straight from the AW
  // registered last cycle
  wire fill_free = (!f_full || mwr_copy) && !host_mwr_aw_rcvd;
  wire ld_q = fill_free && aq_cnt != 2'd0;
  wire ld_in = fill_free && aq_cnt == 2'd0 && aw_handshake_r;
  wire aw_ld = ld_q || ld_in;
  aw_geo_t aw_nx;
  assign aw_nx = ld_q ? aq[aq_rp] : aw_in;
  wire aq_push = aw_handshake_r && !ld_in;
  wire [1:0] aq_cnt_n = aq_cnt + 2'(aq_push) - 2'(ld_q);
  // Index of the W beat on the bus now (the registered copy lags by one;
  // wready is dropped at the beat that carries the last QW)
  logic [7:0] mwr_wbeat_in;
  // The registered last beat of the write being received
  wire mwr_fill_done = w_handshake_r && host_mwr_aw_rcvd && !f_full &&
                       (w_last_r || host_mwr_wbeat == host_mwr_lastb);
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) mwr_wbeat_in <= 0;
    else if (mwr_fill_done) mwr_wbeat_in <= 0;  // before the next AW is taken
    else if (m_axi_wvalid && m_axi_wready) mwr_wbeat_in <= mwr_wbeat_in + 8'd1;
  end

  // Scatter: entry e takes lane (e + off) mod MQ of W beat (e + off) / MQ
  always_ff @(posedge clk) begin
    if (aq_push) aq[aq_wp] <= aw_in;
    if (aw_ld) f_addr <= aw_nx.addr;
    if (w_handshake_r && host_mwr_aw_rcvd && !f_full)
      for (int e = 0; e < MAXB; e++) begin
        logic [7:0] idx;
        idx = 8'(e) + 8'(host_mwr_off);
        if ((idx >> MLQ) == host_mwr_wbeat) f_buf[e] <= w_data_r[(idx&8'(MQ-1))*64+:64];
      end
    // the payload starts at the first DW with an enabled byte: shifted
    // down one DW here when the first DW is empty, so the TX beats select
    // from a register without a shift (timing: 0x61 failed by 0.048 ns on
    // TX_HOST_MWR -> shift mux -> tx_data_r)
    if (mwr_copy) begin
      for (int i = 0; i < MAXB; i++)
      host_mwr_buf[i] <= (f_first_strb[3:0] == 4'h0) ?
          {(i < MAXB - 1) ? f_buf[(i < MAXB - 1) ? i + 1 : i][31:0] : 32'b0, f_buf[i][63:32]} :
          f_buf[i];
      host_mwr_addr <= f_addr;
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      m_axi_awready <= 1;
      m_axi_wready <= 1;
      m_axi_bvalid <= 0;
      m_axi_bresp <= AXI_OKAY;
      host_mwr_pending <= 0;
      host_mwr_aw_rcvd <= 0;
      host_mwr_qws <= 0;
      host_mwr_off <= 0;
      host_mwr_lastb <= 0;
      host_mwr_lastl <= 0;
      host_mwr_wbeat <= 0;
      host_mwr_first_strb <= 0;
      host_mwr_last_strb <= 0;
      f_qws <= 0;
      f_first_strb <= 0;
      f_last_strb <= 0;
      f_full <= 0;
      mwr_copy_d <= 0;
      b_pend <= 0;
      aq_rp <= 0;
      aq_wp <= 0;
      aq_cnt <= 0;
    end else begin
      // AW queue: push the registered AW unless the fill buffer takes it
      // directly; awready while the queue, counting the AW being
      // registered, has room
      aq_cnt <= aq_cnt_n;
      if (aq_push) aq_wp <= !aq_wp;
      if (ld_q) aq_rp <= !aq_rp;
      m_axi_awready <= (3'(aq_cnt_n) + 3'(m_axi_awvalid && m_axi_awready)) < 3'd2;

      // The fill buffer takes the next write (QW count from awuser, at most
      // 64 = 512 B, one TLP)
      if (aw_ld) begin
        f_qws <= aw_nx.qws;
        host_mwr_off <= aw_nx.off;
        host_mwr_lastb <= aw_nx.lastb;
        host_mwr_lastl <= aw_nx.lastl;
        host_mwr_aw_rcvd <= 1;
        host_mwr_wbeat <= 0;
      end

      // Accept W beats - using registered handshake
      if (w_handshake_r && host_mwr_aw_rcvd && !f_full) begin
        // Data goes to f_buf in the scatter block above
        host_mwr_wbeat <= host_mwr_wbeat + 8'd1;
        if (host_mwr_wbeat == 8'd0) f_first_strb <= w_strb_r[host_mwr_off*8+:8];
        if (host_mwr_wbeat == host_mwr_lastb) f_last_strb <= w_strb_r[host_mwr_lastl*8+:8];
      end
      // All beats received
      if (mwr_fill_done) begin
        f_full <= 1;
        host_mwr_aw_rcvd <= 0;
      end

      // Deassert wready when last beat captured
      if (m_axi_wvalid && m_axi_wready && host_mwr_aw_rcvd && !f_full) begin
        if (m_axi_wlast || mwr_wbeat_in == host_mwr_lastb) begin
          m_axi_wready <= 0;
        end
      end

      // Fill buffer -> TX buffer; the fill buffer takes the next write
      mwr_copy_d <= mwr_copy;
      if (mwr_copy) begin
        host_mwr_qws <= f_qws;
        host_mwr_first_strb <= f_first_strb;
        host_mwr_last_strb <= f_last_strb;
        f_full <= 0;
        m_axi_wready <= 1;
      end
      if (mwr_copy_d) host_mwr_pending <= 1;

      // TX sent the MWr TLP - B response owed
      if (host_mwr_pending && host_mwr_ready_pulse) host_mwr_pending <= 0;
      b_pend <= b_pend_n;
      m_axi_bvalid <= b_pend_n != 2'd0;
    end
  end

  //=========================================================================
  // TX State Machine - Arbitrates between different TX sources
  //=========================================================================
  typedef enum logic [3:0] {
    TX_IDLE,
    TX_BAR_WR_ADDR,
    TX_BAR_WR_RESP,
    TX_BAR_RD_ADDR,
    TX_BAR_RD_DATA,
    TX_BAR_CPL,
    TX_SEND_CPL,
    TX_HOST_MRD,
    TX_HOST_MWR,
    TX_MSIX,
    TX_SEND          // Wait for tx_st_ready handshake
  } tx_state_e;

  tx_state_e tx_state;

  // Pulses to signal host memory request consumed by TX (host_mrd_ready_pulse
  // and host_mwr_ready_pulse are declared with the read and write paths)

  // BAR completion info (saved from RX)
  logic [15:0] bar_req_rid;
  // 10-bit tag, TC and Attr of the BAR read, returned in its CplDs (up to
  // build 0x63 only tag bits [7:0] were returned and TC / Attr were 0: a
  // host whose root port sends 10-bit tags, dut19 with 10BitTagReq+, got
  // completions it could not match and timed out, handled firmware-first)
  logic [9:0] bar_req_tag;
  logic [2:0] bar_req_tc;
  logic [2:0] bar_req_attr;
  logic [6:0] bar_req_lower_addr;  // Lower addr for current CplD
  logic [9:0] bar_req_len;  // Original requested length in DWs
  logic [31:0] bar_req_addr;  // Current AXI read address
  logic [12:0] bar_bytes_remaining;  // Bytes still to complete (max 4KB = 4096)
  logic [511:0] bar_cpl_buffer;  // Accumulate up to 16 DW (64 B, one RCB block) per CplD
  logic [4:0] bar_dw_count;  // DWs collected for current CplD (0-16)
  logic [3:0] bar_req_fbe;  // First byte enable (from MRd)
  logic [3:0] bar_req_lbe;  // Last byte enable (from MRd)
  logic bar_first_cpl;  // Is this the first CplD?
  // Bytes the byte enables leave out at the start of the first DW and at
  // the end of the last DW (PCIe 6.0 2.3.1.1: Byte Count and Lower Address
  // count enabled bytes only). bar_bytes_remaining stays in whole DWs for
  // the CplD split; these adjust the reported fields. Up to 0x63 the full
  // DWs were reported: a host that checks (dut19, firmware-first) may treat
  // that as a Malformed TLP, fatal there.
  logic [1:0] bar_lead;
  logic [1:0] bar_trail;
  logic bar_dw1_hi;  // 1-DW read of the upper DW of a QW
  logic [4:0] bar_cpl_dw;  // DWs carried by the current CplD
  logic [63:0] bar_cpl_data;
  logic [1:0] bar_cpl_status;

  // TX arbitration fairness: BAR requests normally win in TX_IDLE, which let
  // back-to-back host BAR polling starve DMA TLPs forever. After a BAR request
  // is served while DMA TX work is pending, the next TX_IDLE slot belongs to
  // DMA (rx_st_ready is held low for that cycle).
  logic dma_turn;
  // dma_turn && dma_tx_pending, registered (timing: rx_st_ready and the
  // TX_IDLE decision use only registers). Stale by a cycle, both use it the
  // same way, so a beat is never accepted and then dropped.
  logic dma_block_r;

  // TX header/data registers (one 1024-bit beat)
  logic [127:0] tx_hdr_r;
  logic [1023:0] tx_data_r;

  // Host MWr TLP built from the buffered AXI beats and their strobes:
  // starts at the first DW with an enabled byte, ends at the last one.
  wire [6:0] mwr_beats = host_mwr_qws;  // QWs, 1..64
  wire mwr_start_hi = (host_mwr_first_strb[3:0] == 4'h0);
  wire mwr_end_lo = (host_mwr_last_strb[7:4] == 4'h0);
  wire [7:0] mwr_len_dw = {mwr_beats, 1'b0} - 8'(mwr_start_hi) - 8'(mwr_end_lo);  // 1..128
  wire [3:0] mwr_fbe = mwr_start_hi ? host_mwr_first_strb[7:4] : host_mwr_first_strb[3:0];
  wire       [   3:0] mwr_lbe = (mwr_len_dw == 8'd1) ? 4'h0 :
                                mwr_end_lo ? host_mwr_last_strb[3:0] : host_mwr_last_strb[7:4];
  wire [63:0] mwr_addr = {host_mwr_addr[63:3], mwr_start_hi, 2'b00};
  // Payload DW0 = first enabled DW: drop the low DW if it is empty
  logic [4095:0] mwr_flat;
  always_comb begin
    for (int i = 0; i < MAXB; i++) mwr_flat[i*64+:64] = host_mwr_buf[i];
  end
  wire [4095:0] mwr_pay = mwr_flat;  // already shifted at the copy
  wire [2:0] mwr_nbeats = 3'((10'(mwr_len_dw) + 10'd31) >> 5);  // 1..4 TLP beats

  // TX credits needed per source (one header credit each, data in 16 B)
  wire [5:0] mwr_dcred = 6'((9'(mwr_len_dw) + 9'd3) >> 2);  // 1..32
  function automatic logic crd_ok(input logic [1:0] t, input logic [5:0] d);
    return tx_h_ok[t] && (d == 6'd0 || tx_d_inf[t] || tx_d_avail[t] >= 16'(d));
  endfunction
  // The credit checks are registered (timing: they feed the TX arbiter and
  // rx_st_ready). They use a worst-case need from stable values (MWr:
  // ceil(beats / 2), all DWs enabled; CplD: 4, the 64 B maximum), so the
  // check is at most stricter than the exact need taken by tx_use_d. Our
  // own tx_use reaches the counters two cycles later, so no new source is
  // picked in those cycles (crd_settle); credit returns only loosen the
  // check, a cycle of delay there is harmless.
  wire [5:0] mwr_dcred_max = 6'((8'(mwr_beats) + 8'd1) >> 1);  // 1..32
  logic mrd_ok_r, mwr_ok_r, msix_ok_r, cpl_ok_r, tx_use_d1;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      mrd_ok_r  <= 1'b0;
      mwr_ok_r  <= 1'b0;
      msix_ok_r <= 1'b0;
      cpl_ok_r  <= 1'b0;
      tx_use_d1 <= 1'b0;
    end else begin
      mrd_ok_r  <= crd_ok(CRDT_NP, 6'd0);
      mwr_ok_r  <= crd_ok(CRDT_P, mwr_dcred_max);
      msix_ok_r <= crd_ok(CRDT_P, 6'd1);
      cpl_ok_r  <= crd_ok(CRDT_CPL, 6'd4);
      tx_use_d1 <= tx_use;
    end
  end
  wire crd_settle = !tx_use && !tx_use_d1;
  wire mrd_go = host_mrd_pending && mrd_ok_r && crd_settle;
  // (not in the cycle the buffer is being released after the last beat)
  wire mwr_go = host_mwr_pending && !host_mwr_ready_pulse && mwr_ok_r && crd_settle;
  wire msix_go = msix_valid && msix_ok_r && crd_settle;
  // DMA TX work that can be sent now (credits permitting)
  wire dma_tx_pending = mrd_go || mwr_go || msix_go;

  // Multi-beat MWr in progress (beats 2..4 follow in TX_SEND)
  logic [2:0] tx_beat;  // beat being presented (0..3)
  logic [2:0] tx_nbeats;  // beats of the current TLP
  logic tx_is_mwr;  // current TLP is a host MWr (release the buffer at the end)
  // The next R beat of a BAR read ends its CplD: last QW of its 64 B block
  // or of the request. A register from values stable since TX_BAR_RD_ADDR
  // (timing: 0x5A failed by 0.009 ns from the top's R valid through this
  // compare into tx_state)
  logic bar_rd_cpl;
  always_ff @(posedge clk) begin
    bar_rd_cpl <= bar_req_addr[5:3] == 3'b111 ||
                  {6'b0, bar_dw_count + 5'd2, 2'b00} >= bar_bytes_remaining;
  end

  // Byte enables -> bytes left out (PCIe 6.0 2.3.1.1, Table 2-39 / 2-40):
  // be_lead = disabled bytes before the first enabled one (First DW BE),
  // be_trail = disabled bytes after the last enabled one (Last DW BE, or
  // the First DW BE of a 1-DW read). An all-zero BE (zero-length read)
  // counts as 1 byte at offset 0: lead 0, trail 3.
  function automatic logic [1:0] be_lead(input logic [3:0] be);
    return be[0] ? 2'd0 : be[1] ? 2'd1 : be[2] ? 2'd2 : be[3] ? 2'd3 : 2'd0;
  endfunction
  function automatic logic [1:0] be_trail(input logic [3:0] be);
    return be[3] ? 2'd0 : be[2] ? 2'd1 : be[1] ? 2'd2 : 2'd3;
  endfunction

  // BAR write response taken last cycle (timing: 0x52 failed by 0.051 ns
  // from ddr_test's bvalid through the top-level B OR into tx_state)
  logic bar_b_done;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) bar_b_done <= 1'b0;
    else bar_b_done <= s_axi_bvalid && s_axi_bready;
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      tx_state <= TX_IDLE;
      s_axi_awvalid <= 0;
      s_axi_wvalid <= 0;
      s_axi_bready <= 0;
      s_axi_arvalid <= 0;
      s_axi_rready <= 0;
      tx_st_hvalid <= 0;
      tx_st_dvalid <= 0;
      tx_st_sop <= 0;
      tx_st_eop <= 0;
      tx_use <= 0;
      tx_use_type <= 0;
      tx_use_d <= 0;
      tx_beat <= 0;
      tx_nbeats <= 0;
      tx_is_mwr <= 0;
      msix_ready <= 0;
      host_mrd_ready_pulse <= 0;
      host_mwr_ready_pulse <= 0;
      // BAR request state
      bar_req_rid <= 0;
      bar_req_tag <= 0;
      bar_req_tc <= 0;
      bar_req_attr <= 0;
      bar_req_lower_addr <= 0;
      bar_req_len <= 0;
      bar_req_addr <= 0;
      bar_bytes_remaining <= 0;
      bar_dw_count <= 0;
      bar_cpl_status <= 0;
      bar_req_fbe <= 0;
      bar_req_lbe <= 0;
      bar_first_cpl <= 0;
      bar_dw1_hi <= 0;
      bar_lead <= 0;
      bar_trail <= 0;
      bar_cpl_dw <= 0;
      dma_turn <= 0;
    end else begin
      tx_use <= 0;
      msix_ready <= 0;
      host_mrd_ready_pulse <= 0;
      host_mwr_ready_pulse <= 0;

      case (tx_state)
        TX_IDLE: begin
          tx_st_hvalid <= 0;
          tx_st_dvalid <= 0;
          tx_st_sop <= 0;
          tx_st_eop <= 0;

          // Priority: BAR requests > Host MRd > Host MWr > MSI-X, except that
          // DMA gets the slot right after a BAR request (see dma_turn).
          // While dma_block_r is set, rx_st_ready is low for a request: no
          // request may be acted on (it is not taken and would run again
          // later; CplD beats go to the read path, not here), so a
          // cycle with nothing to send idles. Up to v8 a dropped
          // dma_tx_pending fell through to the BAR branches here (and that
          // path, host_mrd_pending -> s_axi_awaddr, failed by 0.004 ns on
          // 0x50).
          if (dma_block_r) begin
            if (dma_tx_pending) begin
              dma_turn <= 0;
              if (mrd_go) tx_state <= TX_HOST_MRD;
              else if (mwr_go) tx_state <= TX_HOST_MWR;
              else tx_state <= TX_MSIX;
            end
          end else if (rx_is_mwr && rx_st_bar == 3'd0) begin
            dma_turn <= dma_tx_pending;
            s_axi_awaddr <= rx_addr[AXI_ADDR_W-1:0];
            s_axi_awvalid <= 1;
            // Payload DW0 is always in data[31:0]. A 1-DW write to the upper
            // DW of a QW (addr[2]=1, e.g. Linux writel) goes to lanes [7:4].
            if (rx_dw1_hi) begin
              s_axi_wdata <= {rx_st_data[31:0], rx_st_data[31:0]};
              s_axi_wstrb <= {rx_fbe, 4'b0000};
            end else begin
              s_axi_wdata <= rx_st_data[AXI_DATA_W-1:0];
              s_axi_wstrb <= wstrb_from_be;
            end
            s_axi_wvalid <= 1;
            tx_state <= TX_BAR_WR_ADDR;
          end else if (rx_is_mrd && rx_st_bar == 3'd0) begin
            dma_turn <= dma_tx_pending;
            bar_req_rid <= rx_rid;
            bar_req_tag <= hdr_tag10(rx_st_hdr);
            bar_req_tc <= hdr_tc(rx_st_hdr);
            bar_req_attr <= hdr_attr(rx_st_hdr);
            bar_req_lower_addr <= rx_addr[6:0];
            bar_req_len <= rx_len;
            bar_req_addr <= rx_addr[AXI_ADDR_W-1:0];
            bar_req_fbe <= rx_fbe;
            bar_req_lbe <= rx_lbe;
            bar_first_cpl <= 1;
            bar_dw1_hi <= rx_dw1_hi;
            // Whole DWs (Length 0 encodes 1024 DW, 4 KB); the enabled-byte
            // adjustment is in bar_lead / bar_trail
            bar_bytes_remaining <= (rx_len == 10'd0) ? 13'd4096 : {1'b0, rx_len, 2'b00};
            bar_lead <= be_lead(rx_fbe);
            bar_trail <= (rx_len == 10'd1) ? be_trail(rx_fbe) : be_trail(rx_lbe);
            bar_dw_count <= 0;
            s_axi_araddr <= rx_addr[AXI_ADDR_W-1:0];
            s_axi_arvalid <= 1;
            tx_state <= TX_BAR_RD_ADDR;
          end else if (mrd_go) begin
            tx_state <= TX_HOST_MRD;
          end else if (mwr_go) begin
            tx_state <= TX_HOST_MWR;
          end else if (msix_go) begin
            tx_state <= TX_MSIX;
          end
        end

        //-------------------------------------------------------------
        // BAR Write: Host writes to FPGA via PCIe MWr
        //-------------------------------------------------------------
        TX_BAR_WR_ADDR: begin
          // valid drops on ready; the state moves once both have dropped,
          // from registers only (timing: 0x61 failed by 0.028 ns from the
          // local RAM arbiter through top's BAR ready mux into tx_state)
          if (s_axi_awready) s_axi_awvalid <= 0;
          if (s_axi_wready) s_axi_wvalid <= 0;
          if (!s_axi_awvalid && !s_axi_wvalid) begin
            s_axi_bready <= 1;
            tx_state <= TX_BAR_WR_RESP;
          end
        end

        TX_BAR_WR_RESP: begin
          if (s_axi_bvalid) s_axi_bready <= 0;
          if (bar_b_done) tx_state <= TX_IDLE;
        end

        //-------------------------------------------------------------
        // BAR Read: Host reads from FPGA via PCIe MRd -> CplD
        // Supports up to 4KB. Completions are split at the 64 B Read
        // Completion Boundary (PCIe 6.0 2.3.1.1): a request inside one 64 B
        // block gets one CplD, otherwise each CplD but the last ends on a
        // 64 B boundary (at most 16 DW each).
        //-------------------------------------------------------------
        TX_BAR_RD_ADDR: begin
          // as TX_BAR_WR_ADDR: the state moves once arvalid has dropped
          if (s_axi_arready) s_axi_arvalid <= 0;
          if (!s_axi_arvalid) begin
            s_axi_rready <= 1;
            tx_state <= TX_BAR_RD_DATA;
          end
        end

        TX_BAR_RD_DATA: begin
          if (s_axi_rvalid) begin
            s_axi_rready   <= 0;
            bar_cpl_status <= s_axi_rresp;

            // Data goes to bar_cpl_buffer in the data block below

            bar_dw_count   <= bar_dw_count + 5'd2;
            bar_req_addr   <= bar_req_addr + 32'd8;

            // Send the CplD when this QW is the last of its 64 B block
            // (RCB) or all requested bytes have been read (bar_rd_cpl)
            if (bar_rd_cpl) begin
              // Send this CplD
              tx_state <= TX_BAR_CPL;
            end else begin
              // Continue filling buffer
              s_axi_araddr <= bar_req_addr + 32'd8;
              s_axi_arvalid <= 1;
              tx_state <= TX_BAR_RD_ADDR;
            end
          end
        end

        TX_BAR_CPL: begin
          // DWs in this CplD: what was collected (whole 64-bit beats),
          // capped at the DWs still owed, so odd-length requests (e.g. a
          // 1-DW readl) get a CplD whose Length matches the request.
          logic [4:0] cpl_dw_this;
          cpl_dw_this = (bar_bytes_remaining[12:2] < {6'b0, bar_dw_count}) ?
              bar_bytes_remaining[6:2] : bar_dw_count;
          // Wait here until the CPL credits for this CplD are available
          if (cpl_ok_r && crd_settle) begin
            bar_cpl_dw <= cpl_dw_this;
            tx_use <= 1;
            tx_use_type <= CRDT_CPL;
            tx_use_d <= 6'((6'(cpl_dw_this) + 6'd3) >> 2);
            tx_nbeats <= 3'd1;
            tx_is_mwr <= 0;

            // Build CplD TLP header
            tx_st_sop <= 1;
            tx_st_eop <= 1;
            tx_st_hvalid <= 1;
            tx_st_dvalid <= 1;

            tx_hdr_r <= {
              // DW0: Fmt=010 (3DW+data), Type=01010 (CplD), T9, TC, T8,
              // Attr[2], LN, TH, TD, EP, Attr[1:0], AT, Length in DW; tag
              // bits, TC and Attr from the request
              {
                3'b010,
                5'b01010,
                bar_req_tag[9],
                bar_req_tc,
                bar_req_tag[8],
                bar_req_attr[2],
                4'b0,
                bar_req_attr[1:0],
                2'b00,
                5'b0,
                cpl_dw_this
              },
              // DW1: Completer ID, Status, BCM=0, ByteCount (remaining bytes)
              {
                completer_id,
                (bar_cpl_status == AXI_OKAY) ? 3'b000 : 3'b001,
                1'b0,
                // enabled bytes still owed; 4096 encodes as 0
                12'(bar_bytes_remaining - (bar_first_cpl ? 13'(bar_lead) : 13'd0) - 13'(bar_trail))
              },
              // DW2: Requester ID, Tag, Lower Address (for this CplD; the
              // first one points at the first enabled byte)
              {
                bar_req_rid,
                bar_req_tag[7:0],
                1'b0,
                bar_req_lower_addr[6:2],
                bar_first_cpl ? bar_lead : 2'b00
              },
              32'b0
            };
            tx_data_r <= {512'b0, bar_cpl_buffer};
            tx_state <= TX_SEND_CPL;
          end
        end

        TX_SEND_CPL: begin
          // Wait for tx_st_ready, then update counters
          if (tx_st_ready) begin
            tx_st_hvalid <= 0;
            tx_st_dvalid <= 0;
            tx_st_sop <= 0;
            tx_st_eop <= 0;

            // Update byte count (sent bar_cpl_dw * 4 bytes)
            bar_bytes_remaining <= bar_bytes_remaining - {6'b0, bar_cpl_dw, 2'b00};
            // Lower Address of the next CplD = first byte it carries
            bar_req_lower_addr <= bar_req_lower_addr + 7'({bar_cpl_dw, 2'b00});
            bar_first_cpl <= 0;

            // More data to read?
            if (bar_bytes_remaining > {6'b0, bar_cpl_dw, 2'b00}) begin
              // Reset buffer for next CplD
              bar_dw_count <= 0;
              // Start next AXI read
              s_axi_araddr <= bar_req_addr;
              s_axi_arvalid <= 1;
              tx_state <= TX_BAR_RD_ADDR;
            end else begin
              // All done
              tx_state <= TX_IDLE;
            end
          end
        end

        //-------------------------------------------------------------
        // Host Memory Read: FPGA reads from host via PCIe MRd
        // Length = aruser QWs * 2 DW
        //-------------------------------------------------------------
        TX_HOST_MRD: begin
          // MRd (no data), Length = qws*2 DW, BE F/F (QW aligned).
          // 3DW header below 4 GB, 4DW above (PCIe 6.0 2.2.4.1).
          tx_st_sop <= 1;
          tx_st_eop <= 1;
          tx_st_hvalid <= 1;
          tx_st_dvalid <= 0;
          host_mrd_ready_pulse <= 1;
          tx_use <= 1;
          tx_use_type <= CRDT_NP;
          tx_use_d <= 6'd0;
          tx_beat <= 0;
          tx_nbeats <= 3'd1;
          tx_is_mwr <= 0;
          if (host_mrd_addr[63:32] == 32'b0) begin
            tx_hdr_r <= {
              {3'b000, 5'b00000, 8'b0, 6'b0, {2'b0, host_mrd_qws, 1'b0}},
              {completer_id, host_mrd_tag, 4'hF, 4'hF},
              {host_mrd_addr[31:2], 2'b00},
              32'b0
            };
          end else begin
            tx_hdr_r <= {
              {3'b001, 5'b00000, 8'b0, 6'b0, {2'b0, host_mrd_qws, 1'b0}},
              {completer_id, host_mrd_tag, 4'hF, 4'hF},
              host_mrd_addr[63:32],
              {host_mrd_addr[31:2], 2'b00}
            };
          end
          tx_data_r <= '0;
          tx_state  <= TX_SEND;
        end

        //-------------------------------------------------------------
        // Host Memory Write: FPGA writes to host via PCIe MWr
        // Length = (awlen + 1) * 2 DW, data from buffer
        //-------------------------------------------------------------
        TX_HOST_MWR: begin
          // MWr: payload from the first to the last DW with an enabled byte
          // (mwr_*), First/Last DW BE from the strobes. 3DW below 4 GB.
          // 1..4 beats; the buffer is released after the last one (TX_SEND).
          tx_st_sop <= 1;
          tx_st_eop <= (mwr_nbeats == 3'd1);
          tx_st_hvalid <= 1;
          tx_st_dvalid <= 1;
          tx_use <= 1;
          tx_use_type <= CRDT_P;
          tx_use_d <= mwr_dcred;
          tx_beat <= 0;
          tx_nbeats <= mwr_nbeats;
          tx_is_mwr <= 1;
          if (mwr_addr[63:32] == 32'b0) begin
            tx_hdr_r <= {
              {3'b010, 5'b00000, 8'b0, 6'b0, 2'b0, mwr_len_dw},
              {completer_id, 8'h00, mwr_lbe, mwr_fbe},
              {mwr_addr[31:2], 2'b00},
              32'b0
            };
          end else begin
            tx_hdr_r <= {
              {3'b011, 5'b00000, 8'b0, 6'b0, 2'b0, mwr_len_dw},
              {completer_id, 8'h00, mwr_lbe, mwr_fbe},
              mwr_addr[63:32],
              {mwr_addr[31:2], 2'b00}
            };
          end
          tx_data_r <= mwr_pay[1023:0];
          tx_state  <= TX_SEND;
        end

        //-------------------------------------------------------------
        // MSI-X: Send interrupt to host (1-DW posted MWr of Message Data)
        // PCIe rules: Length=1 requires Last BE=0000, and addresses below
        // 4 GB (x86 MSI window 0xFEExxxxx) must use the 3DW header.
        //-------------------------------------------------------------
        TX_MSIX: begin
          tx_st_sop <= 1;
          tx_st_eop <= 1;
          tx_st_hvalid <= 1;
          tx_st_dvalid <= 1;
          msix_ready <= 1;
          tx_use <= 1;
          tx_use_type <= CRDT_P;
          tx_use_d <= 6'd1;
          tx_beat <= 0;
          tx_nbeats <= 3'd1;
          tx_is_mwr <= 0;
          if (msix_addr[63:32] == 32'b0) begin
            tx_hdr_r <= {
              // DW0: Fmt=010 (3DW+data), Type=00000 (MWr), Length=1DW
              {
                3'b010, 5'b00000, 8'b0, 6'b0, 10'd1
              },
              // DW1: Requester ID (us), Tag=0, Last BE=0, First BE=F
              {
                completer_id, 8'h00, 4'h0, 4'hF
              },
              // DW2: Address[31:2], reserved
              {
                msix_addr[31:2], 2'b00
              },
              32'b0
            };
          end else begin
            tx_hdr_r <= {
              // DW0: Fmt=011 (4DW+data), Type=00000 (MWr), Length=1DW
              {
                3'b011, 5'b00000, 8'b0, 6'b0, 10'd1
              },
              // DW1: Requester ID (us), Tag=0, Last BE=0, First BE=F
              {
                completer_id, 8'h00, 4'h0, 4'hF
              },
              // DW2: Address[63:32]
              msix_addr[63:32],
              // DW3: Address[31:2], reserved
              {
                msix_addr[31:2], 2'b00
              }
            };
          end
          tx_data_r <= {992'b0, msix_data};
          tx_state  <= TX_SEND;
        end

        //-------------------------------------------------------------
        // TX_SEND: Wait for R-Tile to accept the TLP
        //-------------------------------------------------------------
        TX_SEND: begin
          if (tx_st_ready) begin
            if (tx_beat + 3'd1 < tx_nbeats) begin
              // Next beat of a multi-beat MWr: data only
              tx_beat <= tx_beat + 3'd1;
              tx_st_hvalid <= 0;
              tx_st_sop <= 0;
              tx_st_dvalid <= 1;
              tx_st_eop <= (tx_beat + 3'd2 == tx_nbeats);
              case (tx_beat[1:0])
                2'd0: tx_data_r <= mwr_pay[1*1024+:1024];
                2'd1: tx_data_r <= mwr_pay[2*1024+:1024];
                default: tx_data_r <= mwr_pay[3*1024+:1024];
              endcase
            end else begin
              // R-Tile (adapter) accepted the last beat
              tx_st_hvalid <= 0;
              tx_st_dvalid <= 0;
              tx_st_sop <= 0;
              tx_st_eop <= 0;
              if (tx_is_mwr) host_mwr_ready_pulse <= 1;
              tx_is_mwr <= 0;
              tx_state  <= TX_IDLE;
            end
          end
          // Keep valid signals asserted while waiting
        end
      endcase
    end
  end

  // BAR read data into the CplD buffer (no reset; only the DWs of the CplD
  // Length are sent). Store 64-bit (2 DW = 8 bytes) data into QW slot
  // dw_count/2 (0-7). A 1-DW read at offset +4 returns the upper DW as DW0.
  always_ff @(posedge clk) begin
    if (tx_state == TX_BAR_RD_DATA && s_axi_rvalid)
      for (int q = 0; q < 8; q++)
      if (bar_dw_count[3:1] == 3'(q))
        bar_cpl_buffer[q*64+:64] <= (q == 0 && bar_dw1_hi) ? {32'b0, s_axi_rdata[63:32]} : s_axi_rdata;
  end

  //=========================================================================
  // TX Output
  //=========================================================================
  assign tx_st_hdr   = tx_hdr_r;
  assign tx_st_data  = tx_data_r;

  // Only accept new RX TLPs when in IDLE state and it is not DMA's turn
  // A request (BAR MRd / MWr, or any header but a CplD with data) is taken
  // only where TX_IDLE acts on it; CplD and data beats in any state (v8:
  // up to 0x5B every beat waited for TX_IDLE, so each MRd sent stopped the
  // CplD stream for about 2 of 18 cycles, H2C 14.1 GB/s). rx_st_req is a
  // register in rx_seg_fifo, so rx_st_ready stays a function of registers.
  assign rx_st_ready = ((tx_state == TX_IDLE) && !dma_block_r) || !rx_st_req;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) dma_block_r <= 1'b0;
    else dma_block_r <= dma_turn && dma_tx_pending;
  end

  //=========================================================================
  // Host read debug (read-only, pcie_status 0x018-0x030): slot pointers and
  // head state, the s_sent bitmap, and counters of RX completions (CplD
  // headers taken, dropped for an unknown tag, completions without data,
  // non-successful status) and MRds sent. Registered; only read by
  // software after a hang, so a cycle of lag does not matter.
  //=========================================================================
  logic [31:0] dbg_cplh, dbg_mrd;
  logic [15:0] dbg_drop, dbg_nodata, dbg_badst;
  wire rx_cpl_any = rx_st_hvalid && rx_st_sop && (rx_type == 5'b01010) && rx_st_ready;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      dbg_cplh <= '0;
      dbg_mrd <= '0;
      dbg_drop <= '0;
      dbg_nodata <= '0;
      dbg_badst <= '0;
    end else begin
      if (cr_hdr) dbg_cplh <= dbg_cplh + 1'b1;
      if (cr_hdr && !rx_tag_ok) dbg_drop <= dbg_drop + 1'b1;
      if (rx_cpl_any && !has_data(rx_fmt)) dbg_nodata <= dbg_nodata + 1'b1;
      if (rx_cpl_any && rx_st_hdr[79:77] != 3'b000) dbg_badst <= dbg_badst + 1'b1;
      if (mrd_sent) dbg_mrd <= dbg_mrd + 1'b1;
    end
  end
  always_ff @(posedge clk) begin
    rd_dbg[63:0] <= {
      8'(alloc_ptr),
      8'(send_ptr),
      8'(ret_ptr),
      rk,
      1'b0,
      h_done,
      1'b0,
      h_qws,
      1'b0,
      r_need_r,
      h_sent,
      h_fresh,
      rq_cnt,
      cpl_active,
      host_mrd_pending,
      m_axi_arready
    };
    rd_dbg[127:64] <= 64'(s_sent);
    rd_dbg[191:128] <= {dbg_cplh, dbg_drop, dbg_nodata};
    rd_dbg[255:192] <= {dbg_mrd, dbg_badst, 16'b0};
  end

endmodule
