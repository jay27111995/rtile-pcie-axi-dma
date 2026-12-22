//-----------------------------------------------------------------------------
// ddr_test - DDR4 bring-up test on the EMIF hard PHY (PHY-only mode, AFI)
//-----------------------------------------------------------------------------
// BAR0 0x9000-0x9FFF. Not a memory controller: a fixed command sequence per
// 64 B burst (ACT, RD or WR, PRE), one bank open at a time, refresh every
// TREFI. Single-burst write / read from registers, and a pattern test that
// writes `count` bursts, reads them back and compares (docs/ddr.md).
//
// Clock domains:
//   clk      core clock (500 MHz): BAR registers
//   afi_clk  PHY clock (333 MHz, quarter rate): sequencer
// Crossings (constrained by name in pcie_bridge.sdc):
//   p_*     core parameters, stable while busy, copied into j_* on accept
//   q_*     results in the afi domain, stable while idle, read by the core
//   *_meta  first stage of a 2-flop synchronizer
//
// AFI (UG-20218 4.2 / 4.3), quarter rate: every bus has 4 slots, slot 0
// first; commands use slot 0 only. Write data goes afi_wlat cycles after
// the WR command, afi_dqs_burst one memory clock earlier (slot 3 of the
// cycle before); afi_rdata_en_full is asserted with the RD command, data
// returns with afi_rdata_valid (afi_rlat is not used in PHY-only mode).
// One BL8 burst = 8 beats x 72 bits = one afi_clk of data; QW b of the
// 64 B goes in beat b, the 9th byte lane (ECC) is written as 0.
//
// Registers (offsets in the 4 KB page):
//   0x000 STATUS  [0] pll_locked [1] local_reset_done [2] local_cal_success
//                 [3] local_cal_fail [4] afi_cal_success [5] afi_cal_fail
//                 [6] ready (memory precharged after calibration) [8] busy
//                 [9] error (errors or read timeout in the last job)
//                 [10] read timeout [21:16] afi_wlat
//   0x008 CMD     write: 1 burst write, 2 burst read, 3 pattern test
//                 (write then read), 4 pattern write, 5 pattern read/check.
//                 Ignored while busy. Reads back the last command.
//   0x010 ADDR    burst address: [6:0] column[9:3] [8:7] bank group
//                 [10:9] bank [27:11] row
//   0x018 COUNT   pattern: bursts      0x020 START  pattern: first burst
//   0x028 SEED    pattern seed
//   0x030 ERRCNT  failing bursts       0x038 ERRIDX first failing burst
//   0x040 WRCYC   afi cycles of the write phase
//   0x048 RDCYC   afi cycles of the read phase
//   0x050 AFIFREQ afi_clk cycles per 2^WIN_LOG2 core cycles
//   0x058 REFCNT  refreshes issued since calibration
//   0x060 PORTWR  64 B lines written for the DMA port (ddr_axi)
//   0x068 PORTRD  64 B lines read for the DMA port
//   0x100 WBUF    8 QWs written by CMD 1
//   0x140 RBUF    8 QWs read by CMD 2, or read data of the first failing
//                 burst of a pattern test
//   0x180 EBUF    expected data of the first failing burst
// Pattern bursts use a linear burst index: [1:0] bank group, [8:2] column,
// [10:9] bank, [26:11] row (consecutive bursts rotate bank groups).
// Parameters writes while busy are ignored.
//
// DMA port: the DMA engine's local AXI port for addresses with bit 33 set
// (8 GB at local 0x2_0000_0000) comes in through ddr_axi as 64 B line
// requests with a byte mask (partial writes use the DDR4 data mask,
// afi_dm_n). The sequencer serves them between BAR jobs, one at a time,
// with the same address map as the pattern test (line = burst index).
//-----------------------------------------------------------------------------


module ddr_test #(
    // Timing in afi_clk cycles (4 memory clocks of 0.75 ns), preset values
    // rounded up with margin: tRCD / tRP 13.5 ns, tRAS 32 ns, write
    // recovery after the data 15 ns, tRFC 350 ns, tREFI 7.8 us
    parameter int TRCD       = 6,
    parameter int TRP        = 6,
    parameter int TRAS       = 12,
    parameter int TWR        = 8,
    parameter int TRFC       = 120,
    parameter int TREFI      = 2500,
    parameter int RD_TIMEOUT = 255,
    parameter int WIN_LOG2   = 20,
    parameter int DW         = 512    // DMA local port width
) (
    input logic clk,
    input logic rst_n,

    // BAR access (same handshake as msix_table)
    input  logic [11:0] s_axi_awaddr,
    input  logic        s_axi_awvalid,
    output logic        s_axi_awready,
    input  logic [63:0] s_axi_wdata,
    /* verilator lint_off UNUSEDSIGNAL */
    input  logic [ 7:0] s_axi_wstrb,    // registers are written as whole QWs
    /* verilator lint_on UNUSEDSIGNAL */
    input  logic        s_axi_wvalid,
    output logic        s_axi_wready,
    output logic [ 1:0] s_axi_bresp,
    output logic        s_axi_bvalid,
    input  logic        s_axi_bready,
    input  logic [11:0] s_axi_araddr,
    input  logic        s_axi_arvalid,
    output logic        s_axi_arready,
    output logic [63:0] s_axi_rdata,
    output logic [ 1:0] s_axi_rresp,
    output logic        s_axi_rvalid,
    input  logic        s_axi_rready,

    // DMA local port, DDR window (ddr_axi)
    input  logic [    33:0] s_dma_awaddr,
    input  logic [     7:0] s_dma_awlen,
    input  logic            s_dma_awvalid,
    output logic            s_dma_awready,
    input  logic [  DW-1:0] s_dma_wdata,
    input  logic [DW/8-1:0] s_dma_wstrb,
    input  logic            s_dma_wlast,
    input  logic            s_dma_wvalid,
    output logic            s_dma_wready,
    output logic [     1:0] s_dma_bresp,
    output logic            s_dma_bvalid,
    input  logic            s_dma_bready,
    input  logic [    33:0] s_dma_araddr,
    input  logic [     7:0] s_dma_arlen,
    input  logic            s_dma_arvalid,
    output logic            s_dma_arready,
    output logic [  DW-1:0] s_dma_rdata,
    output logic [     1:0] s_dma_rresp,
    output logic            s_dma_rlast,
    output logic            s_dma_rvalid,
    input  logic            s_dma_rready,

    // EMIF status (asynchronous)
    input logic pll_locked,
    input logic local_reset_done,
    input logic local_cal_success,
    input logic local_cal_fail,

    // AFI
    input  logic         afi_clk,
    input  logic         afi_reset_n,
    input  logic         afi_cal_success,
    input  logic         afi_cal_fail,
    input  logic [  5:0] afi_wlat,
    output logic         afi_cal_req,
    output logic [ 67:0] afi_addr,
    output logic [  7:0] afi_ba,
    output logic [  7:0] afi_bg,
    output logic [  3:0] afi_cke,
    output logic [  3:0] afi_cs_n,
    output logic [  3:0] afi_act_n,
    output logic [  3:0] afi_odt,
    output logic [  3:0] afi_rst_n,
    output logic [ 71:0] afi_dm_n,
    output logic [  3:0] afi_dqs_burst,
    output logic [  3:0] afi_wdata_valid,
    output logic [575:0] afi_wdata,
    output logic [  3:0] afi_rdata_en_full,
    input  logic [575:0] afi_rdata,
    input  logic [  3:0] afi_rdata_valid
);

  localparam logic [1:0] AXI_OKAY = 2'b00;

  localparam logic [2:0] CMD_WR = 3'd1;
  localparam logic [2:0] CMD_RD = 3'd2;
  localparam logic [2:0] CMD_TEST = 3'd3;
  /* verilator lint_off UNUSEDPARAM */
  localparam logic [2:0] CMD_TEST_WR = 3'd4;  // pattern write only (no check)
  /* verilator lint_on UNUSEDPARAM */
  localparam logic [2:0] CMD_TEST_RD = 3'd5;

  // Pattern QW: burst index, lane and seed mixed so that a burst read from
  // a wrong address or lane differs in many bits
  function automatic logic [63:0] pat(input logic [31:0] idx, input logic [2:0] lane,
                                      input logic [63:0] seed);
    logic [31:0] l;
    l = {29'b0, lane};
    return {
      idx ^ seed[63:32] ^ (l * 32'h1111_1111),
      ~{idx[15:0], idx[31:16]} ^ seed[31:0] ^ (l * 32'h0101_0101)
    };
  endfunction

  function automatic logic [511:0] pat_burst(input logic [31:0] idx, input logic [63:0] seed);
    logic [511:0] d;
    for (int j = 0; j < 8; j++) d[j*64+:64] = pat(idx, 3'(j), seed);
    return d;
  endfunction

  //===========================================================================
  // Core domain: registers
  //===========================================================================
  logic [  2:0] p_cmd;
  logic [ 27:0] p_addr;
  logic [ 31:0] p_count;
  logic [ 31:0] p_start;
  logic [ 63:0] p_seed;
  logic [ 63:0] p_wbuf                             [8];
  logic         req_t;  // toggles once per command

  // afi domain results (q_*), read by the core when idle
  logic [511:0] q_rbuf;
  logic [511:0] q_ebuf;
  logic [ 31:0] q_errcnt;
  logic [ 31:0] q_erridx;
  logic [ 47:0] q_wrcyc;
  logic [ 47:0] q_rdcyc;
  logic [ 31:0] q_refcnt;
  logic [ 31:0] q_portwr;
  logic [ 31:0] q_portrd;
  logic         q_rd_timeout;
  logic [  5:0] q_wlat;
  logic         q_ready;
  logic         q_done_t;
  logic [ 23:0] q_gray;

  // Synchronizers into the core domain
  logic [6:0] st_meta, st_sync;
  logic done_meta, done_sync;
  logic [23:0] gray_meta, gray_sync;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      st_meta   <= '0;
      st_sync   <= '0;
      done_meta <= 1'b0;
      done_sync <= 1'b0;
      gray_meta <= '0;
      gray_sync <= '0;
    end else begin
      st_meta <= {
        q_ready,
        afi_cal_fail,
        afi_cal_success,
        local_cal_fail,
        local_cal_success,
        local_reset_done,
        pll_locked
      };
      st_sync <= st_meta;
      done_meta <= q_done_t;
      done_sync <= done_meta;
      gray_meta <= q_gray;
      gray_sync <= gray_meta;
    end
  end

  wire busy = req_t != done_sync;

  // afi_clk frequency: afi cycles counted over 2^WIN_LOG2 core cycles
  function automatic logic [23:0] gray2bin(input logic [23:0] g);
    logic [23:0] b;
    b[23] = g[23];
    for (int i = 22; i >= 0; i--) b[i] = b[i+1] ^ g[i];
    return b;
  endfunction

  logic [WIN_LOG2-1:0] win;
  logic [23:0] gray_bin, gray_last, afi_freq;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      win       <= '0;
      gray_bin  <= '0;
      gray_last <= '0;
      afi_freq  <= '0;
    end else begin
      win      <= win + 1'b1;
      gray_bin <= gray2bin(gray_sync);
      if (win == '0) begin
        afi_freq  <= gray_bin - gray_last;
        gray_last <= gray_bin;
      end
    end
  end

  // Write channel: the request is registered first and applied a cycle
  // later (timing: the block sits by the EMIF, far from the bridge, so the
  // bridge's address / data only drive these registers)
  wire wr_fire = s_axi_awvalid && s_axi_wvalid && s_axi_awready && s_axi_wready;
  logic [11:0] wa;
  logic [63:0] wd;
  logic wr_pend;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      p_cmd         <= '0;
      p_addr        <= '0;
      p_count       <= '0;
      p_start       <= '0;
      p_seed        <= '0;
      req_t         <= 1'b0;
      wa            <= '0;
      wd            <= '0;
      wr_pend       <= 1'b0;
      s_axi_awready <= 1'b1;
      s_axi_wready  <= 1'b1;
      s_axi_bvalid  <= 1'b0;
      s_axi_bresp   <= AXI_OKAY;
      for (int j = 0; j < 8; j++) p_wbuf[j] <= '0;
    end else begin
      wr_pend <= 1'b0;
      if (wr_fire) begin
        wa            <= s_axi_awaddr;
        wd            <= s_axi_wdata;
        wr_pend       <= 1'b1;
        s_axi_awready <= 1'b0;
        s_axi_wready  <= 1'b0;
      end
      if (wr_pend) begin
        if (!busy) begin
          case (wa)
            12'h008: begin
              if (wd[2:0] >= CMD_WR && wd[2:0] <= CMD_TEST_RD) begin
                p_cmd <= wd[2:0];
                req_t <= !req_t;
              end
            end
            12'h010: p_addr <= wd[27:0];
            12'h018: p_count <= wd[31:0];
            12'h020: p_start <= wd[31:0];
            12'h028: p_seed <= wd;
            default: if (wa[11:6] == 6'h04) p_wbuf[wa[5:3]] <= wd;  // 0x100
          endcase
        end
        s_axi_bvalid <= 1'b1;
      end
      if (s_axi_bvalid && s_axi_bready) begin
        s_axi_bvalid  <= 1'b0;
        s_axi_awready <= 1'b1;
        s_axi_wready  <= 1'b1;
      end
    end
  end

  // Read channel: address registered, data loaded a cycle later (timing,
  // as the write channel)
  logic [11:0] ra;
  logic rd_pend;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      s_axi_arready <= 1'b1;
      s_axi_rvalid  <= 1'b0;
      s_axi_rresp   <= AXI_OKAY;
      s_axi_rdata   <= '0;
      ra            <= '0;
      rd_pend       <= 1'b0;
    end else begin
      rd_pend <= 1'b0;
      if (s_axi_arvalid && s_axi_arready) begin
        ra            <= s_axi_araddr;
        rd_pend       <= 1'b1;
        s_axi_arready <= 1'b0;
      end
      if (rd_pend) begin
        case (ra)
          12'h000:
          s_axi_rdata <= {
            42'b0,
            q_wlat,
            5'b0,
            q_rd_timeout,
            (q_errcnt != 0) || q_rd_timeout,
            busy,
            1'b0,
            st_sync[6:0]
          };
          12'h008: s_axi_rdata <= {61'b0, p_cmd};
          12'h010: s_axi_rdata <= {36'b0, p_addr};
          12'h018: s_axi_rdata <= {32'b0, p_count};
          12'h020: s_axi_rdata <= {32'b0, p_start};
          12'h028: s_axi_rdata <= p_seed;
          12'h030: s_axi_rdata <= {32'b0, q_errcnt};
          12'h038: s_axi_rdata <= {32'b0, q_erridx};
          12'h040: s_axi_rdata <= {16'b0, q_wrcyc};
          12'h048: s_axi_rdata <= {16'b0, q_rdcyc};
          12'h050: s_axi_rdata <= {40'b0, afi_freq};
          12'h058: s_axi_rdata <= {32'b0, q_refcnt};
          12'h060: s_axi_rdata <= {32'b0, q_portwr};
          12'h068: s_axi_rdata <= {32'b0, q_portrd};
          default: begin
            case (ra[11:6])
              6'h04:   s_axi_rdata <= p_wbuf[ra[5:3]];
              6'h05:   s_axi_rdata <= q_rbuf[ra[5:3]*64+:64];
              6'h06:   s_axi_rdata <= q_ebuf[ra[5:3]*64+:64];
              default: s_axi_rdata <= '0;
            endcase
          end
        endcase
        s_axi_rvalid <= 1'b1;
      end
      if (s_axi_rvalid && s_axi_rready) begin
        s_axi_rvalid  <= 1'b0;
        s_axi_arready <= 1'b1;
      end
    end
  end

  // Current burst
  logic [16:0] c_row;
  logic [1:0] c_ba, c_bg;
  logic [6:0] c_col;
  logic c_write;
  logic [511:0] c_wdata;
  logic [511:0] c_rdata;
  logic [511:0] c_exp;
  logic [63:0] c_mask;  // byte mask of the 64 B (DMA port writes)
  logic c_port;  // the burst is a DMA port request
  logic c_got;

  //===========================================================================
  // DMA port (core clock AXI slave, line requests on afi_clk)
  //===========================================================================
  logic port_valid, port_pop, port_write, port_push, port_rst_n;
  logic [ 26:0] port_line;
  logic [511:0] port_data;
  logic [ 63:0] port_mask;

  ddr_axi #(
      .DW(DW)
  ) u_axi (
      .clk,
      .rst_n,
      .s_axi_awaddr (s_dma_awaddr),
      .s_axi_awlen  (s_dma_awlen),
      .s_axi_awvalid(s_dma_awvalid),
      .s_axi_awready(s_dma_awready),
      .s_axi_wdata  (s_dma_wdata),
      .s_axi_wstrb  (s_dma_wstrb),
      .s_axi_wlast  (s_dma_wlast),
      .s_axi_wvalid (s_dma_wvalid),
      .s_axi_wready (s_dma_wready),
      .s_axi_bresp  (s_dma_bresp),
      .s_axi_bvalid (s_dma_bvalid),
      .s_axi_bready (s_dma_bready),
      .s_axi_araddr (s_dma_araddr),
      .s_axi_arlen  (s_dma_arlen),
      .s_axi_arvalid(s_dma_arvalid),
      .s_axi_arready(s_dma_arready),
      .s_axi_rdata  (s_dma_rdata),
      .s_axi_rresp  (s_dma_rresp),
      .s_axi_rlast  (s_dma_rlast),
      .s_axi_rvalid (s_dma_rvalid),
      .s_axi_rready (s_dma_rready),
      .afi_clk,
      .afi_reset_n,
      .req_valid    (port_valid),
      .req_pop      (port_pop),
      .req_write    (port_write),
      .req_line     (port_line),
      .req_data     (port_data),
      .req_mask     (port_mask),
      .rsp_push     (port_push),
      .rsp_data     (c_rdata),
      .port_rst_n
  );

  //===========================================================================
  // afi domain: sequencer
  //===========================================================================
  logic req_meta, req_sync, req_seen;

  // Job, copied from p_* on accept
  logic [2:0] j_cmd;
  logic [27:0] j_addr;
  logic [31:0] j_count;
  logic [31:0] j_start;
  logic [63:0] j_seed;
  logic [511:0] j_wbuf;

  logic job;  // a job is running
  logic wr_phase;  // pattern: writing (else reading)
  logic [31:0] idx;  // pattern: burst index
  logic [31:0] left;  // pattern: bursts left in this phase

  typedef enum logic [3:0] {
    S_CAL,
    S_IDLE,
    S_PORT,
    S_START,
    S_NEXT,
    S_ACT,
    S_RCD,
    S_CMD,
    S_WDATA,
    S_RWAIT,
    S_CHECK,
    S_PRE,
    S_RP,
    S_REF,
    S_RFC
  } st_e;
  st_e st;

  logic [7:0] cnt;  // wait counter
  logic [7:0] ras;  // cycles since ACT (saturating)
  logic [6:0] wk;  // cycles since WR
  logic [15:0] ref_cnt;
  logic ref_due;
  logic [23:0] q_bcnt;

  // DDR4 command on slot 0: {ACT_n, A16 RAS_n, A15 CAS_n, A14 WE_n}
  localparam logic [2:0] C_RD = 3'b101;
  localparam logic [2:0] C_WR = 3'b100;
  localparam logic [2:0] C_PRE = 3'b010;
  localparam logic [2:0] C_REF = 3'b001;

  task automatic cmd_slot0(input logic act, input logic [16:0] a, input logic [1:0] ba,
                           input logic [1:0] bg);
    afi_cs_n  <= 4'b1110;
    afi_act_n <= {3'b111, !act};
    afi_addr  <= {51'b0, a};
    afi_ba    <= {6'b0, ba};
    afi_bg    <= {6'b0, bg};
  endtask

  // Column command address: A16-A14 command, A12 BC_n = 1 (BL8), A10 = 0
  function automatic logic [16:0] col_addr(input logic [2:0] c, input logic [6:0] col);
    return {c, 1'b0, 1'b1, 1'b0, 1'b0, col, 3'b000};
  endfunction

  wire [5:0] wlat = q_wlat;

  always_ff @(posedge afi_clk or negedge afi_reset_n) begin
    if (!afi_reset_n) begin
      req_meta          <= 1'b0;
      req_sync          <= 1'b0;
      req_seen          <= 1'b0;
      q_done_t          <= 1'b0;
      q_ready           <= 1'b0;
      q_wlat            <= '0;
      q_errcnt          <= '0;
      q_erridx          <= '0;
      q_wrcyc           <= '0;
      q_rdcyc           <= '0;
      q_refcnt          <= '0;
      q_rd_timeout      <= 1'b0;
      q_bcnt            <= '0;
      q_gray            <= '0;
      st                <= S_CAL;
      job               <= 1'b0;
      wr_phase          <= 1'b0;
      cnt               <= '0;
      ras               <= '0;
      wk                <= '0;
      ref_cnt           <= 16'(TREFI);
      ref_due           <= 1'b0;
      c_got             <= 1'b0;
      j_cmd             <= '0;
      j_addr            <= '0;
      j_count           <= '0;
      j_start           <= '0;
      j_seed            <= '0;
      j_wbuf            <= '0;
      idx               <= '0;
      left              <= '0;
      c_row             <= '0;
      c_ba              <= '0;
      c_bg              <= '0;
      c_col             <= '0;
      c_write           <= 1'b0;
      c_wdata           <= '0;
      c_rdata           <= '0;
      c_exp             <= '0;
      c_mask            <= '1;
      c_port            <= 1'b0;
      q_portwr          <= '0;
      q_portrd          <= '0;
      q_rbuf            <= '0;
      q_ebuf            <= '0;
      afi_cs_n          <= 4'hF;
      afi_act_n         <= 4'hF;
      afi_addr          <= '0;
      afi_ba            <= '0;
      afi_bg            <= '0;
      afi_odt           <= 4'h0;
      afi_dqs_burst     <= 4'h0;
      afi_wdata_valid   <= 4'h0;
      afi_rdata_en_full <= 4'h0;
    end else begin
      req_meta <= req_t;
      req_sync <= req_meta;
      q_bcnt   <= q_bcnt + 1'b1;
      q_gray   <= q_bcnt ^ (q_bcnt >> 1);
      if (ras != 8'hFF) ras <= ras + 1'b1;
      // Default: deselect, no data
      afi_cs_n          <= 4'hF;
      afi_act_n         <= 4'hF;
      afi_odt           <= 4'h0;
      afi_dqs_burst     <= 4'h0;
      afi_wdata_valid   <= 4'h0;
      afi_rdata_en_full <= 4'h0;
      // Refresh timer (runs once calibrated)
      if (q_ready) begin
        if (ref_cnt == 0) begin
          ref_cnt <= 16'(TREFI);
          ref_due <= 1'b1;
        end else ref_cnt <= ref_cnt - 1'b1;
      end
      if (job) begin
        if (wr_phase) q_wrcyc <= q_wrcyc + 1'b1;
        else q_rdcyc <= q_rdcyc + 1'b1;
      end

      case (st)
        S_CAL: begin
          if (afi_cal_success) begin
            q_wlat <= afi_wlat;
            // Precharge all banks (A10 = 1)
            cmd_slot0(1'b0, {C_PRE, 3'b000, 1'b1, 10'b0}, 2'b0, 2'b0);
            cnt <= 8'(TRP);
            st  <= S_RP;
          end
        end

        S_IDLE: begin
          if (ref_due) st <= S_REF;
          else if (req_sync != req_seen) begin
            req_seen <= req_sync;
            j_cmd    <= p_cmd;
            j_addr   <= p_addr;
            j_count  <= p_count;
            j_start  <= p_start;
            j_seed   <= p_seed;
            for (int k = 0; k < 8; k++) j_wbuf[k*64+:64] <= p_wbuf[k];
            q_errcnt     <= '0;
            q_erridx     <= '0;
            q_wrcyc      <= '0;
            q_rdcyc      <= '0;
            q_rd_timeout <= 1'b0;
            st           <= S_START;
          end else if (port_valid && port_rst_n) st <= S_PORT;
        end

        S_PORT: begin
          // One DMA line request (popped this cycle), linear map as pattern
          c_port  <= 1'b1;
          c_write <= port_write;
          c_bg    <= port_line[1:0];
          c_col   <= port_line[8:2];
          c_ba    <= port_line[10:9];
          c_row   <= {1'b0, port_line[26:11]};
          c_wdata <= port_data;
          c_mask  <= port_mask;
          if (port_write) q_portwr <= q_portwr + 1'b1;
          else q_portrd <= q_portrd + 1'b1;
          st <= S_ACT;
        end

        S_START: begin
          // From the j_* copies only (p_* cross from the core clock)
          job      <= 1'b1;
          wr_phase <= (j_cmd != CMD_RD) && (j_cmd != CMD_TEST_RD);
          idx      <= j_start;
          left     <= (j_cmd == CMD_WR || j_cmd == CMD_RD) ? 32'd1 : j_count;
          st       <= S_NEXT;
        end

        S_NEXT: begin
          if (ref_due) st <= S_REF;
          else if (!job) st <= S_IDLE;
          else if (left == 0) begin
            if (wr_phase && j_cmd == CMD_TEST) begin
              wr_phase <= 1'b0;
              idx      <= j_start;
              left     <= j_count;
            end else begin
              job      <= 1'b0;
              q_done_t <= req_seen;
              st       <= S_IDLE;
            end
          end else begin
            c_port  <= 1'b0;
            c_mask  <= '1;
            c_write <= wr_phase;
            if (j_cmd == CMD_WR || j_cmd == CMD_RD) begin
              c_col   <= j_addr[6:0];
              c_bg    <= j_addr[8:7];
              c_ba    <= j_addr[10:9];
              c_row   <= j_addr[27:11];
              c_wdata <= j_wbuf;
            end else begin
              c_bg    <= idx[1:0];
              c_col   <= idx[8:2];
              c_ba    <= idx[10:9];
              c_row   <= {1'b0, idx[26:11]};
              c_wdata <= pat_burst(idx, j_seed);
              c_exp   <= pat_burst(idx, j_seed);
            end
            st <= S_ACT;
          end
        end

        S_ACT: begin
          cmd_slot0(1'b1, c_row, c_ba, c_bg);
          ras <= '0;
          cnt <= 8'(TRCD - 1);
          st  <= S_RCD;
        end

        S_RCD: begin
          if (cnt == 0) begin
            // wlat 0: the DQS preamble goes one cycle before the command
            if (c_write && wlat == 0) afi_dqs_burst <= 4'b1000;
            st <= S_CMD;
          end else cnt <= cnt - 1'b1;
        end

        S_CMD: begin
          if (c_write) begin
            cmd_slot0(1'b0, col_addr(C_WR, c_col), c_ba, c_bg);
            afi_odt <= 4'hF;
            if (wlat == 0) begin
              afi_dqs_burst   <= 4'hF;
              afi_wdata_valid <= 4'hF;
            end else if (wlat == 1) afi_dqs_burst <= 4'b1000;
            wk <= 7'd1;
            st <= S_WDATA;
          end else begin
            cmd_slot0(1'b0, col_addr(C_RD, c_col), c_ba, c_bg);
            afi_rdata_en_full <= 4'hF;
            c_got <= 1'b0;
            cnt <= 8'(RD_TIMEOUT);
            st <= S_RWAIT;
          end
        end

        S_WDATA: begin
          // Outputs set here appear wk cycles after the WR command
          wk <= wk + 1'b1;
          if (wk == 7'd1) afi_odt <= 4'hF;
          if (7'(wlat) == wk + 7'd1) afi_dqs_burst <= 4'b1000;
          if (7'(wlat) == wk) begin
            afi_dqs_burst   <= 4'hF;
            afi_wdata_valid <= 4'hF;
          end
          if (wk > 7'(wlat) + 7'(TWR) && ras >= 8'(TRAS)) st <= S_PRE;
        end

        S_RWAIT: begin
          if (!c_got) begin
            if (afi_rdata_valid != 4'h0) begin
              for (int b = 0; b < 8; b++) c_rdata[b*64+:64] <= afi_rdata[b*72+:64];
              c_got <= 1'b1;
            end else if (cnt == 0) begin
              q_rd_timeout <= 1'b1;
              c_rdata      <= '1;
              c_got        <= 1'b1;
            end else cnt <= cnt - 1'b1;
          end else if (ras >= 8'(TRAS)) st <= S_CHECK;
        end

        S_CHECK: begin
          // DMA port read: data goes back through the response FIFO
          // (port_push below); else BAR read / pattern check
          if (!c_port) begin
            if (j_cmd == CMD_RD) q_rbuf <= c_rdata;
            else if (c_rdata != c_exp) begin
              if (q_errcnt == 0) begin
                q_erridx <= idx;
                q_rbuf   <= c_rdata;
                q_ebuf   <= c_exp;
              end
              if (q_errcnt != 32'hFFFF_FFFF) q_errcnt <= q_errcnt + 1'b1;
            end
          end
          st <= S_PRE;
        end

        S_PRE: begin
          cmd_slot0(1'b0, {C_PRE, 14'b0}, c_ba, c_bg);
          cnt <= 8'(TRP - 1);
          if (!c_port) begin
            idx  <= idx + 1'b1;
            left <= left - 1'b1;
          end
          st <= S_RP;
        end

        S_RP: begin
          if (cnt == 0) begin
            q_ready <= 1'b1;
            st      <= S_NEXT;
          end else cnt <= cnt - 1'b1;
        end

        S_REF: begin
          cmd_slot0(1'b0, {C_REF, 14'b0}, 2'b0, 2'b0);
          ref_due <= 1'b0;
          cnt     <= 8'(TRFC - 1);
          st      <= S_RFC;
        end

        S_RFC: begin
          if (cnt == 0) begin
            q_refcnt <= q_refcnt + 1'b1;
            st       <= S_NEXT;
          end else cnt <= cnt - 1'b1;
        end

        default: st <= S_IDLE;
      endcase
    end
  end

  // Write data and data mask (no reset): valid only with afi_wdata_valid.
  // afi_dm_n bit b*9+k is byte k of beat b (1 = written, DDR4 DM_n)
  always_ff @(posedge afi_clk) begin
    for (int b = 0; b < 8; b++) begin
      afi_wdata[b*72+:72] <= {8'h00, c_wdata[b*64+:64]};
      afi_dm_n[b*9+:9]    <= {1'b1, c_mask[b*8+:8]};
    end
  end

  assign port_pop    = st == S_PORT;
  // A line read while the port was reset is dropped (no stale response)
  assign port_push   = st == S_CHECK && c_port && port_rst_n;

  assign afi_cal_req = 1'b0;
  assign afi_cke     = 4'hF;
  assign afi_rst_n   = 4'hF;

endmodule
