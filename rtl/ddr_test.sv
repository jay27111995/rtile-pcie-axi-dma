//-----------------------------------------------------------------------------
// ddr_test - DDR4 bring-up test on the EMIF hard PHY (PHY-only mode, AFI)
//-----------------------------------------------------------------------------
// BAR0 0x9000-0x9FFF. BAR registers, a job engine and the DDR4 controller
// (ddr4_ctrl: open rows, back-to-back columns, pipelined reads, refresh).
// Single-burst write / read from registers, and a pattern test that
// writes `count` bursts, reads them back and compares (docs/4-ddr4). The
// job engine requests one burst per afi cycle and checks read data as it
// comes back (in order).
//
// Clock domains:
//   clk      core clock (500 MHz): BAR registers
//   afi_clk  PHY clock (333 MHz, quarter rate): sequencer
// Crossings (constrained by name in pcie_bridge.sdc):
//   p_*     core parameters, stable while busy, copied into j_* on accept
//   q_*     results in the afi domain, stable while idle, read by the core
//   *_meta  first stage of a 2-flop synchronizer
//
// AFI timing (slot 0 commands, write data afi_wlat after WR, read data
// with afi_rdata_valid): see ddr4_ctrl.sv. One BL8 burst = 8 beats x 72
// bits = one afi_clk of data; QW b of the 64 B goes in beat b, the 9th
// byte lane (ECC) is written as 0.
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
// afi_dm_n). The controller takes them between BAR jobs (a job has
// priority and the port waits while it runs), with the same address map
// as the pattern test (line = burst index).
//-----------------------------------------------------------------------------


module ddr_test #(
    parameter int RD_TIMEOUT = 255,
    parameter int WIN_LOG2   = 20,
    parameter int DW         = 512   // DMA local port width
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
    output logic            s_dma_line_wait, // DMA perf counter (ddr_axi)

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
            12'(bar0_regs_pkg::DDR_CMD): begin
              if (wd[2:0] >= CMD_WR && wd[2:0] <= CMD_TEST_RD) begin
                p_cmd <= wd[2:0];
                req_t <= !req_t;
              end
            end
            12'(bar0_regs_pkg::DDR_ADDR): p_addr <= wd[27:0];
            12'(bar0_regs_pkg::DDR_COUNT): p_count <= wd[31:0];
            12'(bar0_regs_pkg::DDR_START): p_start <= wd[31:0];
            12'(bar0_regs_pkg::DDR_SEED): p_seed <= wd;
            default: if (wa[11:6] == 6'(bar0_regs_pkg::DDR_WBUF_BASE >> 6)) p_wbuf[wa[5:3]] <= wd;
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
          12'(bar0_regs_pkg::DDR_STATUS):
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
          12'(bar0_regs_pkg::DDR_CMD): s_axi_rdata <= {61'b0, p_cmd};
          12'(bar0_regs_pkg::DDR_ADDR): s_axi_rdata <= {36'b0, p_addr};
          12'(bar0_regs_pkg::DDR_COUNT): s_axi_rdata <= {32'b0, p_count};
          12'(bar0_regs_pkg::DDR_START): s_axi_rdata <= {32'b0, p_start};
          12'(bar0_regs_pkg::DDR_SEED): s_axi_rdata <= p_seed;
          12'(bar0_regs_pkg::DDR_ERRCNT): s_axi_rdata <= {32'b0, q_errcnt};
          12'(bar0_regs_pkg::DDR_ERRIDX): s_axi_rdata <= {32'b0, q_erridx};
          12'(bar0_regs_pkg::DDR_WRCYC): s_axi_rdata <= {16'b0, q_wrcyc};
          12'(bar0_regs_pkg::DDR_RDCYC): s_axi_rdata <= {16'b0, q_rdcyc};
          12'(bar0_regs_pkg::DDR_AFIFREQ): s_axi_rdata <= {40'b0, afi_freq};
          12'(bar0_regs_pkg::DDR_REFCNT): s_axi_rdata <= {32'b0, q_refcnt};
          12'(bar0_regs_pkg::DDR_PORTWR): s_axi_rdata <= {32'b0, q_portwr};
          12'(bar0_regs_pkg::DDR_PORTRD): s_axi_rdata <= {32'b0, q_portrd};
          default: begin
            case (ra[11:6])
              6'(bar0_regs_pkg::DDR_WBUF_BASE >> 6): s_axi_rdata <= p_wbuf[ra[5:3]];
              6'(bar0_regs_pkg::DDR_RBUF_BASE >> 6): s_axi_rdata <= q_rbuf[ra[5:3]*64+:64];
              6'(bar0_regs_pkg::DDR_EBUF_BASE >> 6): s_axi_rdata <= q_ebuf[ra[5:3]*64+:64];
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

  //===========================================================================
  // DMA port (core clock AXI slave, line requests on afi_clk)
  //===========================================================================
  logic port_valid, port_pop, port_write, port_push, port_rst_n;
  logic [ 26:0] port_line;
  logic [511:0] port_data;
  logic [ 63:0] port_mask;
  logic [511:0] rsp_data;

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
      .rsp_data     (rsp_data),
      .port_rst_n,
      .line_wait    (s_dma_line_wait)
  );

  //===========================================================================
  // afi domain: BAR job engine (requests) and the DDR4 controller
  //===========================================================================
  logic req_meta, req_sync, req_seen;

  // Job, copied from p_* on accept
  logic [  2:0] j_cmd;
  logic [ 27:0] j_addr;
  logic [ 31:0] j_count;
  logic [ 31:0] j_start;
  logic [ 63:0] j_seed;
  logic [511:0] j_wbuf;

  typedef enum logic [1:0] {
    JS_IDLE,
    JS_START,
    JS_RUN,
    JS_DRAIN
  } js_e;
  js_e js;

  logic job;  // a job is running (the DMA port waits)
  logic wr_phase;  // pattern: writing (else reading)
  logic [31:0] idx;  // next burst to request
  logic [31:0] left;  // bursts left to request in this phase
  logic [31:0] ridx;  // next burst to check
  logic [31:0] rleft;  // read responses still due in this phase
  logic [23:0] q_bcnt;

  // Job request register: one burst waiting for the controller
  logic jr_valid, jr_write;
  logic [  1:0] jr_bg;
  logic [  1:0] jr_ba;
  logic [ 16:0] jr_row;
  logic [  6:0] jr_col;
  logic [511:0] jr_data;

  // Controller
  logic c_ready_o, c_idle, c_req_valid, c_req_ready, c_req_port, c_req_write;
  logic [  1:0] c_req_bg;
  logic [  1:0] c_req_ba;
  logic [ 16:0] c_req_row;
  logic [  6:0] c_req_col;
  logic [511:0] c_req_data;
  logic [ 63:0] c_req_mask;
  logic c_rsp_valid, c_rsp_port, c_rsp_timeout;

  // Request mux: the job first, the DMA port only while no job runs
  wire port_ok = !job && port_valid && port_rst_n;
  assign c_req_valid = jr_valid || port_ok;
  assign c_req_port  = !jr_valid;
  assign c_req_write = jr_valid ? jr_write : port_write;
  assign c_req_bg    = jr_valid ? jr_bg : port_line[1:0];
  assign c_req_ba    = jr_valid ? jr_ba : port_line[10:9];
  assign c_req_row   = jr_valid ? jr_row : {1'b0, port_line[26:11]};
  assign c_req_col   = jr_valid ? jr_col : port_line[8:2];
  assign c_req_data  = jr_valid ? jr_data : port_data;
  assign c_req_mask  = jr_valid ? '1 : port_mask;
  assign port_pop    = !jr_valid && port_ok && c_req_ready;
  // A line read while the port was reset is dropped (no stale response)
  assign port_push   = c_rsp_valid && c_rsp_port && port_rst_n;

  ddr4_ctrl #(
      .RD_TIMEOUT(RD_TIMEOUT)
  ) u_ctrl (
      .afi_clk,
      .afi_reset_n,
      .req_valid  (c_req_valid),
      .req_ready  (c_req_ready),
      .req_port   (c_req_port),
      .req_write  (c_req_write),
      .req_bg     (c_req_bg),
      .req_ba     (c_req_ba),
      .req_row    (c_req_row),
      .req_col    (c_req_col),
      .req_data   (c_req_data),
      .req_mask   (c_req_mask),
      .rsp_valid  (c_rsp_valid),
      .rsp_port   (c_rsp_port),
      .rsp_timeout(c_rsp_timeout),
      .rsp_data,
      .ready      (c_ready_o),
      .idle       (c_idle),
      .wlat_o     (q_wlat),
      .refcnt     (q_refcnt),
      .afi_cal_success,
      .afi_wlat,
      .afi_addr,
      .afi_ba,
      .afi_bg,
      .afi_cs_n,
      .afi_act_n,
      .afi_odt,
      .afi_dm_n,
      .afi_dqs_burst,
      .afi_wdata_valid,
      .afi_wdata,
      .afi_rdata_en_full,
      .afi_rdata,
      .afi_rdata_valid
  );
  assign q_ready = c_ready_o;

  wire job_rsp = c_rsp_valid && !c_rsp_port;
  wire [511:0] chk_exp = pat_burst(ridx, j_seed);

  always_ff @(posedge afi_clk or negedge afi_reset_n) begin
    if (!afi_reset_n) begin
      req_meta     <= 1'b0;
      req_sync     <= 1'b0;
      req_seen     <= 1'b0;
      q_done_t     <= 1'b0;
      q_errcnt     <= '0;
      q_erridx     <= '0;
      q_wrcyc      <= '0;
      q_rdcyc      <= '0;
      q_rd_timeout <= 1'b0;
      q_bcnt       <= '0;
      q_gray       <= '0;
      q_portwr     <= '0;
      q_portrd     <= '0;
      q_rbuf       <= '0;
      q_ebuf       <= '0;
      js           <= JS_IDLE;
      job          <= 1'b0;
      wr_phase     <= 1'b0;
      idx          <= '0;
      left         <= '0;
      ridx         <= '0;
      rleft        <= '0;
      j_cmd        <= '0;
      j_addr       <= '0;
      j_count      <= '0;
      j_start      <= '0;
      j_seed       <= '0;
      j_wbuf       <= '0;
      jr_valid     <= 1'b0;
      jr_write     <= 1'b0;
      jr_bg        <= '0;
      jr_ba        <= '0;
      jr_row       <= '0;
      jr_col       <= '0;
      jr_data      <= '0;
    end else begin
      req_meta <= req_t;
      req_sync <= req_meta;
      q_bcnt   <= q_bcnt + 1'b1;
      q_gray   <= q_bcnt ^ (q_bcnt >> 1);
      if (job) begin
        if (wr_phase) q_wrcyc <= q_wrcyc + 1'b1;
        else q_rdcyc <= q_rdcyc + 1'b1;
      end
      if (port_pop) begin
        if (port_write) q_portwr <= q_portwr + 1'b1;
        else q_portrd <= q_portrd + 1'b1;
      end
      if (jr_valid && c_req_ready) jr_valid <= 1'b0;  // taken

      case (js)
        JS_IDLE: begin
          if (req_sync != req_seen && q_ready) begin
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
            js           <= JS_START;
          end
        end

        JS_START: begin
          // From the j_* copies only (p_* cross from the core clock)
          job <= 1'b1;
          wr_phase <= (j_cmd != CMD_RD) && (j_cmd != CMD_TEST_RD);
          idx <= j_start;
          ridx <= j_start;
          left <= (j_cmd == CMD_WR || j_cmd == CMD_RD) ? 32'd1 : j_count;
          rleft    <= ((j_cmd != CMD_RD) && (j_cmd != CMD_TEST_RD)) ? 32'd0
                    : (j_cmd == CMD_RD) ? 32'd1 : j_count;
          js <= JS_RUN;
        end

        JS_RUN: begin
          if (left != 0) begin
            if (!jr_valid || c_req_ready) begin
              jr_valid <= 1'b1;
              jr_write <= wr_phase;
              if (j_cmd == CMD_WR || j_cmd == CMD_RD) begin
                jr_col  <= j_addr[6:0];
                jr_bg   <= j_addr[8:7];
                jr_ba   <= j_addr[10:9];
                jr_row  <= j_addr[27:11];
                jr_data <= j_wbuf;
              end else begin
                jr_bg   <= idx[1:0];
                jr_col  <= idx[8:2];
                jr_ba   <= idx[10:9];
                jr_row  <= {1'b0, idx[26:11]};
                jr_data <= pat_burst(idx, j_seed);
              end
              idx  <= idx + 1'b1;
              left <= left - 1'b1;
            end
          end else if (!jr_valid) js <= JS_DRAIN;
        end

        JS_DRAIN: begin
          // Everything requested; wait for the data out / back
          if (!jr_valid && c_idle && rleft == 0 && !c_rsp_valid) begin
            if (wr_phase && j_cmd == CMD_TEST) begin
              wr_phase <= 1'b0;
              idx      <= j_start;
              ridx     <= j_start;
              left     <= j_count;
              rleft    <= j_count;
              js       <= JS_RUN;
            end else begin
              job      <= 1'b0;
              q_done_t <= req_seen;
              js       <= JS_IDLE;
            end
          end
        end

        default: js <= JS_IDLE;
      endcase

      // Read data of the job: BAR read buffer or pattern check
      if (job_rsp) begin
        rleft <= rleft - 1'b1;
        if (c_rsp_timeout) q_rd_timeout <= 1'b1;
        if (j_cmd == CMD_RD) q_rbuf <= rsp_data;
        else begin
          ridx <= ridx + 1'b1;
          if (rsp_data != chk_exp) begin
            if (q_errcnt == 0) begin
              q_erridx <= ridx;
              q_rbuf   <= rsp_data;
              q_ebuf   <= chk_exp;
            end
            if (q_errcnt != 32'hFFFF_FFFF) q_errcnt <= q_errcnt + 1'b1;
          end
        end
      end
    end
  end

  assign afi_cal_req = 1'b0;
  assign afi_cke     = 4'hF;
  assign afi_rst_n   = 4'hF;

endmodule
