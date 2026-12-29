//-----------------------------------------------------------------------------
// dma_engine_burst.sv - DMA controller with burst support
//
// AXI data width DW (64..1024) for the local and host ports; see "Wide
// AXI beats" below. Chunks are counted in QWs (8 B) for any DW.
//
// Moves `length` bytes (byte-exact; up to 4 KB for the local RAM, any
// length for DDR4) between host memory and local memory in chunks of up to burst_len beats (8 B each, default 64 =
// 512 B). Each chunk is one host request (one MRd / MWr TLP of up to 512 B)
// and one local AXI burst. A chunk never crosses a 4 KB host address
// boundary (PCIe 6.0 2.2.7); with ctrl.align64 a chunk that starts inside a
// 64 B block ends on the block boundary, so later chunks cover whole lines.
// Partial first/last beats use AXI write strobes (bytes outside the range
// are not written). host_addr and local_addr must have the same byte offset
// within 8 bytes (addr[2:0]); otherwise the transfer is refused with
// status.error (and completes as an error, see below).
//
// Register Map (AXI slave):
//   0x00: ctrl       - [0]=start, [1]=dir (0=H2C, 1=C2H), [2]=irq_en,
//                      [3]=wb_en (completion write-back), [4]=align64
//   0x08: status     - [0]=busy, [1]=done, [2]=error (last start refused:
//                      host_addr[2:0] != local_addr[2:0])
//   0x10: host_addr  - 64-bit host memory address
//   0x18: local_addr - 34-bit local address: < 4 KB local RAM, bit 33 set:
//                      DDR4 (8 GB, local 0x2_0000_0000, docs/4-ddr4/spec.md)
//   0x20: length     - bytes to transfer
//   0x28: burst_len  - chunk size in QWs of 8 B (1-64, default 64 = 512 B),
//                      independent of the AXI width DW
//   0x30: wb_addr    - 64-bit host address of the completion record
//   0x38: wb_seq     - completed transfers (read-only, wraps)
//
// Completion: when a transfer's data is done and wb_en is set, an 8-byte
// record {seq[31:0], 29'b0, error, dir, 1'b1} (seq = wb_seq after this
// transfer)
// is written to wb_addr through the host write port, i.e. behind the C2H
// data MWrs (posted ordering). status.done and the MSI-X request (irq_en)
// follow the record. busy stays set until the record is handed to the
// bridge. With wb_en clear, done/irq timing is as before.
//-----------------------------------------------------------------------------
module dma_engine
  import rtile_pkg::*;
#(
    parameter int DEFAULT_BURST_LEN = 64,  // 64 QWs = 512 bytes = one TLP
    parameter int DW = 64,  // data width of the local and host AXI ports
    parameter int MAX_RD = 1  // H2C host reads in flight (as the bridge)
) (
    input logic clk,
    input logic rst_n,

    // AXI Slave - config registers (unchanged interface)
    input  logic [31:0] s_axi_awaddr,
    input  logic        s_axi_awvalid,
    output logic        s_axi_awready,
    input  logic [63:0] s_axi_wdata,
    input  logic [ 7:0] s_axi_wstrb,
    input  logic        s_axi_wvalid,
    output logic        s_axi_wready,
    output logic [ 1:0] s_axi_bresp,
    output logic        s_axi_bvalid,
    input  logic        s_axi_bready,
    input  logic [31:0] s_axi_araddr,
    input  logic        s_axi_arvalid,
    output logic        s_axi_arready,
    output logic [63:0] s_axi_rdata,
    output logic [ 1:0] s_axi_rresp,
    output logic        s_axi_rvalid,
    input  logic        s_axi_rready,

    // AXI4 Master - local RAM (with burst support)
    output logic [    33:0] m_local_awaddr,
    output logic [     7:0] m_local_awlen,
    output logic [     2:0] m_local_awsize,
    output logic [     1:0] m_local_awburst,
    output logic            m_local_awvalid,
    input  logic            m_local_awready,
    output logic [  DW-1:0] m_local_wdata,
    output logic [DW/8-1:0] m_local_wstrb,
    output logic            m_local_wlast,
    output logic            m_local_wvalid,
    input  logic            m_local_wready,
    input  logic [     1:0] m_local_bresp,
    input  logic            m_local_bvalid,
    output logic            m_local_bready,
    output logic [    33:0] m_local_araddr,
    output logic [     7:0] m_local_arlen,
    output logic [     2:0] m_local_arsize,
    output logic [     1:0] m_local_arburst,
    output logic            m_local_arvalid,
    input  logic            m_local_arready,
    input  logic [  DW-1:0] m_local_rdata,
    input  logic [     1:0] m_local_rresp,
    input  logic            m_local_rlast,
    input  logic            m_local_rvalid,
    output logic            m_local_rready,

    // AXI4 Master - host memory (with burst support)
    output logic [    63:0] m_host_awaddr,
    output logic [     7:0] m_host_awlen,
    output logic [     6:0] m_host_awuser,   // QWs of the write (exact length)
    output logic [     2:0] m_host_awsize,
    output logic [     1:0] m_host_awburst,
    output logic            m_host_awvalid,
    input  logic            m_host_awready,
    output logic [  DW-1:0] m_host_wdata,
    output logic [DW/8-1:0] m_host_wstrb,
    output logic            m_host_wlast,
    output logic            m_host_wvalid,
    input  logic            m_host_wready,
    input  logic [     1:0] m_host_bresp,
    input  logic            m_host_bvalid,
    output logic            m_host_bready,
    output logic [    63:0] m_host_araddr,
    output logic [     7:0] m_host_arlen,
    output logic [     6:0] m_host_aruser,   // QWs of the read (exact length)
    output logic [     2:0] m_host_arsize,
    output logic [     1:0] m_host_arburst,
    output logic            m_host_arvalid,
    input  logic            m_host_arready,
    input  logic [  DW-1:0] m_host_rdata,
    input  logic [     1:0] m_host_rresp,
    input  logic            m_host_rlast,
    input  logic            m_host_rvalid,
    output logic            m_host_rready,

    // Interrupt request
    output logic irq_req,

    // H2C state for the debug registers (pcie_status 0x038)
    output logic [63:0] h2c_dbg,

    // DDR4 port (ddr_axi): lines to request, none allowed (perf counter)
    input logic ddr_line_wait
);

  //=========================================================================
  // Config Registers
  //=========================================================================
  logic [31:0] ctrl_reg, status_reg;
  logic [63:0] host_addr;
  logic [33:0] local_addr;
  logic [31:0] length_reg;
  logic [7:0]  burst_len_reg;  // Configurable burst length
  logic [63:0] wb_addr;  // Completion record address
  logic [31:0] wb_seq;  // Completed transfers

  wire start = ctrl_reg[0];
  wire dir = ctrl_reg[1];     // 0=H2C, 1=C2H
  wire irq_en = ctrl_reg[2];
  wire wb_en = ctrl_reg[3];
  wire align64 = ctrl_reg[4];

  // Refused start: host and local byte offsets differ (no byte shifter)
  wire misaligned = host_addr[2:0] != local_addr[2:0];
  wire go = start && (length_reg != 0) && !busy;
  logic err_done;  // refused start: completes as an error (pulse)
  logic err_latch;  // status.error

  // Engine status
  logic h2c_busy, h2c_done;
  logic c2h_busy, c2h_done;
  wire eng_done = h2c_done | c2h_done | err_done;  // data moved / refused (pulse)

  // Completion write-back state (see header)
  typedef enum logic [1:0] {
    CPL_IDLE,
    CPL_AW,
    CPL_W,
    CPL_B
  } cpl_state_e;
  cpl_state_e cpl_state;
  logic       cpl_wb_done;  // record handed to the bridge (pulse)

  wire        busy = h2c_busy | c2h_busy | (cpl_state != CPL_IDLE);
  // Transfer complete: data, plus the record when wb_en is set
  wire        done = (eng_done && !wb_en) || cpl_wb_done;

  // Latch done status
  logic       done_latch;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      done_latch <= 0;
    end else begin
      if (done && !done_latch) done_latch <= 1;
      else if (s_axi_arvalid && s_axi_arready && s_axi_araddr[7:0] == 8'h08) done_latch <= 0;
    end
  end

  always_comb begin
    status_reg = {29'b0, err_latch, done_latch, busy};
  end

  // Register write
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ctrl_reg <= 0;
      host_addr <= 0;
      local_addr <= 0;
      length_reg <= 0;
      burst_len_reg <= 8'(DEFAULT_BURST_LEN);
      wb_addr <= 0;
      s_axi_awready <= 1;
      s_axi_wready <= 1;
      s_axi_bvalid <= 0;
      s_axi_bresp <= AXI_OKAY;
    end else begin
      if (start && !busy) ctrl_reg[0] <= 0;

      if (s_axi_awvalid && s_axi_wvalid && s_axi_awready) begin
        case (s_axi_awaddr[7:0])
          8'(bar0_regs_pkg::DMA_CTRL): ctrl_reg <= s_axi_wdata[31:0];
          8'(bar0_regs_pkg::DMA_HOST_ADDR): host_addr <= s_axi_wdata;
          8'(bar0_regs_pkg::DMA_LOCAL_ADDR): local_addr <= s_axi_wdata[33:0];
          8'(bar0_regs_pkg::DMA_LENGTH): length_reg <= s_axi_wdata[31:0];
          8'(bar0_regs_pkg::DMA_BURST_LEN):
          burst_len_reg <= (s_axi_wdata[7:0] == 0) ? 8'd1 :
                                            (s_axi_wdata[7:0] > 64) ? 8'd64 : s_axi_wdata[7:0];
          8'(bar0_regs_pkg::DMA_WB_ADDR): wb_addr <= s_axi_wdata;
          default: ;
        endcase
        s_axi_awready <= 0;
        s_axi_wready  <= 0;
        s_axi_bvalid  <= 1;
      end

      if (s_axi_bvalid && s_axi_bready) begin
        s_axi_bvalid  <= 0;
        s_axi_awready <= 1;
        s_axi_wready  <= 1;
      end
    end
  end

  // Register read
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      s_axi_arready <= 1;
      s_axi_rvalid  <= 0;
      s_axi_rresp   <= AXI_OKAY;
      s_axi_rdata   <= 0;
    end else begin
      if (s_axi_arvalid && s_axi_arready) begin
        case (s_axi_araddr[7:0])
          8'(bar0_regs_pkg::DMA_CTRL): s_axi_rdata <= {32'b0, ctrl_reg};
          8'(bar0_regs_pkg::DMA_STATUS): s_axi_rdata <= {32'b0, status_reg};
          8'(bar0_regs_pkg::DMA_HOST_ADDR): s_axi_rdata <= host_addr;
          8'(bar0_regs_pkg::DMA_LOCAL_ADDR): s_axi_rdata <= {30'b0, local_addr};
          8'(bar0_regs_pkg::DMA_LENGTH): s_axi_rdata <= {32'b0, length_reg};
          8'(bar0_regs_pkg::DMA_BURST_LEN): s_axi_rdata <= {56'b0, burst_len_reg};
          8'(bar0_regs_pkg::DMA_WB_ADDR): s_axi_rdata <= wb_addr;
          8'(bar0_regs_pkg::DMA_WB_SEQ): s_axi_rdata <= {32'b0, wb_seq};
          8'(bar0_regs_pkg::DMA_PERF_BUSY): s_axi_rdata <= 64'(perf[0]);
          8'(bar0_regs_pkg::DMA_PERF_SRC_WAIT): s_axi_rdata <= 64'(perf[1]);
          8'(bar0_regs_pkg::DMA_PERF_SRC_HELD): s_axi_rdata <= 64'(perf[2]);
          8'(bar0_regs_pkg::DMA_PERF_DST_W): s_axi_rdata <= 64'(perf[3]);
          8'(bar0_regs_pkg::DMA_PERF_DST_AW): s_axi_rdata <= 64'(perf[4]);
          8'(bar0_regs_pkg::DMA_PERF_RD_LIMIT): s_axi_rdata <= 64'(perf[5]);
          8'(bar0_regs_pkg::DMA_PERF_DDR_LINES): s_axi_rdata <= 64'(perf[6]);
          default: s_axi_rdata <= 64'hDEAD_DEAD;
        endcase
        s_axi_arready <= 0;
        s_axi_rvalid  <= 1;
      end

      if (s_axi_rvalid && s_axi_rready) begin
        s_axi_rvalid  <= 0;
        s_axi_arready <= 1;
      end
    end
  end

  //=========================================================================
  // Performance counters (registers 0x40-0x70, v8): cycles of the last
  // transfer, cleared by go, counted while an engine runs. The conditions
  // are registered first, so the counters stay off the handshake paths.
  // Source / destination by direction: H2C host R -> local W, C2H local R
  // -> host W (the completion record runs after the engine, not counted).
  //=========================================================================
  logic h2c_rd_limit, c2h_rd_limit;
  logic run_c2h;  // direction of the transfer being counted
  logic [6:0] pc;  // registered conditions, perf[] order
  logic [47:0] perf[7];
  wire eng_busy = h2c_busy | c2h_busy;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      run_c2h <= 1'b0;
      pc <= '0;
      for (int i = 0; i < 7; i++) perf[i] <= '0;
    end else begin
      if (go) run_c2h <= dir;
      pc[0] <= eng_busy;
      pc[1] <= eng_busy && (run_c2h ? m_local_rready && !m_local_rvalid :
                                      m_host_rready && !m_host_rvalid);
      pc[2] <= eng_busy && (run_c2h ? m_local_rvalid && !m_local_rready :
                                      m_host_rvalid && !m_host_rready);
      pc[3] <= eng_busy && (run_c2h ? m_host_wvalid && !m_host_wready :
                                      m_local_wvalid && !m_local_wready);
      pc[4] <= eng_busy && (run_c2h ? m_host_awvalid && !m_host_awready :
                                      m_local_awvalid && !m_local_awready);
      pc[5] <= eng_busy && (run_c2h ? c2h_rd_limit : h2c_rd_limit);
      pc[6] <= eng_busy && ddr_line_wait;
      for (int i = 0; i < 7; i++)
      if (go) perf[i] <= '0;
      else perf[i] <= perf[i] + 48'(pc[i]);
    end
  end

  // Refused start (see header): one-cycle completion with error set
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      err_done  <= 1'b0;
      err_latch <= 1'b0;
    end else begin
      err_done <= go && misaligned;
      if (go) err_latch <= misaligned;
    end
  end

  //=========================================================================
  // Completion write-back: one 8-byte AXI write on the host port after the
  // data. Same AW-then-W sequence as dma_c2h (the bridge registers AW first).
  //=========================================================================
  logic [63:0] wb_awaddr, wb_wdata;
  logic wb_awvalid, wb_wvalid, wb_bready;
  // The record is one QW: replicated on all lanes, strobes on its lane
  localparam int Q = DW / 64;
  wire [5:0] wb_lane = 6'((wb_awaddr >> 3) & (64'(Q) - 64'd1));
  wire [DW/8-1:0] wb_strb = (DW / 8)'(8'hFF) << (wb_lane * 8);

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      cpl_state   <= CPL_IDLE;
      cpl_wb_done <= 1'b0;
      wb_awaddr   <= 0;
      wb_wdata    <= 0;
      wb_awvalid  <= 1'b0;
      wb_wvalid   <= 1'b0;
      wb_bready   <= 1'b0;
      wb_seq      <= 0;
    end else begin
      cpl_wb_done <= 1'b0;
      // Count at data completion, when the record value is fixed, so wb_seq
      // is never behind a record the host can already see
      if (eng_done) wb_seq <= wb_seq + 1;

      case (cpl_state)
        CPL_IDLE: begin
          if (eng_done && wb_en) begin
            wb_awaddr  <= wb_addr;
            wb_wdata   <= {wb_seq + 32'd1, 29'b0, err_latch, dir, 1'b1};
            wb_awvalid <= 1'b1;
            cpl_state  <= CPL_AW;
          end
        end
        CPL_AW: begin
          if (m_host_awready) begin
            wb_awvalid <= 1'b0;
            wb_wvalid  <= 1'b1;
            cpl_state  <= CPL_W;
          end
        end
        CPL_W: begin
          if (m_host_wready) begin
            wb_wvalid <= 1'b0;
            wb_bready <= 1'b1;
            cpl_state <= CPL_B;
          end
        end
        CPL_B: begin
          if (m_host_bvalid) begin
            wb_bready   <= 1'b0;
            cpl_wb_done <= 1'b1;
            cpl_state   <= CPL_IDLE;
          end
        end
        default: cpl_state <= CPL_IDLE;
      endcase
    end
  end

  // Host write port: C2H engine, or the record write while it is in flight
  // (the engines are idle then: busy blocks a new start)
  logic [63:0] c2h_awaddr;
  logic [DW-1:0] c2h_wdata;
  logic [7:0] c2h_awlen;
  logic [6:0] c2h_awuser;
  logic [DW/8-1:0] c2h_wstrb;
  logic [2:0] c2h_awsize;
  logic [1:0] c2h_awburst;
  logic c2h_awvalid, c2h_wlast, c2h_wvalid, c2h_bready;
  wire wb_sel = (cpl_state != CPL_IDLE);

  assign m_host_awaddr  = wb_sel ? wb_awaddr : c2h_awaddr;
  assign m_host_awlen   = wb_sel ? 8'd0 : c2h_awlen;
  assign m_host_awuser  = wb_sel ? 7'd1 : c2h_awuser;
  assign m_host_awsize  = c2h_awsize;  // DW/8 bytes per beat, also for the record
  assign m_host_awburst = wb_sel ? 2'b01 : c2h_awburst;
  assign m_host_awvalid = wb_sel ? wb_awvalid : c2h_awvalid;
  assign m_host_wdata   = wb_sel ? {Q{wb_wdata}} : c2h_wdata;
  assign m_host_wstrb   = wb_sel ? wb_strb : c2h_wstrb;
  assign m_host_wlast   = wb_sel ? 1'b1 : c2h_wlast;
  assign m_host_wvalid  = wb_sel ? wb_wvalid : c2h_wvalid;
  assign m_host_bready  = wb_sel ? wb_bready : c2h_bready;

  //=========================================================================
  // Interrupt Request
  //=========================================================================
  logic done_r;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      irq_req <= 0;
      done_r  <= 0;
    end else begin
      done_r  <= done;
      irq_req <= done && !done_r && irq_en;
    end
  end

  //=========================================================================
  // H2C Engine with Burst Support
  //=========================================================================
  dma_h2c #(
      .DW(DW),
      .MAX_RD(MAX_RD)
  ) u_h2c (
      .clk,
      .rst_n,
      .start(go && !dir && !misaligned),
      .host_addr,
      .local_addr,
      .length(length_reg),
      .burst_len(burst_len_reg),
      .align64,
      .busy(h2c_busy),
      .done(h2c_done),
      // Host read (AXI4)
      .m_host_araddr,
      .m_host_arlen,
      .m_host_aruser,
      .m_host_arsize,
      .m_host_arburst,
      .m_host_arvalid,
      .m_host_arready,
      .m_host_rdata,
      .m_host_rresp,
      .m_host_rlast,
      .m_host_rvalid,
      .m_host_rready,
      // Local write (AXI4)
      .m_local_awaddr,
      .m_local_awlen,
      .m_local_awsize,
      .m_local_awburst,
      .m_local_awvalid,
      .m_local_awready,
      .m_local_wdata,
      .m_local_wstrb,
      .m_local_wlast,
      .m_local_wvalid,
      .m_local_wready,
      .m_local_bresp,
      .m_local_bvalid,
      .m_local_bready,
      .dbg(h2c_dbg),
      .rd_limit(h2c_rd_limit)
  );

  //=========================================================================
  // C2H Engine with Burst Support
  //=========================================================================
  dma_c2h #(
      .DW(DW)
  ) u_c2h (
      .clk,
      .rst_n,
      .start(go && dir && !misaligned),
      .host_addr,
      .local_addr,
      .length(length_reg),
      .burst_len(burst_len_reg),
      .align64,
      .busy(c2h_busy),
      .done(c2h_done),
      // Local read (AXI4)
      .m_local_araddr,
      .m_local_arlen,
      .m_local_arsize,
      .m_local_arburst,
      .m_local_arvalid,
      .m_local_arready,
      .m_local_rdata,
      .m_local_rresp,
      .m_local_rlast,
      .m_local_rvalid,
      .m_local_rready,
      // Host write (AXI4), muxed with the completion write-back
      .m_host_awaddr(c2h_awaddr),
      .m_host_awlen(c2h_awlen),
      .m_host_awuser(c2h_awuser),
      .m_host_awsize(c2h_awsize),
      .m_host_awburst(c2h_awburst),
      .m_host_awvalid(c2h_awvalid),
      .m_host_awready(m_host_awready && !wb_sel),
      .m_host_wdata(c2h_wdata),
      .m_host_wstrb(c2h_wstrb),
      .m_host_wlast(c2h_wlast),
      .m_host_wvalid(c2h_wvalid),
      .m_host_wready(m_host_wready && !wb_sel),
      .m_host_bresp,
      .m_host_bvalid(m_host_bvalid && !wb_sel),
      .m_host_bready(c2h_bready),
      .rd_limit(c2h_rd_limit)
  );

endmodule

//=============================================================================
// Chunk planning shared by both engines
//
// beats_total = (addr[2:0] + length + 7) / 8 (8-byte beats from the 8-byte
// aligned start); first beat strobe 0xFF << addr[2:0]; last beat strobe
// covers bytes up to (addr[2:0] + length - 1) mod 8.
// chunk = min(burst_len, beats left, beats to the next 4 KB host boundary,
//             align64 && not 64 B aligned ? beats to the next 64 B boundary)
//=============================================================================
// Two halves, registered separately by the engines and combined one cycle
// later (timing): lim_len = min(burst_len, QWs left), lim_addr = min(QWs to
// the next 4 KB boundary, align64 ? QWs to the next 64 B boundary : 64).
// chunk = min(lim_len, lim_addr).
module dma_chunk (
    input  logic [63:0] cur_host,    // 8-byte aligned
    input  logic [29:0] beats_left,
    input  logic [ 7:0] burst_len,   // 1..64
    input  logic        align64,
    output logic [ 6:0] lim_len,     // 1..64
    output logic [ 6:0] lim_addr     // 1..64
);
  logic [9:0] to4k;  // QWs to the next 4 KB boundary (1..512)
  logic [3:0] to64;  // QWs to the next 64 B boundary (1..8)
  always_comb begin
    to4k = 10'd512 - {1'b0, cur_host[11:3]};
    to64 = 4'd8 - {1'b0, cur_host[5:3]};
    lim_len = (burst_len > 8'd64) ? 7'd64 : (burst_len == 8'd0) ? 7'd1 : burst_len[6:0];
    if (beats_left < 30'(lim_len)) lim_len = beats_left[6:0];
    lim_addr = (to4k < 10'd64) ? to4k[6:0] : 7'd64;
    if (align64 && cur_host[5:3] != 3'd0 && 7'(to64) < lim_addr) lim_addr = 7'(to64);
  end
endmodule


//=============================================================================
// Wide AXI beats (DW bits, Q = DW / 64 QWs per beat)
//
// A chunk is n QWs (1..64) at host QW address H and local QW address L
// (H and L may sit in different lanes of a beat). Each side's burst starts
// at its own address: lane j of beat k holds chunk QW p = k*Q + j - off,
// off = (QW address) mod Q of that side. C2H keeps the chunk in a
// 64-entry QW buffer indexed by p (H2C streams since v8, MAS 3.2.4):
//   scatter (AXI R beats -> buffer): entry p takes lane (p + off) mod Q of
//     beat (p + off) / Q, a fixed lane per entry for the whole burst
//   gather (buffer -> AXI W beats): lane j of beat k reads entry
//     gp[j] = k*Q + j - off; lanes outside 0 .. n-1 get strobe 0
// Storage is source-aligned (bank = lane of the source beat, row = beat),
// so the scatter writes whole rows. The gather reads one row per bank
// (brow) and rotates banks to destination lanes (rsel), both set once per
// burst; gp gives the chunk QW of each lane for the strobes (timing).
// With DW = 64 (Q = 1) this is the v5 behaviour (off = 0, one QW a beat).
// The exact QW count of each host request goes to the bridge on *user.
//=============================================================================

//=============================================================================
// H2C Engine: Host → FPGA
// A read issuer sends one host read burst (one MRd) per chunk, up to MAX_RD
// ahead; the write side takes the chunks in order, sends each one's local
// write request at once and turns its R beats into W beats as they arrive
// (v8 streaming), strobes on the transfer's first and last QW.
//=============================================================================
module dma_h2c
  import rtile_pkg::*;
#(
    parameter int DW     = 64,
    parameter int MAX_RD = 1    // host reads issued ahead (bridge read slots)
) (
    input logic clk,
    input logic rst_n,

    input  logic        start,
    input  logic [63:0] host_addr,
    input  logic [33:0] local_addr,
    input  logic [31:0] length,      // bytes
    input  logic [ 7:0] burst_len,   // QWs per chunk (1-64)
    input  logic        align64,
    output logic        busy,
    output logic        done,

    // AXI4 Master - read from host
    output logic [  63:0] m_host_araddr,
    output logic [   7:0] m_host_arlen,
    output logic [   6:0] m_host_aruser,   // QWs requested (exact length)
    output logic [   2:0] m_host_arsize,
    output logic [   1:0] m_host_arburst,
    output logic          m_host_arvalid,
    input  logic          m_host_arready,
    input  logic [DW-1:0] m_host_rdata,
    input  logic [   1:0] m_host_rresp,
    input  logic          m_host_rlast,
    input  logic          m_host_rvalid,
    output logic          m_host_rready,

    // AXI4 Master - write to local
    output logic [    33:0] m_local_awaddr,
    output logic [     7:0] m_local_awlen,
    output logic [     2:0] m_local_awsize,
    output logic [     1:0] m_local_awburst,
    output logic            m_local_awvalid,
    input  logic            m_local_awready,
    output logic [  DW-1:0] m_local_wdata,
    output logic [DW/8-1:0] m_local_wstrb,
    output logic            m_local_wlast,
    output logic            m_local_wvalid,
    input  logic            m_local_wready,
    input  logic [     1:0] m_local_bresp,
    input  logic            m_local_bvalid,
    output logic            m_local_bready,

    // State for the debug registers (pcie_status 0x038)
    output logic [63:0] dbg,
    // a chunk is ready but the reads in flight are at MAX_RD (perf counter)
    output logic        rd_limit
);

  localparam int Q = DW / 64;
  localparam int LQ = $clog2(Q);  // 0 for Q = 1

  initial begin
    if (DW < 64 || DW > 1024 || (DW & (DW - 1)) != 0) $error("dma_h2c: DW must be 64..1024");
    if (MAX_RD < 1 || MAX_RD > 64 || (MAX_RD & (MAX_RD - 1)) != 0)
      $error("dma_h2c: MAX_RD must be a power of 2, 1..64");
  end

  // Lane of a QW address and beats - 1 of a burst of n QWs starting there
  localparam int LQS = (LQ > 0) ? LQ : 1;  // width of a lane index
  function automatic logic [5:0] lane_of(input logic [63:0] a);
    return 6'((a >> 3) & (64'(Q) - 64'd1));
  endfunction
  function automatic logic [7:0] nbeats_m1(input logic [5:0] off, input logic [6:0] n);
    return 8'(((9'(off) + 9'(n) + 9'(Q - 1)) >> LQ) - 9'd1);
  endfunction

  // Transfer geometry from the start registers
  wire [32:0] span = {30'b0, host_addr[2:0]} + {1'b0, length} + 33'd7;
  wire [ 2:0] end_off = 3'(host_addr[2:0] + length[2:0]);  // (off + len) mod 8

  // Write-side state (declared first: the issuer waits for DONE_STATE)
  typedef enum logic [3:0] {
    IDLE,
    RUN,
    DONE_STATE
  } state_e;

  state_e state;

  //===========================================================================
  // Read issuer: plans the chunks (dma_chunk limits) and sends one host read
  // per chunk, up to MAX_RD ahead of the write side. Each chunk goes into
  // the chunk FIFO {QWs, host lane, host beats - 1, last}; the bridge returns
  // the read data in request order, so the write side takes the chunks in
  // the same order.
  //===========================================================================
  typedef enum logic [2:0] {
    I_IDLE,
    I_CALC_BURST,
    I_CALC_MIN,
    I_CALC_BEATS,
    I_ADDR,
    I_WAIT
  } istate_e;
  istate_e istate;
  logic [63:0] rd_host;  // 8-byte aligned
  logic [29:0] rd_left;  // QWs not yet requested
  logic [6:0] lim_len, lim_addr, lim_len_r, lim_addr_r;
  logic [6:0] i_chunk;
  logic [5:0] i_off;
  localparam int LMR = (MAX_RD > 1) ? $clog2(MAX_RD) : 1;
  logic [LMR:0] inflight;  // reads issued whose data is not all received

  dma_chunk u_chunk (
      .cur_host  (rd_host),
      .beats_left(rd_left),
      .burst_len,
      .align64,
      .lim_len,
      .lim_addr
  );

  // Chunk FIFO (registers, depth MAX_RD; not a RAM: on 0x40 the inferred
  // RAM's output register drove the whole write-side plan, -0.313 ns)
  localparam int CW = 7 + 6 + 8 + 1;
  (* ramstyle = "logic" *) logic [CW-1:0] cf[MAX_RD];
  logic [LMR:0] cf_wp, cf_rp;
  wire cf_empty = cf_wp == cf_rp;
  wire [LMR-1:0] cf_wi = cf_wp[LMR-1:0] & LMR'(MAX_RD - 1);
  wire [LMR-1:0] cf_ri = cf_rp[LMR-1:0] & LMR'(MAX_RD - 1);
  wire ar_fire = m_host_arvalid && m_host_arready;
  logic cf_pop;  // write side takes the head chunk
  logic rd_chunk_done;  // write side has received all R beats of a chunk

  assign m_host_arsize   = 3'(LQ + 3);  // DW/8 bytes per beat
  assign m_host_arburst  = 2'b01;  // INCR
  assign m_local_awsize  = 3'(LQ + 3);
  assign m_local_awburst = 2'b01;

  always_ff @(posedge clk) begin
    if (istate == I_ADDR && ar_fire)
      cf[cf_wi] <= {i_chunk, i_off, m_host_arlen, rd_left == 30'(i_chunk)};
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      istate <= I_IDLE;
      rd_host <= 0;
      rd_left <= 0;
      lim_len_r <= 0;
      lim_addr_r <= 0;
      i_chunk <= 0;
      i_off <= 0;
      inflight <= 0;
      cf_wp <= 0;
      m_host_araddr <= 0;
      m_host_arlen <= 0;
      m_host_aruser <= 0;
      m_host_arvalid <= 0;
    end else begin
      inflight <= inflight + (LMR + 1)'(istate == I_ADDR && ar_fire) - (LMR + 1)'(rd_chunk_done);
      case (istate)
        I_IDLE: begin
          if (start && length > 0) begin
            rd_host <= {host_addr[63:3], 3'b0};
            rd_left <= span[32:3];
            istate  <= I_CALC_BURST;
          end
        end
        I_CALC_BURST: begin
          lim_len_r <= lim_len;
          lim_addr_r <= lim_addr;
          istate <= I_CALC_MIN;
        end
        I_CALC_MIN: begin
          i_chunk <= (lim_len_r < lim_addr_r) ? lim_len_r : lim_addr_r;
          i_off   <= lane_of(rd_host);
          istate  <= I_CALC_BEATS;
        end
        I_CALC_BEATS: begin
          // Room for one more read (data not yet received by the write side)
          if (inflight < (LMR + 1)'(MAX_RD)) begin
            m_host_araddr  <= rd_host;
            m_host_arlen   <= nbeats_m1(i_off, i_chunk);
            m_host_aruser  <= i_chunk;
            m_host_arvalid <= 1;
            istate         <= I_ADDR;
          end
        end
        I_ADDR: begin
          if (ar_fire) begin
            m_host_arvalid <= 0;
            cf_wp <= cf_wp + 1'b1;
            rd_host <= rd_host + {54'b0, i_chunk, 3'b000};
            rd_left <= rd_left - 30'(i_chunk);
            istate <= (rd_left == 30'(i_chunk)) ? I_WAIT : I_CALC_BURST;
          end
        end
        I_WAIT: begin
          // All reads issued; back to idle with the write side
          if (state == DONE_STATE) istate <= I_IDLE;
        end
        default: istate <= I_IDLE;
      endcase
    end
  end

  //===========================================================================
  // Write side (v8): streaming, no chunk buffer.
  // The planner takes the chunks from the FIFO in the order the reads were
  // issued, sends each chunk's local AW at once and hands a descriptor to
  // the streamer (2-entry queue). The streamer turns every R beat into a W
  // beat: with the lane shift d = host lane - local lane, local beat w lane
  // j holds host position w*Q + j + d, i.e. lane (j + e) mod Q of the beat
  // just received (B) or of the one before it (A), e = d for d > 0 (the W
  // beat lags one R beat) and e = d + Q otherwise. A chunk ends with at
  // most one extra W beat (tail, B = 0). B responses are counted, not
  // waited for (docs/3-dma-engine/mas.md 3.2.4).
  //===========================================================================
  localparam int WQD = 4;  // W queue depth (shift register: head = register)
  typedef struct packed {
    logic [6:0] chunk;  // QWs
    logic [5:0] off_l;  // local lane of the first QW
    logic [7:0] nb_h;  // host beats - 1
    logic [7:0] nb_l;  // local beats - 1
    logic last;  // last chunk of the transfer
    logic first;  // first chunk of the transfer
    logic lag;  // d > 0: W beat w follows R beat w + 1
    logic tail;  // one W beat after the last R beat
    logic [Q-1:0] selb;  // lane j takes the newest beat (B), else A
    logic [Q-1:0][LQS-1:0] idx;  // lane of A / B for lane j
  } desc_t;

  // Planner
  typedef enum logic [2:0] {
    P_IDLE,
    P_POP,
    P_PLAN,
    P_AW,
    P_END
  } pstate_e;
  pstate_e pstate;
  logic [33:0] cur_local;  // 8-byte aligned
  logic [7:0] first_strb, last_strb;
  logic p_first;  // the next chunk is the first of the transfer
  logic [6:0] p_chunk;
  logic [5:0] p_off_h, p_off_l;
  logic [7:0] p_nb_h;
  logic p_last;
  logic [LMR+1:0] bcnt;  // local writes whose B is outstanding

  // Descriptor queue (registers, 2 entries)
  desc_t df[2];
  logic df_wp, df_rp;
  logic [1:0] df_cnt;
  logic df_push;  // planner pushes in P_PLAN
  desc_t df_in;

  // Streamer
  desc_t s;  // current chunk
  logic s_act;  // a chunk is being streamed
  logic s_tail;  // its R beats are in, the tail beat is still to be written
  logic [7:0] rcnt, wcnt;  // R beats received, W beats produced
  logic [DW-1:0] a_beat;  // previous R beat
  logic signed [9:0] gp[Q];  // chunk QW of lane j in the next W beat

  // W queue
  logic [DW-1:0] wq_d[WQD];
  logic [DW/8-1:0] wq_s[WQD];
  logic wq_l[WQD];
  logic [2:0] wq_cnt;
  logic wq_v;  // wq_cnt != 0, a register (wvalid)
  logic r_lastb;  // the next R beat is the chunk's last: rcnt == s.nb_h
  wire wfire = m_local_wvalid && m_local_wready;

  assign busy = state == RUN;
  assign done = state == DONE_STATE;
  assign cf_pop = pstate == P_POP && !cf_empty && df_cnt < 2'd2;

  // R: taken while a chunk streams and the W queue has room for its beat
  // (registers only: rready reaches the bridge's R fetch). r_lastb is a
  // register, so rvalid reaches s_load through one AND (timing: 0x56 failed
  // by 0.030 ns from the bridge's r_out_v through the rcnt compare into s)
  assign m_host_rready = s_act && !s_tail && wq_cnt <= 3'(WQD - 2);
  wire rfire = m_host_rvalid && m_host_rready;
  wire r_end = rfire && r_lastb;  // last R beat of the chunk
  assign rd_chunk_done = r_end;
  // A W beat this cycle: from an R beat (not the first one when lagging),
  // or the tail beat
  wire em_tail = s_act && s_tail && wq_cnt <= 3'(WQD - 1);
  wire emit = (rfire && !(s.lag && rcnt == 8'd0)) || em_tail;
  wire s_end = (r_end && !s.tail) || em_tail;  // chunk done
  wire s_load = (!s_act || s_end) && df_cnt != 2'd0;

  // Gather and strobes of the emitted W beat
  logic [DW-1:0] g_data;
  logic [DW/8-1:0] g_strb;
  always_comb begin
    for (int j = 0; j < Q; j++) begin
      logic [63:0] bq, aq;
      bq = em_tail ? 64'b0 : m_host_rdata[int'(s.idx[j])*64+:64];
      aq = a_beat[int'(s.idx[j])*64+:64];
      g_data[j*64+:64] = s.selb[j] ? bq : aq;
      g_strb[j*8+:8] = (gp[j] >= 0 && gp[j] < 10'(s.chunk)) ?
          dma_beat_strb(s.first, s.last, gp[j][6:0], s.chunk, first_strb, last_strb) : 8'h00;
    end
  end

  // Planner: descriptor of the popped chunk (P_PLAN)
  always_comb begin
    int d, e;
    df_in.chunk = p_chunk;
    df_in.off_l = p_off_l;
    df_in.nb_h = p_nb_h;
    df_in.nb_l = nbeats_m1(p_off_l, p_chunk);
    df_in.last = p_last;
    df_in.first = p_first;
    d = int'(p_off_h) - int'(p_off_l);
    df_in.lag = d > 0;
    e = (d > 0) ? d : d + Q;
    df_in.tail = (d > 0) ? (df_in.nb_l == p_nb_h) : (df_in.nb_l == p_nb_h + 8'd1);
    for (int j = 0; j < Q; j++) begin
      df_in.selb[j] = (j + e) >= Q;
      df_in.idx[j]  = LQS'((j + e) % Q);
    end
  end
  assign df_push = pstate == P_PLAN;

  always_ff @(posedge clk) begin
    if (df_push) df[df_wp] <= df_in;
    if (s_load) s <= df[df_rp];
    if (rfire) a_beat <= m_host_rdata;
  end

  // W queue (shift register): out of entry 0, in at the first free entry.
  // Next value with and without a pop computed from registers, wfire (the
  // sink's wready) only picks between them (timing: 0x54 failed by 0.002 ns
  // from the local RAM arbiter's arb_owner through wready into wq_d)
  always_ff @(posedge clk) begin
    for (int i = 0; i < WQD; i++) begin
      logic ld_pop, ld_stay;
      logic [DW-1:0] d_pop, d_stay;
      logic [DW/8-1:0] s_pop, s_stay;
      logic l_pop, l_stay;
      ld_pop  = emit && 3'(i) == wq_cnt - 3'd1;
      ld_stay = emit && 3'(i) == wq_cnt;
      d_pop   = ld_pop ? g_data : wq_d[(i<WQD-1)?i+1 : i];
      s_pop   = ld_pop ? g_strb : wq_s[(i<WQD-1)?i+1 : i];
      l_pop   = ld_pop ? (wcnt == s.nb_l) : wq_l[(i<WQD-1)?i+1 : i];
      d_stay  = ld_stay ? g_data : wq_d[i];
      s_stay  = ld_stay ? g_strb : wq_s[i];
      l_stay  = ld_stay ? (wcnt == s.nb_l) : wq_l[i];
      wq_d[i] <= wfire ? d_pop : d_stay;
      wq_s[i] <= wfire ? s_pop : s_stay;
      wq_l[i] <= wfire ? l_pop : l_stay;
    end
  end
  // wvalid from a register (timing: 0x56 failed by 0.028 ns from wq_cnt
  // through the DDR4 port's w_fire into ddr_axi's state)
  assign m_local_wvalid = wq_v;
  assign m_local_wdata  = wq_d[0];
  assign m_local_wstrb  = wq_s[0];
  assign m_local_wlast  = wq_l[0];
  assign m_local_bready = 1'b1;
  wire bfire = m_local_bvalid && m_local_bready;
  wire aw_fire = m_local_awvalid && m_local_awready;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state <= IDLE;
      pstate <= P_IDLE;
      cur_local <= 0;
      first_strb <= 0;
      last_strb <= 0;
      p_first <= 0;
      p_chunk <= 0;
      p_off_h <= 0;
      p_off_l <= 0;
      p_nb_h <= 0;
      p_last <= 0;
      bcnt <= 0;
      cf_rp <= 0;
      df_wp <= 0;
      df_rp <= 0;
      df_cnt <= 0;
      s_act <= 0;
      s_tail <= 0;
      rcnt <= 0;
      wcnt <= 0;
      wq_cnt <= 0;
      wq_v <= 0;
      r_lastb <= 0;
      for (int j = 0; j < Q; j++) gp[j] <= 10'(j);
      m_local_awaddr  <= 0;
      m_local_awlen   <= 0;
      m_local_awvalid <= 0;
    end else begin
      bcnt   <= bcnt + (LMR + 2)'(aw_fire) - (LMR + 2)'(bfire);
      wq_cnt <= wq_cnt + 3'(emit) - 3'(wfire);
      wq_v   <= wq_cnt + 3'(emit) - 3'(wfire) != 3'd0;
      df_cnt <= df_cnt + 2'(df_push) - 2'(s_load);
      if (df_push) df_wp <= !df_wp;
      if (s_load) df_rp <= !df_rp;

      // Planner
      case (pstate)
        P_IDLE: begin
          if (start && length > 0) begin
            cur_local <= {local_addr[33:3], 3'b0};
            first_strb <= 8'hFF << host_addr[2:0];
            last_strb <= (end_off == 3'd0) ? 8'hFF : (8'hFF >> (4'd8 - {1'b0, end_off}));
            p_first <= 1;
            pstate <= P_POP;
          end
        end
        P_POP: begin
          if (cf_pop) begin
            {p_chunk, p_off_h, p_nb_h, p_last} <= cf[cf_ri];
            cf_rp <= cf_rp + 1'b1;
            p_off_l <= lane_of({30'b0, cur_local});
            pstate <= P_PLAN;
          end
        end
        P_PLAN: begin
          // descriptor pushed (df_push); the chunk's local write request
          m_local_awaddr <= cur_local;
          m_local_awlen <= df_in.nb_l;
          m_local_awvalid <= 1;
          cur_local <= cur_local + {24'b0, p_chunk, 3'b000};
          p_first <= 0;
          pstate <= P_AW;
        end
        P_AW: begin
          if (aw_fire) begin
            m_local_awvalid <= 0;
            pstate <= p_last ? P_END : P_POP;
          end
        end
        P_END: begin
          // all chunks planned: done when every beat is written and acked
          if (!s_act && df_cnt == 2'd0 && wq_cnt == 3'd0 && bcnt == '0) pstate <= P_IDLE;
        end
        default: pstate <= P_IDLE;
      endcase

      // Streamer
      if (rfire) begin
        rcnt <= rcnt + 8'd1;
        r_lastb <= rcnt + 8'd1 == s.nb_h;
        if (r_end && s.tail) s_tail <= 1;
      end
      if (emit) begin
        wcnt <= wcnt + 8'd1;
        for (int j = 0; j < Q; j++) gp[j] <= gp[j] + 10'(Q);
      end
      if (s_end) begin
        s_act  <= 0;
        s_tail <= 0;
      end
      if (s_load) begin
        // next chunk: counters and lane positions from its descriptor
        s_act <= 1;
        s_tail <= 0;
        rcnt <= 0;
        r_lastb <= df[df_rp].nb_h == 8'd0;
        wcnt <= 0;
        for (int j = 0; j < Q; j++) gp[j] <= 10'(j) - 10'(df[df_rp].off_l);
      end

      // Transfer state (busy / done for the engine)
      case (state)
        IDLE: if (start && length > 0) state <= RUN;
        RUN:
        if (pstate == P_END && !s_act && df_cnt == 2'd0 && wq_cnt == 3'd0 && bcnt == '0)
          state <= DONE_STATE;
        DONE_STATE: state <= IDLE;
        default: state <= IDLE;
      endcase
    end
  end

  assign rd_limit = istate == I_CALC_BEATS && inflight >= (LMR + 1)'(MAX_RD);

  // Debug: both state machines, reads in flight, chunk FIFO pointers and
  // the handshake signals of both ports
  assign dbg = {
    4'(istate),
    4'(state),
    7'(inflight),
    7'(cf_wp),
    7'(cf_rp),
    rcnt,
    wcnt,
    m_host_arvalid,
    m_host_arready,
    m_host_rvalid,
    m_host_rready,
    m_local_awvalid,
    m_local_awready,
    m_local_wvalid,
    m_local_wready,
    m_local_bvalid,
    m_local_bready,
    9'b0
  };

  /* verilator lint_off UNUSEDSIGNAL */
  // m_host_rlast: the streamer counts R beats against the chunk's nb_h
  wire unused_h2c = cf_pop | (|m_host_rresp) | (|m_local_bresp) | m_host_rlast;
  /* verilator lint_on UNUSEDSIGNAL */
endmodule

//=============================================================================
// C2H Engine: FPGA → Host
// A read issuer sends one local read burst per chunk, up to LRD ahead; the
// write side takes the chunks in order, sends each one's host write request
// (one MWr TLP of up to 512 B) and, once the bridge has taken it, turns the
// chunk's R beats into W beats as they arrive (v8 read-ahead and
// streaming), strobes on the transfer's first and last QW. Up to v7 each
// chunk was read into a buffer, then written, then its B awaited.
//=============================================================================
module dma_c2h
  import rtile_pkg::*;
#(
    parameter int DW  = 64,
    parameter int LRD = 8    // local reads issued ahead
) (
    input logic clk,
    input logic rst_n,

    input  logic        start,
    input  logic [63:0] host_addr,
    input  logic [33:0] local_addr,
    input  logic [31:0] length,
    input  logic [ 7:0] burst_len,
    input  logic        align64,
    output logic        busy,
    output logic        done,

    // AXI4 Master - read from local
    output logic [  33:0] m_local_araddr,
    output logic [   7:0] m_local_arlen,
    output logic [   2:0] m_local_arsize,
    output logic [   1:0] m_local_arburst,
    output logic          m_local_arvalid,
    input  logic          m_local_arready,
    input  logic [DW-1:0] m_local_rdata,
    input  logic [   1:0] m_local_rresp,
    input  logic          m_local_rlast,
    input  logic          m_local_rvalid,
    output logic          m_local_rready,

    // AXI4 Master - write to host
    output logic [    63:0] m_host_awaddr,
    output logic [     7:0] m_host_awlen,
    output logic [     6:0] m_host_awuser,   // QWs written (exact length)
    output logic [     2:0] m_host_awsize,
    output logic [     1:0] m_host_awburst,
    output logic            m_host_awvalid,
    input  logic            m_host_awready,
    output logic [  DW-1:0] m_host_wdata,
    output logic [DW/8-1:0] m_host_wstrb,
    output logic            m_host_wlast,
    output logic            m_host_wvalid,
    input  logic            m_host_wready,
    input  logic [     1:0] m_host_bresp,
    input  logic            m_host_bvalid,
    output logic            m_host_bready,

    // a chunk is ready but the reads in flight are at LRD or wait for the
    // local target to change (perf counter)
    output logic rd_limit
);

  localparam int Q = DW / 64;
  localparam int LQ = $clog2(Q);  // 0 for Q = 1

  initial begin
    if (DW < 64 || DW > 1024 || (DW & (DW - 1)) != 0) $error("dma_c2h: DW must be 64..1024");
    if (LRD < 1 || LRD > 16 || (LRD & (LRD - 1)) != 0)
      $error("dma_c2h: LRD must be a power of 2, 1..16");
  end

  // Lane of a QW address and beats - 1 of a burst of n QWs starting there
  localparam int LQS = (LQ > 0) ? LQ : 1;  // width of a lane index
  function automatic logic [5:0] lane_of(input logic [63:0] a);
    return 6'((a >> 3) & (64'(Q) - 64'd1));
  endfunction
  function automatic logic [7:0] nbeats_m1(input logic [5:0] off, input logic [6:0] n);
    return 8'(((9'(off) + 9'(n) + 9'(Q - 1)) >> LQ) - 9'd1);
  endfunction

  // Transfer geometry from the start registers
  wire [32:0] span = {30'b0, host_addr[2:0]} + {1'b0, length} + 33'd7;
  wire [ 2:0] end_off = 3'(host_addr[2:0] + length[2:0]);  // (off + len) mod 8

  // Write-side state (declared first: the issuer waits for DONE_STATE)
  typedef enum logic [3:0] {
    IDLE,
    RUN,
    DONE_STATE
  } state_e;

  state_e state;

  //===========================================================================
  // Read issuer: plans the chunks (dma_chunk limits on the host address)
  // and sends one local read per chunk, up to LRD ahead of the write side.
  // Each chunk goes into the chunk FIFO {QWs, local lane, local beats - 1,
  // last}. The local slaves return bursts in request order. top routes R
  // by bit 33 of the last AR, so a read to the other target waits until no
  // read is in flight.
  //===========================================================================
  typedef enum logic [2:0] {
    I_IDLE,
    I_CALC_BURST,
    I_CALC_MIN,
    I_CALC_BEATS,
    I_ADDR,
    I_WAIT
  } istate_e;
  istate_e istate;
  logic [63:0] rd_host;  // 8-byte aligned
  logic [33:0] rd_local;  // 8-byte aligned
  logic [29:0] rd_left;  // QWs not yet requested
  logic [6:0] lim_len, lim_addr, lim_len_r, lim_addr_r;
  logic [6:0] i_chunk;
  logic [5:0] i_off;  // local lane of the chunk's first QW
  localparam int LLR = (LRD > 1) ? $clog2(LRD) : 1;
  logic [LLR:0] inflight;  // reads issued whose data is not all received
  logic ar_ddr_last;  // bit 33 of the last local read

  dma_chunk u_chunk (
      .cur_host  (rd_host),
      .beats_left(rd_left),
      .burst_len,
      .align64,
      .lim_len,
      .lim_addr
  );

  // Chunk FIFO (registers, depth LRD)
  localparam int CW = 7 + 6 + 8 + 1;
  (* ramstyle = "logic" *) logic [CW-1:0] cf[LRD];
  logic [LLR:0] cf_wp, cf_rp;
  wire cf_empty = cf_wp == cf_rp;
  wire [LLR-1:0] cf_wi = cf_wp[LLR-1:0] & LLR'(LRD - 1);
  wire [LLR-1:0] cf_ri = cf_rp[LLR-1:0] & LLR'(LRD - 1);
  wire ar_fire = m_local_arvalid && m_local_arready;
  logic cf_pop;  // write side takes the head chunk
  logic rd_chunk_done;  // write side has received all R beats of a chunk

  assign m_local_arsize  = 3'(LQ + 3);  // DW/8 bytes per beat
  assign m_local_arburst = 2'b01;  // INCR
  assign m_host_awsize   = 3'(LQ + 3);
  assign m_host_awburst  = 2'b01;

  always_ff @(posedge clk) begin
    if (istate == I_ADDR && ar_fire)
      cf[cf_wi] <= {i_chunk, i_off, m_local_arlen, rd_left == 30'(i_chunk)};
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      istate <= I_IDLE;
      rd_host <= 0;
      rd_local <= 0;
      rd_left <= 0;
      lim_len_r <= 0;
      lim_addr_r <= 0;
      i_chunk <= 0;
      i_off <= 0;
      inflight <= 0;
      ar_ddr_last <= 0;
      cf_wp <= 0;
      m_local_araddr <= 0;
      m_local_arlen <= 0;
      m_local_arvalid <= 0;
    end else begin
      inflight <= inflight + (LLR + 1)'(istate == I_ADDR && ar_fire) - (LLR + 1)'(rd_chunk_done);
      case (istate)
        I_IDLE: begin
          if (start && length > 0) begin
            rd_host  <= {host_addr[63:3], 3'b0};
            rd_local <= {local_addr[33:3], 3'b0};
            rd_left  <= span[32:3];
            istate   <= I_CALC_BURST;
          end
        end
        I_CALC_BURST: begin
          lim_len_r <= lim_len;
          lim_addr_r <= lim_addr;
          istate <= I_CALC_MIN;
        end
        I_CALC_MIN: begin
          i_chunk <= (lim_len_r < lim_addr_r) ? lim_len_r : lim_addr_r;
          i_off   <= lane_of({30'b0, rd_local});
          istate  <= I_CALC_BEATS;
        end
        I_CALC_BEATS: begin
          // Room for one more read, and the same target as the reads in flight
          if (inflight < (LLR + 1)'(LRD) && (inflight == '0 || rd_local[33] == ar_ddr_last)) begin
            m_local_araddr  <= rd_local;
            m_local_arlen   <= nbeats_m1(i_off, i_chunk);
            m_local_arvalid <= 1;
            istate          <= I_ADDR;
          end
        end
        I_ADDR: begin
          if (ar_fire) begin
            m_local_arvalid <= 0;
            ar_ddr_last <= m_local_araddr[33];
            cf_wp <= cf_wp + 1'b1;
            rd_host <= rd_host + {54'b0, i_chunk, 3'b000};
            rd_local <= rd_local + {24'b0, i_chunk, 3'b000};
            rd_left <= rd_left - 30'(i_chunk);
            istate <= (rd_left == 30'(i_chunk)) ? I_WAIT : I_CALC_BURST;
          end
        end
        I_WAIT: begin
          // All reads issued; back to idle with the write side
          if (state == DONE_STATE) istate <= I_IDLE;
        end
        default: istate <= I_IDLE;
      endcase
    end
  end

  //===========================================================================
  // Write side: the planner takes the chunks from the FIFO, sends each
  // chunk's host AW and, once it is taken, hands a descriptor to the
  // streamer (2-entry queue): the bridge drops W beats that arrive before
  // their AW is registered. The streamer is the one of dma_h2c with the
  // sides swapped: source = local, destination = host, d = local lane -
  // host lane; host beat w lane j takes lane (j + e) mod Q of the R beat
  // just received (B) or of the one before it (A), e = d for d > 0 (the W
  // beat lags one R beat), e = d + Q otherwise; at most one tail beat per
  // chunk. B responses are counted (docs/3-dma-engine/mas.md 3.2.5).
  //===========================================================================
  localparam int WQD = 4;  // W queue depth (shift register: head = register)
  typedef struct packed {
    logic [6:0] chunk;  // QWs
    logic [5:0] off_h;  // host lane of the first QW
    logic [7:0] nb_l;  // local beats - 1
    logic [7:0] nb_h;  // host beats - 1
    logic last;  // last chunk of the transfer
    logic first;  // first chunk of the transfer
    logic lag;  // d > 0: W beat w follows R beat w + 1
    logic tail;  // one W beat after the last R beat
    logic [Q-1:0] selb;  // lane j takes the newest beat (B), else A
    logic [Q-1:0][LQS-1:0] idx;  // lane of A / B for lane j
  } desc_t;

  // Planner
  typedef enum logic [2:0] {
    P_IDLE,
    P_POP,
    P_PLAN,
    P_AW,
    P_END
  } pstate_e;
  pstate_e pstate;
  logic [63:0] cur_host;  // 8-byte aligned
  logic [7:0] first_strb, last_strb;
  logic p_first;  // the next chunk is the first of the transfer
  logic [6:0] p_chunk;
  logic [5:0] p_off_h, p_off_l;
  logic [7:0] p_nb_l;
  logic p_last;
  logic [7:0] bcnt;  // host writes whose B is outstanding

  // Descriptor queue (registers, 2 entries)
  desc_t df[2];
  logic df_wp, df_rp;
  logic [1:0] df_cnt;
  logic df_push;  // planner pushes when the chunk's AW is taken
  desc_t df_in;

  // Streamer
  desc_t s;  // current chunk
  logic s_act;  // a chunk is being streamed
  logic s_tail;  // its R beats are in, the tail beat is still to be written
  logic [7:0] rcnt, wcnt;  // R beats received, W beats produced
  logic [DW-1:0] a_beat;  // previous R beat
  logic signed [9:0] gp[Q];  // chunk QW of lane j in the next W beat

  // W queue
  logic [DW-1:0] wq_d[WQD];
  logic [DW/8-1:0] wq_s[WQD];
  logic wq_l[WQD];
  logic [2:0] wq_cnt;
  logic wq_v;  // wq_cnt != 0, a register (wvalid)
  logic r_lastb;  // the next R beat is the chunk's last: rcnt == s.nb_l
  wire wfire = m_host_wvalid && m_host_wready;

  assign busy = state == RUN;
  assign done = state == DONE_STATE;
  assign cf_pop = pstate == P_POP && !cf_empty && df_cnt < 2'd2;

  // R: taken while a chunk streams and the W queue has room for its beat
  assign m_local_rready = s_act && !s_tail && wq_cnt <= 3'(WQD - 2);
  wire rfire = m_local_rvalid && m_local_rready;
  wire r_end = rfire && r_lastb;  // last R beat of the chunk
  assign rd_chunk_done = r_end;
  // A W beat this cycle: from an R beat (not the first one when lagging),
  // or the tail beat
  wire em_tail = s_act && s_tail && wq_cnt <= 3'(WQD - 1);
  wire emit = (rfire && !(s.lag && rcnt == 8'd0)) || em_tail;
  wire s_end = (r_end && !s.tail) || em_tail;  // chunk done
  wire s_load = (!s_act || s_end) && df_cnt != 2'd0;

  // Gather and strobes of the emitted W beat
  logic [DW-1:0] g_data;
  logic [DW/8-1:0] g_strb;
  always_comb begin
    for (int j = 0; j < Q; j++) begin
      logic [63:0] bq, aq;
      bq = em_tail ? 64'b0 : m_local_rdata[int'(s.idx[j])*64+:64];
      aq = a_beat[int'(s.idx[j])*64+:64];
      g_data[j*64+:64] = s.selb[j] ? bq : aq;
      g_strb[j*8+:8] = (gp[j] >= 0 && gp[j] < 10'(s.chunk)) ?
          dma_beat_strb(s.first, s.last, gp[j][6:0], s.chunk, first_strb, last_strb) : 8'h00;
    end
  end

  // Planner: descriptor of the popped chunk (P_PLAN / P_AW)
  always_comb begin
    int d, e;
    df_in.chunk = p_chunk;
    df_in.off_h = p_off_h;
    df_in.nb_l = p_nb_l;
    df_in.nb_h = nbeats_m1(p_off_h, p_chunk);
    df_in.last = p_last;
    df_in.first = p_first;
    d = int'(p_off_l) - int'(p_off_h);
    df_in.lag = d > 0;
    e = (d > 0) ? d : d + Q;
    df_in.tail = (d > 0) ? (df_in.nb_h == p_nb_l) : (df_in.nb_h == p_nb_l + 8'd1);
    for (int j = 0; j < Q; j++) begin
      df_in.selb[j] = (j + e) >= Q;
      df_in.idx[j]  = LQS'((j + e) % Q);
    end
  end
  wire aw_fire = m_host_awvalid && m_host_awready;
  assign df_push = pstate == P_AW && aw_fire;

  always_ff @(posedge clk) begin
    if (df_push) df[df_wp] <= df_in;
    if (s_load) s <= df[df_rp];
    if (rfire) a_beat <= m_local_rdata;
  end

  // W queue (shift register): out of entry 0, in at the first free entry.
  // Next value with and without a pop computed from registers, wfire (the
  // bridge's wready) only picks between them (as in dma_h2c)
  always_ff @(posedge clk) begin
    for (int i = 0; i < WQD; i++) begin
      logic ld_pop, ld_stay;
      logic [DW-1:0] d_pop, d_stay;
      logic [DW/8-1:0] s_pop, s_stay;
      logic l_pop, l_stay;
      ld_pop  = emit && 3'(i) == wq_cnt - 3'd1;
      ld_stay = emit && 3'(i) == wq_cnt;
      d_pop   = ld_pop ? g_data : wq_d[(i<WQD-1)?i+1 : i];
      s_pop   = ld_pop ? g_strb : wq_s[(i<WQD-1)?i+1 : i];
      l_pop   = ld_pop ? (wcnt == s.nb_h) : wq_l[(i<WQD-1)?i+1 : i];
      d_stay  = ld_stay ? g_data : wq_d[i];
      s_stay  = ld_stay ? g_strb : wq_s[i];
      l_stay  = ld_stay ? (wcnt == s.nb_h) : wq_l[i];
      wq_d[i] <= wfire ? d_pop : d_stay;
      wq_s[i] <= wfire ? s_pop : s_stay;
      wq_l[i] <= wfire ? l_pop : l_stay;
    end
  end
  assign m_host_wvalid = wq_v;
  assign m_host_wdata  = wq_d[0];
  assign m_host_wstrb  = wq_s[0];
  assign m_host_wlast  = wq_l[0];
  assign m_host_bready = 1'b1;
  wire bfire = m_host_bvalid && m_host_bready;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state <= IDLE;
      pstate <= P_IDLE;
      cur_host <= 0;
      first_strb <= 0;
      last_strb <= 0;
      p_first <= 0;
      p_chunk <= 0;
      p_off_h <= 0;
      p_off_l <= 0;
      p_nb_l <= 0;
      p_last <= 0;
      bcnt <= 0;
      cf_rp <= 0;
      df_wp <= 0;
      df_rp <= 0;
      df_cnt <= 0;
      s_act <= 0;
      s_tail <= 0;
      rcnt <= 0;
      wcnt <= 0;
      wq_cnt <= 0;
      wq_v <= 0;
      r_lastb <= 0;
      for (int j = 0; j < Q; j++) gp[j] <= 10'(j);
      m_host_awaddr  <= 0;
      m_host_awlen   <= 0;
      m_host_awuser  <= 0;
      m_host_awvalid <= 0;
    end else begin
      bcnt   <= bcnt + 8'(aw_fire) - 8'(bfire);
      wq_cnt <= wq_cnt + 3'(emit) - 3'(wfire);
      wq_v   <= wq_cnt + 3'(emit) - 3'(wfire) != 3'd0;
      df_cnt <= df_cnt + 2'(df_push) - 2'(s_load);
      if (df_push) df_wp <= !df_wp;
      if (s_load) df_rp <= !df_rp;

      // Planner
      case (pstate)
        P_IDLE: begin
          if (start && length > 0) begin
            cur_host <= {host_addr[63:3], 3'b0};
            first_strb <= 8'hFF << host_addr[2:0];
            last_strb <= (end_off == 3'd0) ? 8'hFF : (8'hFF >> (4'd8 - {1'b0, end_off}));
            p_first <= 1;
            pstate <= P_POP;
          end
        end
        P_POP: begin
          if (cf_pop) begin
            {p_chunk, p_off_l, p_nb_l, p_last} <= cf[cf_ri];
            cf_rp <= cf_rp + 1'b1;
            p_off_h <= lane_of(cur_host);
            pstate <= P_PLAN;
          end
        end
        P_PLAN: begin
          // the chunk's host write request (one MWr)
          m_host_awaddr <= cur_host;
          m_host_awlen <= df_in.nb_h;
          m_host_awuser <= p_chunk;
          m_host_awvalid <= 1;
          pstate <= P_AW;
        end
        P_AW: begin
          // descriptor pushed with the handshake (df_push)
          if (aw_fire) begin
            m_host_awvalid <= 0;
            cur_host <= cur_host + {54'b0, p_chunk, 3'b000};
            p_first <= 0;
            pstate <= p_last ? P_END : P_POP;
          end
        end
        P_END: begin
          // all chunks planned: done when every beat is written and acked
          if (!s_act && df_cnt == 2'd0 && wq_cnt == 3'd0 && bcnt == '0) pstate <= P_IDLE;
        end
        default: pstate <= P_IDLE;
      endcase

      // Streamer
      if (rfire) begin
        rcnt <= rcnt + 8'd1;
        r_lastb <= rcnt + 8'd1 == s.nb_l;
        if (r_end && s.tail) s_tail <= 1;
      end
      if (emit) begin
        wcnt <= wcnt + 8'd1;
        for (int j = 0; j < Q; j++) gp[j] <= gp[j] + 10'(Q);
      end
      if (s_end) begin
        s_act  <= 0;
        s_tail <= 0;
      end
      if (s_load) begin
        // next chunk: counters and lane positions from its descriptor
        s_act <= 1;
        s_tail <= 0;
        rcnt <= 0;
        r_lastb <= df[df_rp].nb_l == 8'd0;
        wcnt <= 0;
        for (int j = 0; j < Q; j++) gp[j] <= 10'(j) - 10'(df[df_rp].off_h);
      end

      // Transfer state (busy / done for the engine)
      case (state)
        IDLE: if (start && length > 0) state <= RUN;
        RUN:
        if (pstate == P_END && !s_act && df_cnt == 2'd0 && wq_cnt == 3'd0 && bcnt == '0)
          state <= DONE_STATE;
        DONE_STATE: state <= IDLE;
        default: state <= IDLE;
      endcase
    end
  end

  assign rd_limit = istate == I_CALC_BEATS &&
      !(inflight < (LLR + 1)'(LRD) && (inflight == '0 || rd_local[33] == ar_ddr_last));

  /* verilator lint_off UNUSEDSIGNAL */
  // m_local_rlast: the streamer counts R beats against the chunk's nb_l
  wire unused_c2h = (|m_local_rresp) | (|m_host_bresp) | m_local_rlast;
  /* verilator lint_on UNUSEDSIGNAL */
endmodule
