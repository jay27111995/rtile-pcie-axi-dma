//-----------------------------------------------------------------------------
// tb_dma_top.sv - Testbench top connecting DMA to burst RAM
//
// Simulates host memory interface for testing DMA burst transfers
//-----------------------------------------------------------------------------
module tb_dma_top
  import rtile_pkg::*;
#(
    parameter int MAX_RD = 1  // DMA host reads in flight (DMA_RD=<n> ./run_dma_burst_test.sh)
) (
    input logic clk,
    input logic rst_n,

    // DMA config interface (directly exposed for testbench)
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

    // Debug: peek simulated host memory (QW index) for data checks
    input  logic [ 8:0] dbg_host_qw,
    output logic [63:0] dbg_host_data
);

  //=========================================================================
  // DMA to Local RAM signals (AXI4 with burst)
  //=========================================================================
  logic [31:0] local_awaddr;
  logic [ 7:0] local_awlen;
  logic [ 2:0] local_awsize;
  logic [ 1:0] local_awburst;
  logic        local_awvalid;
  logic        local_awready;
  logic [63:0] local_wdata;
  logic [ 7:0] local_wstrb;
  logic        local_wlast;
  logic        local_wvalid;
  logic        local_wready;
  logic [ 1:0] local_bresp;
  logic        local_bvalid;
  logic        local_bready;
  logic [31:0] local_araddr;
  logic [ 7:0] local_arlen;
  logic [ 2:0] local_arsize;
  logic [ 1:0] local_arburst;
  logic        local_arvalid;
  logic        local_arready;
  logic [63:0] local_rdata;
  logic [ 1:0] local_rresp;
  logic        local_rlast;
  logic        local_rvalid;
  logic        local_rready;

  //=========================================================================
  // DMA to Host Memory signals (AXI4 with burst) - simulated
  //=========================================================================
  logic [63:0] host_awaddr;
  logic [ 7:0] host_awlen;
  logic [ 2:0] host_awsize;
  logic [ 1:0] host_awburst;
  logic        host_awvalid;
  logic        host_awready;
  logic [63:0] host_wdata;
  logic [ 7:0] host_wstrb;
  logic        host_wlast;
  logic        host_wvalid;
  logic        host_wready;
  logic [ 1:0] host_bresp;
  logic        host_bvalid;
  logic        host_bready;
  logic [63:0] host_araddr;
  logic [ 7:0] host_arlen;
  logic [ 2:0] host_arsize;
  logic [ 1:0] host_arburst;
  logic        host_arvalid;
  logic        host_arready;
  logic [63:0] host_rdata;
  logic [ 1:0] host_rresp;
  logic        host_rlast;
  logic        host_rvalid;
  logic        host_rready;

  logic        irq_req;

  //=========================================================================
  // DMA Engine with Burst Support
  //=========================================================================
  dma_engine #(
      .MAX_RD(MAX_RD)
  ) u_dma (
      .clk,
      .rst_n,
      // Config registers
      .s_axi_awaddr,
      .s_axi_awvalid,
      .s_axi_awready,
      .s_axi_wdata,
      .s_axi_wstrb,
      .s_axi_wvalid,
      .s_axi_wready,
      .s_axi_bresp,
      .s_axi_bvalid,
      .s_axi_bready,
      .s_axi_araddr,
      .s_axi_arvalid,
      .s_axi_arready,
      .s_axi_rdata,
      .s_axi_rresp,
      .s_axi_rvalid,
      .s_axi_rready,
      // Local RAM (AXI4)
      .m_local_awaddr(local_awaddr),
      .m_local_awlen(local_awlen),
      .m_local_awsize(local_awsize),
      .m_local_awburst(local_awburst),
      .m_local_awvalid(local_awvalid),
      .m_local_awready(local_awready),
      .m_local_wdata(local_wdata),
      .m_local_wstrb(local_wstrb),
      .m_local_wlast(local_wlast),
      .m_local_wvalid(local_wvalid),
      .m_local_wready(local_wready),
      .m_local_bresp(local_bresp),
      .m_local_bvalid(local_bvalid),
      .m_local_bready(local_bready),
      .m_local_araddr(local_araddr),
      .m_local_arlen(local_arlen),
      .m_local_arsize(local_arsize),
      .m_local_arburst(local_arburst),
      .m_local_arvalid(local_arvalid),
      .m_local_arready(local_arready),
      .m_local_rdata(local_rdata),
      .m_local_rresp(local_rresp),
      .m_local_rlast(local_rlast),
      .m_local_rvalid(local_rvalid),
      .m_local_rready(local_rready),
      // Host memory (AXI4)
      .m_host_awaddr(host_awaddr),
      .m_host_awlen(host_awlen),
      .m_host_awsize(host_awsize),
      .m_host_awburst(host_awburst),
      .m_host_awvalid(host_awvalid),
      .m_host_awready(host_awready),
      .m_host_wdata(host_wdata),
      .m_host_wstrb(host_wstrb),
      .m_host_wlast(host_wlast),
      .m_host_wvalid(host_wvalid),
      .m_host_wready(host_wready),
      .m_host_bresp(host_bresp),
      .m_host_bvalid(host_bvalid),
      .m_host_bready(host_bready),
      .m_host_araddr(host_araddr),
      .m_host_arlen(host_arlen),
      .m_host_arsize(host_arsize),
      .m_host_arburst(host_arburst),
      .m_host_arvalid(host_arvalid),
      .m_host_arready(host_arready),
      .m_host_rdata(host_rdata),
      .m_host_rresp(host_rresp),
      .m_host_rlast(host_rlast),
      .m_host_rvalid(host_rvalid),
      .m_host_rready(host_rready),
      .irq_req,
      .h2c_dbg()
  );

  //=========================================================================
  // Local RAM with Burst Support
  //=========================================================================
  axi_ram #(
      .ADDR_W(32),
      .DATA_W(64),
      .DEPTH (512)
  ) u_ram (
      .clk,
      .rst_n,
      .s_axi_awaddr (local_awaddr),
      .s_axi_awlen  (local_awlen),
      .s_axi_awsize (local_awsize),
      .s_axi_awburst(local_awburst),
      .s_axi_awvalid(local_awvalid),
      .s_axi_awready(local_awready),
      .s_axi_wdata  (local_wdata),
      .s_axi_wstrb  (local_wstrb),
      .s_axi_wlast  (local_wlast),
      .s_axi_wvalid (local_wvalid),
      .s_axi_wready (local_wready),
      .s_axi_bresp  (local_bresp),
      .s_axi_bvalid (local_bvalid),
      .s_axi_bready (local_bready),
      .s_axi_araddr (local_araddr),
      .s_axi_arlen  (local_arlen),
      .s_axi_arsize (local_arsize),
      .s_axi_arburst(local_arburst),
      .s_axi_arvalid(local_arvalid),
      .s_axi_arready(local_arready),
      .s_axi_rdata  (local_rdata),
      .s_axi_rresp  (local_rresp),
      .s_axi_rlast  (local_rlast),
      .s_axi_rvalid (local_rvalid),
      .s_axi_rready (local_rready)
  );

  //=========================================================================
  // Simulated Host Memory (AXI4 slave with burst)
  // Simple model: responds with address as data for reads
  //=========================================================================
  logic [63:0] host_mem[512];  // 4KB simulated host memory

  // Host memory read state machine
  typedef enum logic [1:0] {
    HR_IDLE,
    HR_DATA
  } host_rd_state_e;
  host_rd_state_e hr_state;
  logic [8:0] hr_addr;
  logic [7:0] hr_beats_left;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      hr_state <= HR_IDLE;
      hr_addr <= 0;
      hr_beats_left <= 0;
      host_arready <= 1;
      host_rdata <= 0;
      host_rresp <= AXI_OKAY;
      host_rlast <= 0;
      host_rvalid <= 0;
    end else begin
      case (hr_state)
        HR_IDLE: begin
          host_arready <= 1;
          host_rvalid  <= 0;
          host_rlast   <= 0;

          if (host_arvalid && host_arready) begin
            hr_addr <= host_araddr[11:3];
            hr_beats_left <= host_arlen;
            host_arready <= 0;
            // Output first beat
            host_rdata <= host_mem[host_araddr[11:3]];
            host_rvalid <= 1;
            host_rlast <= (host_arlen == 0);
            hr_state <= HR_DATA;
          end
        end

        HR_DATA: begin
          if (host_rvalid && host_rready) begin
            if (host_rlast) begin
              host_rvalid <= 0;
              host_rlast <= 0;
              hr_state <= HR_IDLE;
            end else begin
              hr_addr <= hr_addr + 1;
              hr_beats_left <= hr_beats_left - 1;
              host_rdata <= host_mem[hr_addr+1];
              host_rlast <= (hr_beats_left == 1);
            end
          end
        end
      endcase
    end
  end

  // Host memory write state machine
  typedef enum logic [1:0] {
    HW_IDLE,
    HW_DATA,
    HW_RESP
  } host_wr_state_e;
  host_wr_state_e hw_state;
  logic [8:0] hw_addr;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      hw_state <= HW_IDLE;
      hw_addr <= 0;
      host_awready <= 1;
      host_wready <= 0;
      host_bresp <= AXI_OKAY;
      host_bvalid <= 0;
    end else begin
      case (hw_state)
        HW_IDLE: begin
          host_awready <= 1;
          host_wready  <= 0;
          host_bvalid  <= 0;

          if (host_awvalid && host_awready) begin
            hw_addr <= host_awaddr[11:3];
            host_awready <= 0;
            host_wready <= 1;
            hw_state <= HW_DATA;
          end
        end

        HW_DATA: begin
          if (host_wvalid && host_wready) begin
            // Write to memory with byte strobes
            for (int i = 0; i < 8; i++) begin
              if (host_wstrb[i]) host_mem[hw_addr][i*8+:8] <= host_wdata[i*8+:8];
            end
            hw_addr <= hw_addr + 1;

            if (host_wlast) begin
              host_wready <= 0;
              host_bvalid <= 1;
              hw_state <= HW_RESP;
            end
          end
        end

        HW_RESP: begin
          if (host_bvalid && host_bready) begin
            host_bvalid <= 0;
            hw_state <= HW_IDLE;
          end
        end
      endcase
    end
  end

  assign dbg_host_data = host_mem[dbg_host_qw];

  // Initialize host memory with pattern
  initial begin
    for (int i = 0; i < 512; i++) begin
      host_mem[i] = 64'hABCD_0000_0000_0000 | (i << 3);
    end
  end

endmodule
