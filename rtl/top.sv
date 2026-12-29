//-----------------------------------------------------------------------------
// top.sv - PCIe-to-AXI System Top with DMA and Debug Sniffers
//
// Memory map (BAR0):
//   0x0000-0x0FFF: DMA engine registers
//   0x1000-0x1FFF: Local RAM (4KB)
//   0x2000-0x3FFF: PCIe Sniffer (124-entry TLP trace)
//   0x4000-0x5FFF: AXI Slave Sniffer (128-entry, BAR access)
//   0x6000-0x7FFF: AXI Master Sniffer (256-entry, DMA to host)
//   0x8000-0x8FFF: MSI-X Table (0x8000) + PBA (0x8800)
//   0x9000-0x9FFF: DDR4 bring-up test (ddr_test, docs/4-ddr4/spec.md)
//   0xA000-0xAFFF: PCIe bridge status (pcie_status: TX credits)
//   (decoded on address bits [15:12]; the 4 MB BAR aliases every 64 KB)
//
// All sniffers share a global timestamp for event correlation.
// All sniffers use direct 64-bit AXI reads - no register decode complexity.
//-----------------------------------------------------------------------------

module top
  import rtile_pkg::*;
#(
    parameter int MSIX_NUM_VEC = 4,    // must match the R-Tile MSI-X Table Size
    // AXI data width of the DMA datapath: DMA engine local and host ports,
    // bridge host port and local RAM (64..1024; BAR access stays 64-bit)
    parameter int DMA_DATA_W   = 512,
    // Host reads in flight (MRd tags): bridge read slots and DMA H2C
    // read-ahead (1..64, power of 2; 1 = one read at a time)
    parameter int DMA_MAX_RD   = 1
) (
    input logic clk,
    input logic rst_n,
    // rx_seg_fifo overflow (sticky, in the wrapper), for the debug registers
    input logic rx_fifo_ovf,

    // R-Tile interface
    input  logic [ 127:0] rx_st_hdr,
    input  logic [ 255:0] rx_st_data,
    input  logic          rx_st_sop,
    input  logic          rx_st_eop,
    input  logic          rx_st_hvalid,
    input  logic          rx_st_dvalid,
    input  logic [   2:0] rx_st_bar,
    // the beat on rx_st_* is a header other than a CplD with data (from a
    // register in rx_seg_fifo; the testbenches drive it with the beat)
    input  logic          rx_st_req,
    output logic          rx_st_ready,
    output logic [ 127:0] tx_st_hdr,
    output logic [1023:0] tx_st_data,    // one TLP, up to 128 B (st0..st3)
    output logic          tx_st_sop,
    output logic          tx_st_eop,
    output logic          tx_st_hvalid,
    output logic          tx_st_dvalid,
    input  logic          tx_st_ready,

    // Credits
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

    // DDR4 bring-up (ddr_test, BAR0 0x9000): EMIF status and AFI of the
    // PHY-only EMIF in axi_bridge_hw (0 in simulation without the EMIF)
    input  logic         ddr_pll_locked,
    input  logic         ddr_local_reset_done,
    input  logic         ddr_local_cal_success,
    input  logic         ddr_local_cal_fail,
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

  //=========================================================================
  // Internal signals - Bridge AXI bus
  //=========================================================================
  logic [31:0] brg_awaddr, brg_araddr;
  logic [63:0] brg_wdata;
  logic [ 7:0] brg_wstrb;
  logic [ 1:0] brg_bresp;
  logic brg_awvalid, brg_awready, brg_wvalid, brg_wready;
  logic brg_bvalid, brg_bready, brg_arvalid, brg_arready;
  logic [63:0] brg_rdata_mux;
  logic [ 1:0] brg_rresp_mux;
  logic        brg_rvalid_mux;
  logic        brg_rready;
  logic        slv_rready;  // rready seen by the slaves (response stage empty)

  // DMA → Bridge AXI master (host memory access, AXI4 with burst)
  logic [63:0] dma_host_awaddr, dma_host_araddr;
  logic [7:0] dma_host_awlen, dma_host_arlen;
  logic [2:0] dma_host_awsize, dma_host_arsize;
  logic [1:0] dma_host_awburst, dma_host_arburst;
  localparam int DQ = DMA_DATA_W / 64;  // QWs per DMA beat
  logic [DMA_DATA_W-1:0] dma_host_wdata, dma_host_rdata;
  logic [DMA_DATA_W/8-1:0] dma_host_wstrb;
  logic [6:0] dma_host_awuser, dma_host_aruser;  // exact QW counts
  logic dma_host_wlast, dma_host_rlast;
  logic [1:0] dma_host_bresp, dma_host_rresp;
  logic dma_host_awvalid, dma_host_awready, dma_host_wvalid, dma_host_wready;
  logic dma_host_bvalid, dma_host_bready, dma_host_arvalid, dma_host_arready;
  logic dma_host_rvalid, dma_host_rready;

  // DMA control (BAR 0x0xxx)
  logic [31:0] dma_s_awaddr, dma_s_araddr;
  logic [63:0] dma_s_wdata, dma_s_rdata;
  logic [7:0] dma_s_wstrb;
  logic [1:0] dma_s_bresp, dma_s_rresp;
  logic dma_s_awvalid, dma_s_awready, dma_s_wvalid, dma_s_wready;
  logic dma_s_bvalid, dma_s_bready, dma_s_arvalid, dma_s_arready;
  logic dma_s_rvalid, dma_s_rready;

  // RAM BAR access (BAR 0x1xxx)
  logic [31:0] ram_bar_awaddr, ram_bar_araddr;
  logic [63:0] ram_bar_wdata, ram_bar_rdata;
  logic [7:0] ram_bar_wstrb;
  logic [1:0] ram_bar_bresp, ram_bar_rresp;
  logic ram_bar_awvalid, ram_bar_awready, ram_bar_wvalid, ram_bar_wready;
  logic ram_bar_bvalid, ram_bar_bready, ram_bar_arvalid, ram_bar_arready;
  logic ram_bar_rvalid, ram_bar_rready;

  // DMA local RAM access (AXI4 with burst)
  logic [31:0] dma_local_awaddr, dma_local_araddr;
  logic [7:0] dma_local_awlen, dma_local_arlen;
  logic [2:0] dma_local_awsize, dma_local_arsize;
  logic [1:0] dma_local_awburst, dma_local_arburst;
  logic [DMA_DATA_W-1:0] dma_local_wdata, dma_local_rdata;
  logic [DMA_DATA_W/8-1:0] dma_local_wstrb;
  logic dma_local_wlast, dma_local_rlast;
  logic [1:0] dma_local_bresp, dma_local_rresp;
  logic dma_local_awvalid, dma_local_awready, dma_local_wvalid, dma_local_wready;
  logic dma_local_bvalid, dma_local_bready, dma_local_arvalid, dma_local_arready;
  logic dma_local_rvalid, dma_local_rready;

  // DMA engine local port before the split (34-bit local address)
  logic [33:0] loc_awaddr, loc_araddr;
  logic [7:0] loc_awlen, loc_arlen;
  logic [2:0] loc_awsize, loc_arsize;
  logic [1:0] loc_awburst, loc_arburst;
  logic [DMA_DATA_W-1:0] loc_wdata, loc_rdata;
  logic [DMA_DATA_W/8-1:0] loc_wstrb;
  logic loc_wlast, loc_rlast;
  logic [1:0] loc_bresp, loc_rresp;
  logic loc_awvalid, loc_awready, loc_wvalid, loc_wready;
  logic loc_bvalid, loc_bready, loc_arvalid, loc_arready;
  logic loc_rvalid, loc_rready;

  // Local port split (below): aw / ar address in the DDR window, W / B and
  // R channels go to the DDR. Declared before ddr_test uses them.
  logic aw_ddr, ar_ddr, w_ddr, r_ddr;
  logic src_rready;  // R channel slice ready towards RAM / DDR

  // DDR window of the local port (to ddr_test)
  logic [DMA_DATA_W-1:0] ddr_l_rdata;
  logic [1:0] ddr_l_bresp, ddr_l_rresp;
  logic ddr_l_awready, ddr_l_wready, ddr_l_bvalid, ddr_l_arready;
  logic ddr_line_wait;  // DMA perf counter: the DDR4 port waits for line credits
  logic ddr_l_rvalid, ddr_l_rlast;

  // RAM arbiter signals (AXI4 with burst)
  logic [31:0] ram_awaddr, ram_araddr;
  logic [7:0] ram_awlen, ram_arlen;
  logic [2:0] ram_awsize, ram_arsize;
  logic [1:0] ram_awburst, ram_arburst;
  logic [DMA_DATA_W-1:0] ram_wdata, ram_rdata;
  logic [DMA_DATA_W/8-1:0] ram_wstrb;
  logic ram_wlast, ram_rlast;
  logic [1:0] ram_bresp, ram_rresp;
  logic ram_awvalid, ram_awready, ram_wvalid, ram_wready;
  logic ram_bvalid, ram_bready, ram_arvalid, ram_arready;
  logic ram_rvalid, ram_rready;

  // MSI-X
  logic msix_valid_i, msix_ready_i;
  logic [            63:0] msix_addr_i;
  logic [            31:0] msix_data_i;
  logic                    dma_irq_req;
  logic [           127:0] tx_crdt_status;  // bridge -> pcie_status registers
  logic [           255:0] brg_rd_dbg;  // bridge host read debug -> pcie_status
  logic [            63:0] h2c_dbg;  // DMA H2C debug -> pcie_status
  logic [MSIX_NUM_VEC-1:0] msix_pending;

  //=========================================================================
  // Local reset trees
  // The R-Tile reset tree is far away and fans out to everything (incl. M20K
  // aclr pins), which failed recovery timing. Each block gets its own
  // async-assert / sync-release reset flop chain placed next to its logic.
  //=========================================================================
  logic rst_n_core, rst_n_dma, rst_n_ram, rst_n_pcie_snf, rst_n_axi_snf;

  rst_sync u_rst_core (
      .clk,
      .rst_n_in (rst_n),
      .rst_n_out(rst_n_core)
  );
  rst_sync u_rst_dma (
      .clk,
      .rst_n_in (rst_n),
      .rst_n_out(rst_n_dma)
  );
  rst_sync u_rst_ram (
      .clk,
      .rst_n_in (rst_n),
      .rst_n_out(rst_n_ram)
  );
  rst_sync u_rst_pcie_snf (
      .clk,
      .rst_n_in (rst_n),
      .rst_n_out(rst_n_pcie_snf)
  );
  rst_sync u_rst_axi_snf (
      .clk,
      .rst_n_in (rst_n),
      .rst_n_out(rst_n_axi_snf)
  );
  // ddr_test sits by the EMIF, far from u_rst_core (0x44 / 0x45 failed
  // recovery by up to 0.079 ns into its registers)
  logic rst_n_ddr;
  rst_sync u_rst_ddr (
      .clk,
      .rst_n_in (rst_n),
      .rst_n_out(rst_n_ddr)
  );

  //=========================================================================
  // PCIe-AXI Bridge
  //=========================================================================
  pcie_axi_bridge #(
      .AXI_ADDR_W(32),
      .AXI_DATA_W(64),
      .M_DATA_W  (DMA_DATA_W),
      .MAX_RD    (DMA_MAX_RD)
  ) u_bridge (
      .clk,
      .rst_n(rst_n_core),
      // PCIe interface
      .rx_st_hdr,
      .rx_st_data,
      .rx_st_sop,
      .rx_st_eop,
      .rx_st_hvalid,
      .rx_st_dvalid,
      .rx_st_bar,
      .rx_st_req,
      .rx_st_ready,
      .tx_st_hdr,
      .tx_st_data,
      .tx_st_sop,
      .tx_st_eop,
      .tx_st_hvalid,
      .tx_st_dvalid,
      .tx_st_ready,
      // Credits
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
      .link_up,
      .ltssm_state,
      // AXI Slave output (BAR access)
      .s_axi_awaddr(brg_awaddr),
      .s_axi_awvalid(brg_awvalid),
      .s_axi_awready(brg_awready),
      .s_axi_wdata(brg_wdata),
      .s_axi_wstrb(brg_wstrb),
      .s_axi_wvalid(brg_wvalid),
      .s_axi_wready(brg_wready),
      .s_axi_bresp(brg_bresp),
      .s_axi_bvalid(brg_bvalid),
      .s_axi_bready(brg_bready),
      .s_axi_araddr(brg_araddr),
      .s_axi_arvalid(brg_arvalid),
      .s_axi_arready(brg_arready),
      .s_axi_rdata(brg_rdata_mux),
      .s_axi_rresp(brg_rresp_mux),
      .s_axi_rvalid(brg_rvalid_mux),
      .s_axi_rready(brg_rready),
      // AXI Master input (DMA → host, AXI4 with burst)
      .m_axi_awaddr(dma_host_awaddr),
      .m_axi_awlen(dma_host_awlen),
      .m_axi_awuser(dma_host_awuser),
      .m_axi_awsize(dma_host_awsize),
      .m_axi_awburst(dma_host_awburst),
      .m_axi_awvalid(dma_host_awvalid),
      .m_axi_awready(dma_host_awready),
      .m_axi_wdata(dma_host_wdata),
      .m_axi_wstrb(dma_host_wstrb),
      .m_axi_wlast(dma_host_wlast),
      .m_axi_wvalid(dma_host_wvalid),
      .m_axi_wready(dma_host_wready),
      .m_axi_bresp(dma_host_bresp),
      .m_axi_bvalid(dma_host_bvalid),
      .m_axi_bready(dma_host_bready),
      .m_axi_araddr(dma_host_araddr),
      .m_axi_arlen(dma_host_arlen),
      .m_axi_aruser(dma_host_aruser),
      .m_axi_arsize(dma_host_arsize),
      .m_axi_arburst(dma_host_arburst),
      .m_axi_arvalid(dma_host_arvalid),
      .m_axi_arready(dma_host_arready),
      .m_axi_rdata(dma_host_rdata),
      .m_axi_rlast(dma_host_rlast),
      .m_axi_rresp(dma_host_rresp),
      .m_axi_rvalid(dma_host_rvalid),
      .m_axi_rready(dma_host_rready),
      // MSI-X
      .msix_valid(msix_valid_i),
      .msix_ready(msix_ready_i),
      .msix_addr(msix_addr_i),
      .msix_data(msix_data_i),
      .tx_crdt_status,
      .rd_dbg(brg_rd_dbg)
  );

  //=========================================================================
  // Global Timestamp - shared across all sniffers
  //=========================================================================
  logic [31:0] global_timestamp;
  logic        clear_timestamp;

  always_ff @(posedge clk or negedge rst_n_core) begin
    if (!rst_n_core) global_timestamp <= 0;
    else if (clear_timestamp) global_timestamp <= 0;
    else global_timestamp <= global_timestamp + 1;
  end

  //=========================================================================
  // Address Decode
  // 0x0000-0x0FFF: DMA Engine
  // 0x1000-0x1FFF: Local RAM
  // 0x2000-0x3FFF: PCIe Sniffer (8KB, 124 entries)
  // 0x4000-0x5FFF: AXI Slave Sniffer (8KB, 128 entries)
  // 0x6000-0x7FFF: AXI Master Sniffer (8KB, 256 entries)
  // 0x8000-0x8FFF: MSI-X Table + PBA (own 4KB page, as the spec recommends)
  // 0x9000-0x9FFF: DDR4 bring-up test
  // 0xA000-0xAFFF: PCIe bridge status
  // 0xB000-0xFFFF: unmapped (reads 0, writes ignored)
  // Bases and windows come from rtl/bar0_regs_pkg.sv (generated from
  // regs/bar0.rdl); the same constants feed the host header and the docs.
  //=========================================================================
  function automatic logic in_block(input logic [15:0] a, input logic [15:0] base, input int win);
    return (a >> win) == (base >> win);
  endfunction
  wire wr_to_dma = in_block(
      brg_awaddr[15:0], bar0_regs_pkg::BAR0_DMA_BASE, bar0_regs_pkg::BAR0_DMA_WIN_LOG2
  );  // 0x0xxx
  wire wr_to_ram = in_block(
      brg_awaddr[15:0], bar0_regs_pkg::BAR0_RAM_BASE, bar0_regs_pkg::BAR0_RAM_WIN_LOG2
  );  // 0x1xxx
  wire wr_to_pcie_snf = in_block(
      brg_awaddr[15:0], bar0_regs_pkg::BAR0_PCIE_SNF_BASE, bar0_regs_pkg::BAR0_PCIE_SNF_WIN_LOG2
  );  // 0x2xxx-0x3xxx
  wire wr_to_axi_slv = in_block(
      brg_awaddr[15:0],
      bar0_regs_pkg::BAR0_AXI_SNF_SLV_BASE,
      bar0_regs_pkg::BAR0_AXI_SNF_SLV_WIN_LOG2
  );  // 0x4xxx-0x5xxx
  wire wr_to_axi_mst = in_block(
      brg_awaddr[15:0],
      bar0_regs_pkg::BAR0_AXI_SNF_MST_BASE,
      bar0_regs_pkg::BAR0_AXI_SNF_MST_WIN_LOG2
  );  // 0x6xxx-0x7xxx
  wire wr_to_msix = in_block(
      brg_awaddr[15:0], bar0_regs_pkg::BAR0_MSIX_BASE, bar0_regs_pkg::BAR0_MSIX_WIN_LOG2
  );  // 0x8xxx
  wire wr_to_ddr = in_block(
      brg_awaddr[15:0], bar0_regs_pkg::BAR0_DDR_BASE, bar0_regs_pkg::BAR0_DDR_WIN_LOG2
  );  // 0x9xxx
  wire wr_to_pstat = in_block(
      brg_awaddr[15:0], bar0_regs_pkg::BAR0_PSTAT_BASE, bar0_regs_pkg::BAR0_PSTAT_WIN_LOG2
  );  // 0xAxxx

  wire rd_to_dma = in_block(
      brg_araddr[15:0], bar0_regs_pkg::BAR0_DMA_BASE, bar0_regs_pkg::BAR0_DMA_WIN_LOG2
  );  // 0x0xxx
  wire rd_to_ram = in_block(
      brg_araddr[15:0], bar0_regs_pkg::BAR0_RAM_BASE, bar0_regs_pkg::BAR0_RAM_WIN_LOG2
  );  // 0x1xxx
  wire rd_to_pcie_snf = in_block(
      brg_araddr[15:0], bar0_regs_pkg::BAR0_PCIE_SNF_BASE, bar0_regs_pkg::BAR0_PCIE_SNF_WIN_LOG2
  );  // 0x2xxx-0x3xxx
  wire rd_to_axi_slv = in_block(
      brg_araddr[15:0],
      bar0_regs_pkg::BAR0_AXI_SNF_SLV_BASE,
      bar0_regs_pkg::BAR0_AXI_SNF_SLV_WIN_LOG2
  );  // 0x4xxx-0x5xxx
  wire rd_to_axi_mst = in_block(
      brg_araddr[15:0],
      bar0_regs_pkg::BAR0_AXI_SNF_MST_BASE,
      bar0_regs_pkg::BAR0_AXI_SNF_MST_WIN_LOG2
  );  // 0x6xxx-0x7xxx
  wire rd_to_msix = in_block(
      brg_araddr[15:0], bar0_regs_pkg::BAR0_MSIX_BASE, bar0_regs_pkg::BAR0_MSIX_WIN_LOG2
  );  // 0x8xxx
  wire rd_to_ddr = in_block(
      brg_araddr[15:0], bar0_regs_pkg::BAR0_DDR_BASE, bar0_regs_pkg::BAR0_DDR_WIN_LOG2
  );  // 0x9xxx
  wire rd_to_pstat = in_block(
      brg_araddr[15:0], bar0_regs_pkg::BAR0_PSTAT_BASE, bar0_regs_pkg::BAR0_PSTAT_WIN_LOG2
  );  // 0xAxxx

  //=========================================================================
  // PCIe Sniffer - 0x2000-0x3FFF (128 entries)
  //=========================================================================
  logic pcie_snf_arready, pcie_snf_rvalid;
  logic [63:0] pcie_snf_rdata;
  logic pcie_snf_awready, pcie_snf_wready, pcie_snf_bvalid;

  // Clear timestamp when any sniffer is cleared
  wire pcie_clear = wr_to_pcie_snf && brg_awvalid && brg_wvalid && brg_wdata[2];
  wire axi_slv_clear = wr_to_axi_slv && brg_awvalid && brg_wvalid && brg_wdata[2];
  wire axi_mst_clear = wr_to_axi_mst && brg_awvalid && brg_wvalid && brg_wdata[2];
  assign clear_timestamp = pcie_clear || axi_slv_clear || axi_mst_clear;

  pcie_sniffer #(
      .DEPTH(124)  // 0x100 + 124 x 64 B = 8 KB, the whole window
  ) u_pcie_sniffer (
      .clk,
      .rst_n(rst_n_pcie_snf),
      .global_timestamp,
      // RX/TX paths
      .rx_st_hdr,
      .rx_st_data,
      .rx_st_sop,
      .rx_st_eop,
      .rx_st_hvalid,
      .rx_st_dvalid,
      .rx_st_bar,
      .rx_st_ready,
      .tx_st_hdr,
      .tx_st_data(tx_st_data[255:0]),  // trace keeps the first 32 B
      .tx_st_sop,
      .tx_st_eop,
      .tx_st_hvalid,
      .tx_st_dvalid,
      .tx_st_ready,
      // AXI interface
      .axi_araddr(brg_araddr[12:0]),
      .axi_arvalid(brg_arvalid && rd_to_pcie_snf),
      .axi_arready(pcie_snf_arready),
      .axi_rdata(pcie_snf_rdata),
      .axi_rvalid(pcie_snf_rvalid),
      .axi_rready(slv_rready),
      .axi_awaddr(brg_awaddr[12:0]),
      .axi_wdata(brg_wdata),
      .axi_awvalid(brg_awvalid && wr_to_pcie_snf),
      .axi_wvalid(brg_wvalid && wr_to_pcie_snf),
      .axi_awready(pcie_snf_awready),
      .axi_wready(pcie_snf_wready),
      .axi_bvalid(pcie_snf_bvalid),
      .axi_bready(brg_bready)
  );

  //=========================================================================
  // AXI Slave Sniffer - 0x3000-0x37FF (BAR access trace)
  //=========================================================================
  // AXI Slave Sniffer - 0x4000-0x5FFF (BAR access trace)
  //=========================================================================
  logic axi_slv_arready, axi_slv_rvalid;
  logic [63:0] axi_slv_rdata;
  logic axi_slv_awready, axi_slv_wready, axi_slv_bvalid;

  axi_sniffer #(
      .DEPTH(128)
  ) u_axi_slave_sniffer (
      .clk,
      .rst_n      (rst_n_axi_snf),
      .global_timestamp,
      // Snoop bridge AXI bus (AXI-Lite, no burst - tie off)
      .axi_awaddr (brg_awaddr),
      .axi_awlen  (8'd0),                          // Single beat
      .axi_awvalid(brg_awvalid),
      .axi_awready(brg_awready),
      .axi_wdata  (brg_wdata),
      .axi_wstrb  (brg_wstrb),
      .axi_wlast  (1'b1),                          // Always last
      .axi_wvalid (brg_wvalid),
      .axi_wready (brg_wready),
      .axi_bresp  (brg_bresp),
      .axi_bvalid (brg_bvalid),
      .axi_bready (brg_bready),
      .axi_araddr (brg_araddr),
      .axi_arlen  (8'd0),                          // Single beat
      .axi_arvalid(brg_arvalid),
      .axi_arready(brg_arready),
      .axi_rdata  (brg_rdata_mux),
      .axi_rresp  (brg_rresp_mux),
      .axi_rlast  (1'b1),                          // Always last
      .axi_rvalid (brg_rvalid_mux),
      .axi_rready (brg_rready),
      // Control interface
      .s_araddr   (brg_araddr[12:0]),
      .s_arvalid  (brg_arvalid && rd_to_axi_slv),
      .s_arready  (axi_slv_arready),
      .s_rdata    (axi_slv_rdata),
      .s_rvalid   (axi_slv_rvalid),
      .s_rready   (slv_rready),
      .s_awaddr   (brg_awaddr[12:0]),
      .s_wdata    (brg_wdata),
      .s_awvalid  (brg_awvalid && wr_to_axi_slv),
      .s_wvalid   (brg_wvalid && wr_to_axi_slv),
      .s_awready  (axi_slv_awready),
      .s_wready   (axi_slv_wready),
      .s_bvalid   (axi_slv_bvalid),
      .s_bready   (brg_bready)
  );

  //=========================================================================
  // AXI Master Sniffer - 0x6000-0x7FFF (DMA to host trace)
  //=========================================================================
  logic axi_mst_arready, axi_mst_rvalid;
  logic [63:0] axi_mst_rdata;
  logic axi_mst_awready, axi_mst_wready, axi_mst_bvalid;

  // 254: the most that fit the 8 KB window (256 left entries 254-255
  // unreadable, docs 8.6.1)
  axi_sniffer #(
      .DEPTH(254)
  ) u_axi_master_sniffer (
      .clk,
      .rst_n(rst_n_axi_snf),
      .global_timestamp,
      // Snoop DMA -> host AXI bus (AXI4 with burst)
      .axi_awaddr(dma_host_awaddr[31:0]),
      .axi_awlen(dma_host_awlen),
      .axi_awvalid(dma_host_awvalid),
      .axi_awready(dma_host_awready),
      .axi_wdata(dma_host_wdata[63:0]),  // lowest lane only
      .axi_wstrb(dma_host_wstrb[7:0]),
      .axi_wlast(dma_host_wlast),
      .axi_wvalid(dma_host_wvalid),
      .axi_wready(dma_host_wready),
      .axi_bresp(dma_host_bresp),
      .axi_bvalid(dma_host_bvalid),
      .axi_bready(dma_host_bready),
      .axi_araddr(dma_host_araddr[31:0]),
      .axi_arlen(dma_host_arlen),
      .axi_arvalid(dma_host_arvalid),
      .axi_arready(dma_host_arready),
      .axi_rdata(dma_host_rdata[63:0]),
      .axi_rresp(dma_host_rresp),
      .axi_rlast(dma_host_rlast),
      .axi_rvalid(dma_host_rvalid),
      .axi_rready(dma_host_rready),
      // Control interface
      .s_araddr(brg_araddr[12:0]),
      .s_arvalid(brg_arvalid && rd_to_axi_mst),
      .s_arready(axi_mst_arready),
      .s_rdata(axi_mst_rdata),
      .s_rvalid(axi_mst_rvalid),
      .s_rready(slv_rready),
      .s_awaddr(brg_awaddr[12:0]),
      .s_wdata(brg_wdata),
      .s_awvalid(brg_awvalid && wr_to_axi_mst),
      .s_wvalid(brg_wvalid && wr_to_axi_mst),
      .s_awready(axi_mst_awready),
      .s_wready(axi_mst_wready),
      .s_bvalid(axi_mst_bvalid),
      .s_bready(brg_bready)
  );

  //=========================================================================
  // DMA Engine routes
  //=========================================================================
  assign dma_s_awaddr = brg_awaddr;
  assign dma_s_wdata = brg_wdata;
  assign dma_s_wstrb = brg_wstrb;
  assign dma_s_awvalid = brg_awvalid && wr_to_dma;
  assign dma_s_wvalid = brg_wvalid && wr_to_dma;
  assign dma_s_bready = brg_bready;
  assign dma_s_araddr = brg_araddr;
  assign dma_s_arvalid = brg_arvalid && rd_to_dma;
  assign dma_s_rready = slv_rready;

  //=========================================================================
  // RAM routes
  //=========================================================================
  assign ram_bar_awaddr = brg_awaddr;
  assign ram_bar_wdata = brg_wdata;
  assign ram_bar_wstrb = brg_wstrb;
  assign ram_bar_awvalid = brg_awvalid && wr_to_ram;
  assign ram_bar_wvalid = brg_wvalid && wr_to_ram;
  assign ram_bar_bready = brg_bready;
  assign ram_bar_araddr = brg_araddr;
  assign ram_bar_arvalid = brg_arvalid && rd_to_ram;
  assign ram_bar_rready = slv_rready;

  //=========================================================================
  // MSI-X Table + PBA - 0x8000-0x8FFF
  //=========================================================================
  logic msix_awready, msix_wready, msix_bvalid;
  logic msix_arready, msix_rvalid;
  logic [63:0] msix_rdata;
  logic [1:0] msix_bresp, msix_rresp;

  // Unmapped space (0xB000-0xFFFF): accept and complete with zero data so
  // a stray host access cannot stall the bridge.
  wire unmapped_wr = !(wr_to_dma || wr_to_ram || wr_to_pcie_snf || wr_to_axi_slv ||
                       wr_to_axi_mst || wr_to_msix || wr_to_ddr || wr_to_pstat);
  wire unmapped_rd = !(rd_to_dma || rd_to_ram || rd_to_pcie_snf || rd_to_axi_slv ||
                       rd_to_axi_mst || rd_to_msix || rd_to_ddr || rd_to_pstat);
  logic unmapped_bvalid, unmapped_rvalid;

  always_ff @(posedge clk or negedge rst_n_core) begin
    if (!rst_n_core) begin
      unmapped_bvalid <= 1'b0;
      unmapped_rvalid <= 1'b0;
    end else begin
      if (brg_awvalid && brg_wvalid && unmapped_wr && !unmapped_bvalid) unmapped_bvalid <= 1'b1;
      else if (unmapped_bvalid && brg_bready) unmapped_bvalid <= 1'b0;
      if (brg_arvalid && unmapped_rd && !unmapped_rvalid) unmapped_rvalid <= 1'b1;
      else if (unmapped_rvalid && slv_rready) unmapped_rvalid <= 1'b0;
    end
  end

  //=========================================================================
  // PCIe bridge status - 0xA000-0xAFFF (TX credits, read-only)
  //=========================================================================
  logic pstat_awready, pstat_wready, pstat_bvalid;
  logic pstat_arready, pstat_rvalid;
  logic [63:0] pstat_rdata;
  logic [1:0] pstat_bresp, pstat_rresp;

  pcie_status #(
      .MAX_RD(DMA_MAX_RD)
  ) u_pcie_status (
      .clk,
      .rst_n(rst_n_core),
      .tx_crdt_status,
      .rd_dbg(brg_rd_dbg),
      .h2c_dbg,
      .rx_fifo_ovf,
      .s_axi_awaddr(brg_awaddr[11:0]),
      .s_axi_awvalid(brg_awvalid && wr_to_pstat),
      .s_axi_awready(pstat_awready),
      .s_axi_wdata(brg_wdata),
      .s_axi_wstrb(brg_wstrb),
      .s_axi_wvalid(brg_wvalid && wr_to_pstat),
      .s_axi_wready(pstat_wready),
      .s_axi_bresp(pstat_bresp),
      .s_axi_bvalid(pstat_bvalid),
      .s_axi_bready(brg_bready),
      .s_axi_araddr(brg_araddr[11:0]),
      .s_axi_arvalid(brg_arvalid && rd_to_pstat),
      .s_axi_arready(pstat_arready),
      .s_axi_rdata(pstat_rdata),
      .s_axi_rresp(pstat_rresp),
      .s_axi_rvalid(pstat_rvalid),
      .s_axi_rready(slv_rready)
  );

  msix_table #(
      .NUM_VEC(MSIX_NUM_VEC)
  ) u_msix (
      .clk,
      .rst_n(rst_n_core),
      .s_axi_awaddr(brg_awaddr[11:0]),
      .s_axi_awvalid(brg_awvalid && wr_to_msix),
      .s_axi_awready(msix_awready),
      .s_axi_wdata(brg_wdata),
      .s_axi_wstrb(brg_wstrb),
      .s_axi_wvalid(brg_wvalid && wr_to_msix),
      .s_axi_wready(msix_wready),
      .s_axi_bresp(msix_bresp),
      .s_axi_bvalid(msix_bvalid),
      .s_axi_bready(brg_bready),
      .s_axi_araddr(brg_araddr[11:0]),
      .s_axi_arvalid(brg_arvalid && rd_to_msix),
      .s_axi_arready(msix_arready),
      .s_axi_rdata(msix_rdata),
      .s_axi_rresp(msix_rresp),
      .s_axi_rvalid(msix_rvalid),
      .s_axi_rready(slv_rready),
      // Vector 0: DMA done (when ctrl.irq_en is set); 1-3 reserved
      .irq(MSIX_NUM_VEC'(dma_irq_req)),
      .msix_valid(msix_valid_i),
      .msix_ready(msix_ready_i),
      .msix_addr(msix_addr_i),
      .msix_data(msix_data_i),
      .pending(msix_pending)
  );

  //=========================================================================
  // DDR4 bring-up test - 0x9000-0x9FFF (docs/4-ddr4/spec.md)
  //=========================================================================
  logic ddr_awready, ddr_wready, ddr_bvalid;
  logic ddr_arready, ddr_rvalid;
  logic [63:0] ddr_rdata;
  logic [1:0] ddr_bresp, ddr_rresp;

  ddr_test #(
      .DW(DMA_DATA_W)
  ) u_ddr_test (
      .clk,
      .rst_n(rst_n_ddr),
      .s_axi_awaddr(brg_awaddr[11:0]),
      .s_axi_awvalid(brg_awvalid && wr_to_ddr),
      .s_axi_awready(ddr_awready),
      .s_axi_wdata(brg_wdata),
      .s_axi_wstrb(brg_wstrb),
      .s_axi_wvalid(brg_wvalid && wr_to_ddr),
      .s_axi_wready(ddr_wready),
      .s_axi_bresp(ddr_bresp),
      .s_axi_bvalid(ddr_bvalid),
      .s_axi_bready(brg_bready),
      .s_axi_araddr(brg_araddr[11:0]),
      .s_axi_arvalid(brg_arvalid && rd_to_ddr),
      .s_axi_arready(ddr_arready),
      .s_axi_rdata(ddr_rdata),
      .s_axi_rresp(ddr_rresp),
      .s_axi_rvalid(ddr_rvalid),
      .s_axi_rready(slv_rready),
      .s_dma_awaddr(loc_awaddr),
      .s_dma_awlen(loc_awlen),
      .s_dma_awvalid(loc_awvalid && aw_ddr),
      .s_dma_awready(ddr_l_awready),
      .s_dma_wdata(loc_wdata),
      .s_dma_wstrb(loc_wstrb),
      .s_dma_wlast(loc_wlast),
      .s_dma_wvalid(loc_wvalid && w_ddr),
      .s_dma_wready(ddr_l_wready),
      .s_dma_bresp(ddr_l_bresp),
      .s_dma_bvalid(ddr_l_bvalid),
      .s_dma_bready(loc_bready && w_ddr),
      .s_dma_araddr(loc_araddr),
      .s_dma_arlen(loc_arlen),
      .s_dma_arvalid(loc_arvalid && ar_ddr),
      .s_dma_arready(ddr_l_arready),
      .s_dma_rdata(ddr_l_rdata),
      .s_dma_rresp(ddr_l_rresp),
      .s_dma_rlast(ddr_l_rlast),
      .s_dma_rvalid(ddr_l_rvalid),
      .s_dma_rready(src_rready && r_ddr),
      .s_dma_line_wait(ddr_line_wait),
      .pll_locked(ddr_pll_locked),
      .local_reset_done(ddr_local_reset_done),
      .local_cal_success(ddr_local_cal_success),
      .local_cal_fail(ddr_local_cal_fail),
      .afi_clk,
      .afi_reset_n,
      .afi_cal_success,
      .afi_cal_fail,
      .afi_wlat,
      .afi_cal_req,
      .afi_addr,
      .afi_ba,
      .afi_bg,
      .afi_cke,
      .afi_cs_n,
      .afi_act_n,
      .afi_odt,
      .afi_rst_n,
      .afi_dm_n,
      .afi_dqs_burst,
      .afi_wdata_valid,
      .afi_wdata,
      .afi_rdata_en_full,
      .afi_rdata,
      .afi_rdata_valid
  );

  //=========================================================================
  // Response mux - simple priority: DMA > RAM > PCIe snf > AXI slv > AXI mst
  //                > MSI-X
  //=========================================================================
  assign brg_awready = wr_to_dma      ? dma_s_awready :
                         wr_to_ram      ? ram_bar_awready :
                         wr_to_pcie_snf ? pcie_snf_awready :
                         wr_to_axi_slv  ? axi_slv_awready :
                         wr_to_axi_mst  ? axi_mst_awready :
                         wr_to_msix     ? msix_awready :
                         wr_to_ddr      ? ddr_awready :
                         wr_to_pstat    ? pstat_awready : 1'b1;

  assign brg_wready  = wr_to_dma      ? dma_s_wready :
                         wr_to_ram      ? ram_bar_wready :
                         wr_to_pcie_snf ? pcie_snf_wready :
                         wr_to_axi_slv  ? axi_slv_wready :
                         wr_to_axi_mst  ? axi_mst_wready :
                         wr_to_msix     ? msix_wready :
                         wr_to_ddr      ? ddr_wready :
                         wr_to_pstat    ? pstat_wready : 1'b1;

  assign brg_bvalid  = dma_s_bvalid | ram_bar_bvalid | pcie_snf_bvalid | axi_slv_bvalid | axi_mst_bvalid |
                       msix_bvalid | ddr_bvalid | pstat_bvalid | unmapped_bvalid;
  assign brg_bresp = dma_s_bvalid   ? dma_s_bresp :
                     ram_bar_bvalid ? ram_bar_bresp :
                     msix_bvalid    ? msix_bresp :
                     ddr_bvalid     ? ddr_bresp :
                     pstat_bvalid   ? pstat_bresp : 2'b00;

  assign brg_arready = rd_to_dma      ? dma_s_arready :
                         rd_to_ram      ? ram_bar_arready :
                         rd_to_pcie_snf ? pcie_snf_arready :
                         rd_to_axi_slv  ? axi_slv_arready :
                         rd_to_axi_mst  ? axi_mst_arready :
                         rd_to_msix     ? msix_arready :
                         rd_to_ddr      ? ddr_arready :
                         rd_to_pstat    ? pstat_arready : 1'b1;

  // Read-data return path is registered: the slaves sit far from the bridge
  // so a combinational mux -> bridge path does not close at 500 MHz.
  // One-entry register stage; slaves are only ready while it is empty.
  wire         rsp_any_valid = dma_s_rvalid | ram_bar_rvalid | pcie_snf_rvalid | axi_slv_rvalid | axi_mst_rvalid |
                               msix_rvalid | ddr_rvalid | pstat_rvalid | unmapped_rvalid;

  wire  [63:0] rsp_rdata_comb = dma_s_rvalid     ? dma_s_rdata :
                                ram_bar_rvalid   ? ram_bar_rdata :
                                pcie_snf_rvalid  ? pcie_snf_rdata :
                                axi_slv_rvalid   ? axi_slv_rdata :
                                axi_mst_rvalid   ? axi_mst_rdata :
                                msix_rvalid      ? msix_rdata :
                                ddr_rvalid       ? ddr_rdata :
                                pstat_rvalid     ? pstat_rdata : 64'h0;

  wire [1:0] rsp_rresp_comb = dma_s_rvalid   ? dma_s_rresp :
                              ram_bar_rvalid ? ram_bar_rresp :
                              msix_rvalid    ? msix_rresp :
                              ddr_rvalid     ? ddr_rresp :
                              pstat_rvalid   ? pstat_rresp : 2'b00;

  always_ff @(posedge clk or negedge rst_n_core) begin
    if (!rst_n_core) begin
      brg_rvalid_mux <= 1'b0;
      brg_rdata_mux  <= 64'b0;
      brg_rresp_mux  <= 2'b00;
    end else if (!brg_rvalid_mux) begin
      // Empty: capture a slave response (slaves see slv_rready = 1)
      brg_rvalid_mux <= rsp_any_valid;
      brg_rdata_mux  <= rsp_rdata_comb;
      brg_rresp_mux  <= rsp_rresp_comb;
    end else if (brg_rready) begin
      brg_rvalid_mux <= 1'b0;
    end
  end

  assign slv_rready = !brg_rvalid_mux;

  //=========================================================================
  // DMA Engine
  //=========================================================================
  dma_engine #(
      .DW(DMA_DATA_W),
      .MAX_RD(DMA_MAX_RD)
  ) u_dma (
      .clk,
      .rst_n(rst_n_dma),
      // Control registers
      .s_axi_awaddr(dma_s_awaddr),
      .s_axi_awvalid(dma_s_awvalid),
      .s_axi_awready(dma_s_awready),
      .s_axi_wdata(dma_s_wdata),
      .s_axi_wstrb(dma_s_wstrb),
      .s_axi_wvalid(dma_s_wvalid),
      .s_axi_wready(dma_s_wready),
      .s_axi_bresp(dma_s_bresp),
      .s_axi_bvalid(dma_s_bvalid),
      .s_axi_bready(dma_s_bready),
      .s_axi_araddr(dma_s_araddr),
      .s_axi_arvalid(dma_s_arvalid),
      .s_axi_arready(dma_s_arready),
      .s_axi_rdata(dma_s_rdata),
      .s_axi_rresp(dma_s_rresp),
      .s_axi_rvalid(dma_s_rvalid),
      .s_axi_rready(dma_s_rready),
      // Local RAM (AXI4 with burst)
      .m_local_awaddr(loc_awaddr),
      .m_local_awlen(loc_awlen),
      .m_local_awsize(loc_awsize),
      .m_local_awburst(loc_awburst),
      .m_local_awvalid(loc_awvalid),
      .m_local_awready(loc_awready),
      .m_local_wdata(loc_wdata),
      .m_local_wstrb(loc_wstrb),
      .m_local_wlast(loc_wlast),
      .m_local_wvalid(loc_wvalid),
      .m_local_wready(loc_wready),
      .m_local_bresp(loc_bresp),
      .m_local_bvalid(loc_bvalid),
      .m_local_bready(loc_bready),
      .m_local_araddr(loc_araddr),
      .m_local_arlen(loc_arlen),
      .m_local_arsize(loc_arsize),
      .m_local_arburst(loc_arburst),
      .m_local_arvalid(loc_arvalid),
      .m_local_arready(loc_arready),
      .m_local_rdata(loc_rdata),
      .m_local_rlast(loc_rlast),
      .m_local_rresp(loc_rresp),
      .m_local_rvalid(loc_rvalid),
      .m_local_rready(loc_rready),
      // Host memory (AXI4 with burst)
      .m_host_awaddr(dma_host_awaddr),
      .m_host_awlen(dma_host_awlen),
      .m_host_awuser(dma_host_awuser),
      .m_host_awsize(dma_host_awsize),
      .m_host_awburst(dma_host_awburst),
      .m_host_awvalid(dma_host_awvalid),
      .m_host_awready(dma_host_awready),
      .m_host_wdata(dma_host_wdata),
      .m_host_wstrb(dma_host_wstrb),
      .m_host_wlast(dma_host_wlast),
      .m_host_wvalid(dma_host_wvalid),
      .m_host_wready(dma_host_wready),
      .m_host_bresp(dma_host_bresp),
      .m_host_bvalid(dma_host_bvalid),
      .m_host_bready(dma_host_bready),
      .m_host_araddr(dma_host_araddr),
      .m_host_arlen(dma_host_arlen),
      .m_host_aruser(dma_host_aruser),
      .m_host_arsize(dma_host_arsize),
      .m_host_arburst(dma_host_arburst),
      .m_host_arvalid(dma_host_arvalid),
      .m_host_arready(dma_host_arready),
      .m_host_rdata(dma_host_rdata),
      .m_host_rlast(dma_host_rlast),
      .m_host_rresp(dma_host_rresp),
      .m_host_rvalid(dma_host_rvalid),
      .m_host_rready(dma_host_rready),
      // IRQ
      .irq_req(dma_irq_req),
      .h2c_dbg,
      .ddr_line_wait
  );

  //=========================================================================
  // DMA local port split: local address bit 33 -> DDR4 (ddr_test), else
  // local RAM (through the arbiter below). The target of the W / B and R
  // channels is kept from the address handshake until B / the last R beat
  // (the engine runs one local transaction at a time).
  //=========================================================================
  assign aw_ddr = loc_awaddr[33];
  assign ar_ddr = loc_araddr[33];
  always_ff @(posedge clk or negedge rst_n_ram) begin
    if (!rst_n_ram) begin
      w_ddr <= 1'b0;
      r_ddr <= 1'b0;
    end else begin
      if (loc_awvalid && loc_awready) w_ddr <= aw_ddr;
      if (loc_arvalid && loc_arready) r_ddr <= ar_ddr;
    end
  end

  assign dma_local_awaddr = loc_awaddr[31:0];
  assign dma_local_awlen = loc_awlen;
  assign dma_local_awsize = loc_awsize;
  assign dma_local_awburst = loc_awburst;
  assign dma_local_awvalid = loc_awvalid && !aw_ddr;
  assign dma_local_wdata = loc_wdata;
  assign dma_local_wstrb = loc_wstrb;
  assign dma_local_wlast = loc_wlast;
  assign dma_local_wvalid = loc_wvalid && !w_ddr;
  assign dma_local_bready = loc_bready && !w_ddr;
  assign dma_local_araddr = loc_araddr[31:0];
  assign dma_local_arlen = loc_arlen;
  assign dma_local_arsize = loc_arsize;
  assign dma_local_arburst = loc_arburst;
  assign dma_local_arvalid = loc_arvalid && !ar_ddr;
  assign dma_local_rready = src_rready && !r_ddr;

  assign loc_awready = aw_ddr ? ddr_l_awready : dma_local_awready;
  assign loc_wready = w_ddr ? ddr_l_wready : dma_local_wready;
  assign loc_bvalid = w_ddr ? ddr_l_bvalid : dma_local_bvalid;
  assign loc_bresp = w_ddr ? ddr_l_bresp : dma_local_bresp;
  assign loc_arready = ar_ddr ? ddr_l_arready : dma_local_arready;
  // R channel register slice between the split and the DMA engine
  // (timing: the RAM / DDR read data mux feeds a register, not the engine's
  // block RAM). Output register + skid entry keep one beat per cycle.
  wire src_rvalid = r_ddr ? ddr_l_rvalid : dma_local_rvalid;
  wire [DMA_DATA_W-1:0] src_rdata = r_ddr ? ddr_l_rdata : dma_local_rdata;
  wire src_rlast = r_ddr ? ddr_l_rlast : dma_local_rlast;
  wire [1:0] src_rresp = r_ddr ? ddr_l_rresp : dma_local_rresp;
  logic rs_v, sk_v;
  logic rs_last, sk_last;
  logic [1:0] rs_resp, sk_resp;
  logic [DMA_DATA_W-1:0] rs_data, sk_data;
  assign src_rready = !sk_v;
  wire src_fire = src_rvalid && src_rready;
  wire out_fire = rs_v && loc_rready;
  // Source beat into the output register (else into the skid entry)
  wire to_rs = src_fire && (!rs_v || out_fire);
  always_ff @(posedge clk or negedge rst_n_ram) begin
    if (!rst_n_ram) begin
      rs_v <= 1'b0;
      sk_v <= 1'b0;
    end else begin
      if (out_fire) rs_v <= sk_v;
      if (out_fire && sk_v) sk_v <= 1'b0;
      if (to_rs) rs_v <= 1'b1;
      else if (src_fire) sk_v <= 1'b1;
    end
  end
  always_ff @(posedge clk) begin
    if (out_fire && sk_v) begin
      rs_data <= sk_data;
      rs_last <= sk_last;
      rs_resp <= sk_resp;
    end
    if (to_rs) begin
      rs_data <= src_rdata;
      rs_last <= src_rlast;
      rs_resp <= src_rresp;
    end
    // Skid entry: loads while empty (only used once sk_v is set by a beat
    // of that cycle), so its enable is the sk_v register, not the source
    // valid (timing: ddr_axi rvalid -> sk_data enable, 0x3A -6 ps)
    if (!sk_v) begin
      sk_data <= src_rdata;
      sk_last <= src_rlast;
      sk_resp <= src_rresp;
    end
  end
  assign loc_rvalid = rs_v;
  assign loc_rdata  = rs_data;
  assign loc_rlast  = rs_last;
  assign loc_rresp  = rs_resp;

  //=========================================================================
  // RAM Arbiter - BAR and DMA both access local RAM (inline)
  //=========================================================================
  logic arb_busy, arb_owner;  // 0=BAR, 1=DMA

  always_ff @(posedge clk or negedge rst_n_ram) begin
    if (!rst_n_ram) begin
      arb_busy  <= 0;
      arb_owner <= 0;
    end else if (!arb_busy) begin
      if (ram_bar_awvalid || ram_bar_arvalid) begin
        arb_busy  <= 1;
        arb_owner <= 0;
      end else if (dma_local_awvalid || dma_local_arvalid) begin
        arb_busy  <= 1;
        arb_owner <= 1;
      end
    end else begin
      // Release on write response or last read beat
      if (arb_owner == 0 && ((ram_bar_bvalid && ram_bar_bready) || (ram_bar_rvalid && ram_bar_rready)))
        arb_busy <= 0;
      // For DMA, wait for B or RLAST
      if (arb_owner == 1 && ((dma_local_bvalid && dma_local_bready) || (dma_local_rvalid && dma_local_rready && dma_local_rlast)))
        arb_busy <= 0;
    end
  end

  // Mux to RAM (AXI4 with burst)
  assign ram_awaddr  = arb_owner ? dma_local_awaddr : ram_bar_awaddr;
  assign ram_awlen   = arb_owner ? dma_local_awlen : 8'd0;  // BAR access is single beat
  assign ram_awsize  = arb_owner ? dma_local_awsize : 3'd3;  // 8 bytes (ignored)
  assign ram_awburst = arb_owner ? dma_local_awburst : 2'b01;  // INCR
  assign ram_awvalid = arb_owner ? dma_local_awvalid : ram_bar_awvalid;
  // BAR access is one QW: replicated on all lanes, strobes on its lane; the
  // read lane is captured with the BAR read address
  wire  [5:0] bar_wlane = 6'((ram_bar_awaddr >> 3) & 32'(DQ - 1));
  logic [5:0] bar_rlane;
  always_ff @(posedge clk or negedge rst_n_ram) begin
    if (!rst_n_ram) bar_rlane <= '0;
    else if (ram_bar_arvalid && ram_bar_arready)
      bar_rlane <= 6'((ram_bar_araddr >> 3) & 32'(DQ - 1));
  end
  assign ram_wdata = arb_owner ? dma_local_wdata : {DQ{ram_bar_wdata}};
  assign ram_wstrb = arb_owner ? dma_local_wstrb :
      ((DMA_DATA_W / 8)'(ram_bar_wstrb) << (bar_wlane * 8));
  assign ram_wlast = arb_owner ? dma_local_wlast : 1'b1;  // BAR access is always last
  assign ram_wvalid = arb_owner ? dma_local_wvalid : ram_bar_wvalid;
  assign ram_bready = arb_owner ? dma_local_bready : ram_bar_bready;
  assign ram_araddr = arb_owner ? dma_local_araddr : ram_bar_araddr;
  assign ram_arlen = arb_owner ? dma_local_arlen : 8'd0;  // BAR access is single beat
  assign ram_arsize = arb_owner ? dma_local_arsize : 3'd3;  // 8 bytes
  assign ram_arburst = arb_owner ? dma_local_arburst : 2'b01;  // INCR
  assign ram_arvalid = arb_owner ? dma_local_arvalid : ram_bar_arvalid;
  assign ram_rready = arb_owner ? dma_local_rready : ram_bar_rready;

  // Response back to requesters
  assign ram_bar_awready = !arb_owner && ram_awready;
  assign ram_bar_wready = !arb_owner && ram_wready;
  assign ram_bar_bresp = ram_bresp;
  assign ram_bar_bvalid = !arb_owner && ram_bvalid;
  assign ram_bar_arready = !arb_owner && ram_arready;
  assign ram_bar_rdata = ram_rdata[bar_rlane*64+:64];
  assign ram_bar_rresp = ram_rresp;
  assign ram_bar_rvalid = !arb_owner && ram_rvalid;

  assign dma_local_awready = arb_owner && ram_awready;
  assign dma_local_wready = arb_owner && ram_wready;
  assign dma_local_bresp = ram_bresp;
  assign dma_local_bvalid = arb_owner && ram_bvalid;
  assign dma_local_arready = arb_owner && ram_arready;
  assign dma_local_rdata = ram_rdata;
  assign dma_local_rlast = ram_rlast;
  assign dma_local_rresp = ram_rresp;
  assign dma_local_rvalid = arb_owner && ram_rvalid;

  //=========================================================================
  // Local RAM (4KB) - AXI4 with burst support
  //=========================================================================
  axi_ram #(
      .DEPTH (4096 / (DMA_DATA_W / 8)),
      .ADDR_W(12),
      .DATA_W(DMA_DATA_W)
  ) u_ram (
      .clk,
      .rst_n(rst_n_ram),
      .s_axi_awaddr(ram_awaddr[11:0]),
      .s_axi_awlen(ram_awlen),
      .s_axi_awsize(ram_awsize),
      .s_axi_awburst(ram_awburst),
      .s_axi_awvalid(ram_awvalid),
      .s_axi_awready(ram_awready),
      .s_axi_wdata(ram_wdata),
      .s_axi_wstrb(ram_wstrb),
      .s_axi_wlast(ram_wlast),
      .s_axi_wvalid(ram_wvalid),
      .s_axi_wready(ram_wready),
      .s_axi_bresp(ram_bresp),
      .s_axi_bvalid(ram_bvalid),
      .s_axi_bready(ram_bready),
      .s_axi_araddr(ram_araddr[11:0]),
      .s_axi_arlen(ram_arlen),
      .s_axi_arsize(ram_arsize),
      .s_axi_arburst(ram_arburst),
      .s_axi_arvalid(ram_arvalid),
      .s_axi_arready(ram_arready),
      .s_axi_rdata(ram_rdata),
      .s_axi_rlast(ram_rlast),
      .s_axi_rresp(ram_rresp),
      .s_axi_rvalid(ram_rvalid),
      .s_axi_rready(ram_rready)
  );

endmodule


//-----------------------------------------------------------------------------
// rst_sync - async-assert, synchronous-release reset
// dont_merge/preserve keep one chain per consumer so each stays local.
//-----------------------------------------------------------------------------
module rst_sync #(
    parameter int STAGES = 3
) (
    input  logic clk,
    input  logic rst_n_in,
    output logic rst_n_out
);
  (* preserve, dont_merge *) logic [STAGES-1:0] sr;

  always_ff @(posedge clk or negedge rst_n_in) begin
    if (!rst_n_in) sr <= '0;
    else sr <= {sr[STAGES-2:0], 1'b1};
  end

  assign rst_n_out = sr[STAGES-1];
endmodule
