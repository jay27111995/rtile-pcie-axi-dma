//-----------------------------------------------------------------------------
// axi_bridge_hw.sv - Qsys wrapper for top
//
// Adapts R-Tile 4-segment Avalon-ST interface to our single-segment design.
// RX: rx_seg_fifo accepts all 4 segments (readyLatency 27) and feeds the
// core one segment beat at a time (multi-segment TLPs as consecutive beats).
// TX: TLPs of up to 512 B as 1024-bit beats on segments 0..3 (tx_rl_adapter).
// DMA datapath width: `DMA_DATA_W (64..1024, default 512), set per build by
// build_fpga.sh (VERILOG_MACRO) or +define+ in simulation.
//-----------------------------------------------------------------------------
`timescale 1ps/1ps
`default_nettype none
`ifndef DMA_DATA_W
`define DMA_DATA_W 512
`endif

module axi_bridge_hw (
    input  wire          Clk_i,
    input  wire          Rstn_i,

    //-------------------------------------------------------------------------
    // RX Avalon-ST (4 segments, from R-Tile)
    //-------------------------------------------------------------------------
    input  wire [255:0]  rx_st0_payload_i,
    input  wire          rx_st0_sop_i,
    input  wire          rx_st0_eop_i,
    input  wire          rx_st0_dvalid_i,
    input  wire [2:0]    rx_st0_empty_i,
    output logic         rx_st_ready_o,

    input  wire [255:0]  rx_st1_payload_i,
    input  wire          rx_st1_sop_i,
    input  wire          rx_st1_eop_i,
    input  wire          rx_st1_dvalid_i,
    input  wire [2:0]    rx_st1_empty_i,

    input  wire [255:0]  rx_st2_payload_i,
    input  wire          rx_st2_sop_i,
    input  wire          rx_st2_eop_i,
    input  wire          rx_st2_dvalid_i,
    input  wire [2:0]    rx_st2_empty_i,

    input  wire [255:0]  rx_st3_payload_i,
    input  wire          rx_st3_sop_i,
    input  wire          rx_st3_eop_i,
    input  wire          rx_st3_dvalid_i,
    input  wire [2:0]    rx_st3_empty_i,

    //-------------------------------------------------------------------------
    // RX sideband (headers, BAR, credits)
    //-------------------------------------------------------------------------
    input  wire [127:0]  rx_st0_header_i,
    input  wire [31:0]   rx_st0_tlp_prfx_i,
    input  wire          rx_st0_hvalid_i,
    input  wire          rx_st0_pvalid_i,
    input  wire [2:0]    rx_st0_bar_i,

    input  wire [127:0]  rx_st1_header_i,
    input  wire [31:0]   rx_st1_tlp_prfx_i,
    input  wire          rx_st1_hvalid_i,
    input  wire          rx_st1_pvalid_i,
    input  wire [2:0]    rx_st1_bar_i,

    input  wire [127:0]  rx_st2_header_i,
    input  wire [31:0]   rx_st2_tlp_prfx_i,
    input  wire          rx_st2_hvalid_i,
    input  wire          rx_st2_pvalid_i,
    input  wire [2:0]    rx_st2_bar_i,

    input  wire [127:0]  rx_st3_header_i,
    input  wire [31:0]   rx_st3_tlp_prfx_i,
    input  wire          rx_st3_hvalid_i,
    input  wire          rx_st3_pvalid_i,
    input  wire [2:0]    rx_st3_bar_i,

    // RX credits
    output logic [2:0]   rx_st_hcrdt_init_o,
    output logic [2:0]   rx_st_hcrdt_update_o,
    output logic [5:0]   rx_st_hcrdt_update_cnt_o,
    input  wire  [2:0]   rx_st_hcrdt_init_ack_i,
    output logic [2:0]   rx_st_dcrdt_init_o,
    output logic [2:0]   rx_st_dcrdt_update_o,
    output logic [11:0]  rx_st_dcrdt_update_cnt_o,
    input  wire  [2:0]   rx_st_dcrdt_init_ack_i,

    //-------------------------------------------------------------------------
    // TX Avalon-ST (4 segments, to R-Tile)
    //-------------------------------------------------------------------------
    output logic [255:0] tx_st0_payload_o,
    output logic         tx_st0_sop_o,
    output logic         tx_st0_eop_o,
    output logic         tx_st0_dvalid_o,
    input  wire          tx_st_ready_i,

    output logic [255:0] tx_st1_payload_o,
    output logic         tx_st1_sop_o,
    output logic         tx_st1_eop_o,
    output logic         tx_st1_dvalid_o,

    output logic [255:0] tx_st2_payload_o,
    output logic         tx_st2_sop_o,
    output logic         tx_st2_eop_o,
    output logic         tx_st2_dvalid_o,

    output logic [255:0] tx_st3_payload_o,
    output logic         tx_st3_sop_o,
    output logic         tx_st3_eop_o,
    output logic         tx_st3_dvalid_o,

    //-------------------------------------------------------------------------
    // TX sideband (headers, prefix, credits)
    //-------------------------------------------------------------------------
    output logic [127:0] tx_st0_header_o,
    output logic [31:0]  tx_st0_prefix_o,
    output logic         tx_st0_hvalid_o,
    output logic         tx_st0_pvalid_o,

    output logic [127:0] tx_st1_header_o,
    output logic [31:0]  tx_st1_prefix_o,
    output logic         tx_st1_hvalid_o,
    output logic         tx_st1_pvalid_o,

    output logic [127:0] tx_st2_header_o,
    output logic [31:0]  tx_st2_prefix_o,
    output logic         tx_st2_hvalid_o,
    output logic         tx_st2_pvalid_o,

    output logic [127:0] tx_st3_header_o,
    output logic [31:0]  tx_st3_prefix_o,
    output logic         tx_st3_hvalid_o,
    output logic         tx_st3_pvalid_o,

    // TX credits
    input  wire  [2:0]   tx_st_hcrdt_init_i,
    input  wire  [2:0]   tx_st_hcrdt_update_i,
    input  wire  [5:0]   tx_st_hcrdt_update_cnt_i,
    output logic [2:0]   tx_st_hcrdt_init_ack_o,
    input  wire  [2:0]   tx_st_dcrdt_init_i,
    input  wire  [2:0]   tx_st_dcrdt_update_i,
    input  wire  [11:0]  tx_st_dcrdt_update_cnt_i,
    output logic [2:0]   tx_st_dcrdt_init_ack_o,

    // DDR4 on-board channel 0 (comp0), EMIF in PHY-only mode (docs/4-ddr4/spec.md)
    input  wire          ddr4_pll_ref_clk,
    input  wire          ddr4_oct_rzqin,
    output wire  [0:0]   ddr4_mem_ck,
    output wire  [0:0]   ddr4_mem_ck_n,
    output wire  [16:0]  ddr4_mem_a,
    output wire  [0:0]   ddr4_mem_act_n,
    output wire  [1:0]   ddr4_mem_ba,
    output wire  [1:0]   ddr4_mem_bg,
    output wire  [0:0]   ddr4_mem_cke,
    output wire  [0:0]   ddr4_mem_cs_n,
    output wire  [0:0]   ddr4_mem_odt,
    output wire  [0:0]   ddr4_mem_reset_n,
    output wire  [0:0]   ddr4_mem_par,
    input  wire  [0:0]   ddr4_mem_alert_n,
    inout  wire  [8:0]   ddr4_mem_dqs,
    inout  wire  [8:0]   ddr4_mem_dqs_n,
    inout  wire  [71:0]  ddr4_mem_dq,
    inout  wire  [8:0]   ddr4_mem_dbi_n
);

    //=========================================================================
    // RX: lossless 4-segment FIFO (R-Tile readyLatency = 27, up to 4 TLPs per
    // cycle). Previously only the first valid segment was taken and the rest
    // were silently dropped, which lost host BAR reads (completion timeouts).
    //=========================================================================
    logic [127:0] rx_hdr;
    logic [255:0] rx_data;
    logic         rx_sop, rx_eop, rx_hvalid, rx_dvalid;
    logic [2:0]   rx_bar;
    logic         core_rx_ready;
    logic         rx_fifo_overflow;

    rx_seg_fifo #(
        .RL(27)
    ) u_rx_fifo (
        .clk        (Clk_i),
        .rst_n      (Rstn_i),
        .in_hvalid  ({rx_st3_hvalid_i, rx_st2_hvalid_i, rx_st1_hvalid_i, rx_st0_hvalid_i}),
        .in_hdr     ({rx_st3_header_i, rx_st2_header_i, rx_st1_header_i, rx_st0_header_i}),
        .in_data    ({rx_st3_payload_i, rx_st2_payload_i, rx_st1_payload_i, rx_st0_payload_i}),
        .in_sop     ({rx_st3_sop_i, rx_st2_sop_i, rx_st1_sop_i, rx_st0_sop_i}),
        .in_eop     ({rx_st3_eop_i, rx_st2_eop_i, rx_st1_eop_i, rx_st0_eop_i}),
        .in_dvalid  ({rx_st3_dvalid_i, rx_st2_dvalid_i, rx_st1_dvalid_i, rx_st0_dvalid_i}),
        .in_bar     ({rx_st3_bar_i, rx_st2_bar_i, rx_st1_bar_i, rx_st0_bar_i}),
        .rx_ready   (rx_st_ready_o),
        .out_ready  (core_rx_ready),
        .out_hvalid (rx_hvalid),
        .out_hdr    (rx_hdr),
        .out_data   (rx_data),
        .out_sop    (rx_sop),
        .out_eop    (rx_eop),
        .out_dvalid (rx_dvalid),
        .out_bar    (rx_bar),
        .overflow   (rx_fifo_overflow)
    );

    //=========================================================================
    // TX: one TLP per cycle on segments 0..3, starting on st0 (header, SOP and
    // hvalid on st0 only; data and EOP on the segments the length needs).
    // The core's valid/ready handshake goes through tx_rl_adapter so beats
    // obey the R-Tile readyLatency of 3.
    //=========================================================================
    logic [127:0] tx_hdr;
    logic         tx_sop, tx_hvalid;
    logic [3:0]   tx_dvalid, tx_eop;
    logic [3:0][255:0] tx_data;
    logic [127:0] core_tx_hdr;
    logic [1023:0] core_tx_data;
    logic         core_tx_sop, core_tx_eop, core_tx_hvalid, core_tx_dvalid;
    logic         core_tx_ready;

    tx_rl_adapter #(
        .RL(3)
    ) u_tx_rl (
        .clk         (Clk_i),
        .rst_n       (Rstn_i),
        .core_hvalid (core_tx_hvalid),
        .core_dvalid (core_tx_dvalid),
        .core_sop    (core_tx_sop),
        .core_eop    (core_tx_eop),
        .core_hdr    (core_tx_hdr),
        .core_data   (core_tx_data),
        .core_ready  (core_tx_ready),
        .tx_ready    (tx_st_ready_i),
        .tx_hvalid   (tx_hvalid),
        .tx_sop      (tx_sop),
        .tx_hdr      (tx_hdr),
        .tx_dvalid  (tx_dvalid),
        .tx_eop     (tx_eop),
        .tx_data     (tx_data)
    );

    // Segment 0 - header, SOP and first data segment
    assign tx_st0_header_o  = tx_hdr;
    assign tx_st0_payload_o = tx_data[0];
    assign tx_st0_sop_o     = tx_sop;
    assign tx_st0_eop_o     = tx_eop[0];
    assign tx_st0_hvalid_o  = tx_hvalid;
    assign tx_st0_dvalid_o  = tx_dvalid[0];
    assign tx_st0_pvalid_o  = 1'b0;
    assign tx_st0_prefix_o  = '0;

    // Segments 1-3 - data continuation of the TLP that started on st0
    assign tx_st1_header_o  = '0;
    assign tx_st1_payload_o = tx_data[1];
    assign tx_st1_sop_o     = '0;
    assign tx_st1_eop_o     = tx_eop[1];
    assign tx_st1_hvalid_o  = '0;
    assign tx_st1_dvalid_o  = tx_dvalid[1];
    assign tx_st1_pvalid_o  = '0;
    assign tx_st1_prefix_o  = '0;

    assign tx_st2_header_o  = '0;
    assign tx_st2_payload_o = tx_data[2];
    assign tx_st2_sop_o     = '0;
    assign tx_st2_eop_o     = tx_eop[2];
    assign tx_st2_hvalid_o  = '0;
    assign tx_st2_dvalid_o  = tx_dvalid[2];
    assign tx_st2_pvalid_o  = '0;
    assign tx_st2_prefix_o  = '0;

    assign tx_st3_header_o  = '0;
    assign tx_st3_payload_o = tx_data[3];
    assign tx_st3_sop_o     = '0;
    assign tx_st3_eop_o     = tx_eop[3];
    assign tx_st3_hvalid_o  = '0;
    assign tx_st3_dvalid_o  = tx_dvalid[3];
    assign tx_st3_pvalid_o  = '0;
    assign tx_st3_prefix_o  = '0;

    //=========================================================================
    // Core: PCIe-to-AXI bridge with RAM and DMA
    //=========================================================================
    // DDR4 / AFI signals (EMIF below)
    wire          ddr_pll_locked, ddr_local_reset_done;
    wire          ddr_local_cal_success, ddr_local_cal_fail;
    wire          afi_clk, afi_reset_n, afi_cal_success, afi_cal_fail;
    wire  [5:0]   afi_wlat;
    wire          afi_cal_req;
    wire  [67:0]  afi_addr;
    wire  [7:0]   afi_ba, afi_bg;
    wire  [3:0]   afi_cke, afi_cs_n, afi_act_n, afi_odt, afi_rst_n;
    wire  [71:0]  afi_dm_n;
    wire  [3:0]   afi_dqs_burst, afi_wdata_valid, afi_rdata_en_full;
    wire  [575:0] afi_wdata;
    wire  [575:0] afi_rdata;
    wire  [3:0]   afi_rdata_valid;

    top #(
        .DMA_DATA_W(`DMA_DATA_W)
    ) u_core (
        .clk                  (Clk_i),
        .rst_n                (Rstn_i),

        // RX TLP
        .rx_st_hdr            (rx_hdr),
        .rx_st_data           (rx_data),
        .rx_st_sop            (rx_sop),
        .rx_st_eop            (rx_eop),
        .rx_st_hvalid         (rx_hvalid),
        .rx_st_dvalid         (rx_dvalid),
        .rx_st_bar            (rx_bar),
        .rx_st_ready          (core_rx_ready),

        // TX TLP
        .tx_st_hdr            (core_tx_hdr),
        .tx_st_data           (core_tx_data),
        .tx_st_sop            (core_tx_sop),
        .tx_st_eop            (core_tx_eop),
        .tx_st_hvalid         (core_tx_hvalid),
        .tx_st_dvalid         (core_tx_dvalid),
        .tx_st_ready          (core_tx_ready),

        // RX credits (we advertise to host)
        .rx_hcrdt_init        (rx_st_hcrdt_init_o),
        .rx_hcrdt_init_ack    (rx_st_hcrdt_init_ack_i),
        .rx_hcrdt_update      (rx_st_hcrdt_update_o),
        .rx_hcrdt_update_cnt  (rx_st_hcrdt_update_cnt_o),
        .rx_dcrdt_init        (rx_st_dcrdt_init_o),
        .rx_dcrdt_init_ack    (rx_st_dcrdt_init_ack_i),
        .rx_dcrdt_update      (rx_st_dcrdt_update_o),
        .rx_dcrdt_update_cnt  (rx_st_dcrdt_update_cnt_o),

        // TX credits (host advertises to us)
        .tx_hcrdt_init        (tx_st_hcrdt_init_i),
        .tx_hcrdt_init_ack    (tx_st_hcrdt_init_ack_o),
        .tx_hcrdt_update      (tx_st_hcrdt_update_i),
        .tx_hcrdt_update_cnt  (tx_st_hcrdt_update_cnt_i),
        .tx_dcrdt_init        (tx_st_dcrdt_init_i),
        .tx_dcrdt_init_ack    (tx_st_dcrdt_init_ack_o),
        .tx_dcrdt_update      (tx_st_dcrdt_update_i),
        .tx_dcrdt_update_cnt  (tx_st_dcrdt_update_cnt_i),

        // Status
        .link_up              (1'b1),
        .ltssm_state          (6'h11),  // L0

        // DDR4 bring-up test
        .ddr_pll_locked       (ddr_pll_locked),
        .ddr_local_reset_done (ddr_local_reset_done),
        .ddr_local_cal_success(ddr_local_cal_success),
        .ddr_local_cal_fail   (ddr_local_cal_fail),
        .afi_clk              (afi_clk),
        .afi_reset_n          (afi_reset_n),
        .afi_cal_success      (afi_cal_success),
        .afi_cal_fail         (afi_cal_fail),
        .afi_wlat             (afi_wlat),
        .afi_cal_req          (afi_cal_req),
        .afi_addr             (afi_addr),
        .afi_ba               (afi_ba),
        .afi_bg               (afi_bg),
        .afi_cke              (afi_cke),
        .afi_cs_n             (afi_cs_n),
        .afi_act_n            (afi_act_n),
        .afi_odt              (afi_odt),
        .afi_rst_n            (afi_rst_n),
        .afi_dm_n             (afi_dm_n),
        .afi_dqs_burst        (afi_dqs_burst),
        .afi_wdata_valid      (afi_wdata_valid),
        .afi_wdata            (afi_wdata),
        .afi_rdata_en_full    (afi_rdata_en_full),
        .afi_rdata            (afi_rdata),
        .afi_rdata_valid      (afi_rdata_valid)
    );

    //=========================================================================
    // DDR4 channel 0: EMIF hard PHY (PHY-only, AFI) + calibration IP
    // (fpga/ip/ddr/emif_phy.ip, emif_cal.ip; generated by build_fpga.sh).
    // Not in Verilator: the AFI inputs read 0 (not calibrated).
    //=========================================================================
`ifndef VERILATOR
    wire          calbus_read, calbus_write, calbus_clk;
    wire  [19:0]  calbus_address;
    wire  [31:0]  calbus_wdata, calbus_rdata;
    wire  [4095:0] calbus_seq_param_tbl;
    wire  [5:0]   afi_rlat_unused;
    wire          afi_half_clk_unused;

    emif_phy u_emif_phy (
        .local_reset_req      (1'b0),
        .local_reset_done     (ddr_local_reset_done),
        .pll_ref_clk          (ddr4_pll_ref_clk),
        .pll_locked           (ddr_pll_locked),
        .oct_rzqin            (ddr4_oct_rzqin),
        .mem_ck               (ddr4_mem_ck),
        .mem_ck_n             (ddr4_mem_ck_n),
        .mem_a                (ddr4_mem_a),
        .mem_act_n            (ddr4_mem_act_n),
        .mem_ba               (ddr4_mem_ba),
        .mem_bg               (ddr4_mem_bg),
        .mem_cke              (ddr4_mem_cke),
        .mem_cs_n             (ddr4_mem_cs_n),
        .mem_odt              (ddr4_mem_odt),
        .mem_reset_n          (ddr4_mem_reset_n),
        .mem_par              (ddr4_mem_par),
        .mem_alert_n          (ddr4_mem_alert_n),
        .mem_dqs              (ddr4_mem_dqs),
        .mem_dqs_n            (ddr4_mem_dqs_n),
        .mem_dq               (ddr4_mem_dq),
        .mem_dbi_n            (ddr4_mem_dbi_n),
        .local_cal_success    (ddr_local_cal_success),
        .local_cal_fail       (ddr_local_cal_fail),
        .afi_reset_n          (afi_reset_n),
        .afi_clk              (afi_clk),
        .afi_half_clk         (afi_half_clk_unused),
        .afi_cal_success      (afi_cal_success),
        .afi_cal_fail         (afi_cal_fail),
        .afi_cal_req          (afi_cal_req),
        .afi_wlat             (afi_wlat),
        .afi_rlat             (afi_rlat_unused),
        .afi_addr             (afi_addr),
        .afi_ba               (afi_ba),
        .afi_bg               (afi_bg),
        .afi_cke              (afi_cke),
        .afi_cs_n             (afi_cs_n),
        .afi_act_n            (afi_act_n),
        .afi_odt              (afi_odt),
        .afi_rst_n            (afi_rst_n),
        .afi_dm_n             (afi_dm_n),
        .afi_dqs_burst        (afi_dqs_burst),
        .afi_wdata_valid      (afi_wdata_valid),
        .afi_wdata            (afi_wdata),
        .afi_rdata_en_full    (afi_rdata_en_full),
        .afi_rdata            (afi_rdata),
        .afi_rdata_valid      (afi_rdata_valid),
        .calbus_read          (calbus_read),
        .calbus_write         (calbus_write),
        .calbus_address       (calbus_address),
        .calbus_wdata         (calbus_wdata),
        .calbus_rdata         (calbus_rdata),
        .calbus_seq_param_tbl (calbus_seq_param_tbl),
        .calbus_clk           (calbus_clk)
    );

    emif_cal u_emif_cal (
        .calbus_read_0          (calbus_read),
        .calbus_write_0         (calbus_write),
        .calbus_address_0       (calbus_address),
        .calbus_wdata_0         (calbus_wdata),
        .calbus_rdata_0         (calbus_rdata),
        .calbus_seq_param_tbl_0 (calbus_seq_param_tbl),
        .calbus_clk             (calbus_clk)
    );
`else
    assign ddr_pll_locked        = 1'b0;
    assign ddr_local_reset_done  = 1'b0;
    assign ddr_local_cal_success = 1'b0;
    assign ddr_local_cal_fail    = 1'b0;
    assign afi_clk               = 1'b0;
    assign afi_reset_n           = 1'b0;
    assign afi_cal_success       = 1'b0;
    assign afi_cal_fail          = 1'b0;
    assign afi_wlat              = '0;
    assign afi_rdata             = '0;
    assign afi_rdata_valid       = '0;
    assign ddr4_mem_ck           = '0;
    assign ddr4_mem_ck_n         = '1;
    assign ddr4_mem_a            = '0;
    assign ddr4_mem_act_n        = '1;
    assign ddr4_mem_ba           = '0;
    assign ddr4_mem_bg           = '0;
    assign ddr4_mem_cke          = '0;
    assign ddr4_mem_cs_n         = '1;
    assign ddr4_mem_odt          = '0;
    assign ddr4_mem_reset_n      = '0;
    assign ddr4_mem_par          = '0;
`endif

endmodule

`default_nettype wire
