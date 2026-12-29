//-----------------------------------------------------------------------------
// pcie_status.sv - PCIe bridge status registers (BAR0 0xA000-0xAFFF)
//-----------------------------------------------------------------------------
// Read-only view of the bridge's TX credit state (rtile_crdt tx_status,
// docs/2-pcie-bridge/spec.md 2.1.7). Before build 0x3F these registers
// were at DMA engine offsets 0x40 / 0x48.
//
//   0x000 TX_CRDT   per type t (P = 0, NP = 1, CPL = 2) at [t*20 +: 20]:
//                   {init done hdr, init done data, infinite hdr,
//                    infinite data, header credits (6 bits, saturated),
//                    data credits (10 bits, saturated)}
//   0x008 TX_EARLY  [15:0] TLPs sent before TX credit init finished
//   0x010 CAPS      [7:0] host reads in flight (MAX_RD, MRd tags in use)
//   0x018-0x038     debug, read after a hang (docs/2-pcie-bridge/spec.md
//                   2.1.7): host read slots, s_sent, completion counters,
//                   MRds sent + RX FIFO overflow, DMA H2C state
//   other           read 0
// Writes are accepted and ignored.
//
// AXI-Lite slave, 64-bit, one access at a time (same handshake as the other
// BAR slaves in top). The status bus is registered first: it comes from the
// bridge, the read data goes back through top's response mux.
//-----------------------------------------------------------------------------
module pcie_status #(
    parameter int MAX_RD = 1
) (
    input logic clk,
    input logic rst_n,

    input logic [127:0] tx_crdt_status,
    input logic [255:0] rd_dbg,  // bridge host read path (debug)
    input logic [63:0] h2c_dbg,  // DMA H2C (debug)
    input logic rx_fifo_ovf,  // rx_seg_fifo overflow, sticky (debug)

    input  logic [11:0] s_axi_awaddr,
    input  logic        s_axi_awvalid,
    output logic        s_axi_awready,
    /* verilator lint_off UNUSEDSIGNAL */
    input  logic [63:0] s_axi_wdata,    // read-only block
    input  logic [ 7:0] s_axi_wstrb,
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
    input  logic        s_axi_rready
);

  logic [127:0] st;  // registered status
  logic [255:0] rdd;
  logic [63:0] h2cd;
  logic ovf;
  always_ff @(posedge clk) begin
    st   <= tx_crdt_status;
    rdd  <= rd_dbg;
    h2cd <= h2c_dbg;
    ovf  <= rx_fifo_ovf;
  end

  // Write: accept AW + W together, return B, ignore the data
  /* verilator lint_off UNUSEDSIGNAL */
  wire [11:0] unused_awaddr = s_axi_awaddr;
  /* verilator lint_on UNUSEDSIGNAL */
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      s_axi_bvalid <= 1'b0;
    end else begin
      if (s_axi_awvalid && s_axi_wvalid && !s_axi_bvalid) s_axi_bvalid <= 1'b1;
      else if (s_axi_bvalid && s_axi_bready) s_axi_bvalid <= 1'b0;
    end
  end
  assign s_axi_awready = !s_axi_bvalid;
  assign s_axi_wready  = !s_axi_bvalid;
  assign s_axi_bresp   = 2'b00;

  // Read: address registered, data a cycle later
  logic [11:0] ra;
  logic rd_pend;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      s_axi_arready <= 1'b1;
      s_axi_rvalid  <= 1'b0;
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
          12'(bar0_regs_pkg::PSTAT_TX_CRDT): s_axi_rdata <= st[63:0];
          12'(bar0_regs_pkg::PSTAT_TX_EARLY): s_axi_rdata <= st[127:64];
          12'(bar0_regs_pkg::PSTAT_CAPS): s_axi_rdata <= 64'(MAX_RD);
          12'(bar0_regs_pkg::PSTAT_RD_SLOTS): s_axi_rdata <= rdd[63:0];
          12'(bar0_regs_pkg::PSTAT_RD_SENT): s_axi_rdata <= rdd[127:64];
          12'(bar0_regs_pkg::PSTAT_RD_CPL): s_axi_rdata <= rdd[191:128];
          12'(bar0_regs_pkg::PSTAT_RD_MRD): s_axi_rdata <= rdd[255:192] | 64'(ovf);  // ovf in bit 0
          12'(bar0_regs_pkg::PSTAT_H2C_DBG): s_axi_rdata <= h2cd;
          default: s_axi_rdata <= '0;
        endcase
        s_axi_rvalid <= 1'b1;
      end
      if (s_axi_rvalid && s_axi_rready) begin
        s_axi_rvalid  <= 1'b0;
        s_axi_arready <= 1'b1;
      end
    end
  end
  assign s_axi_rresp = 2'b00;

endmodule
