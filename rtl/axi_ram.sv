//-----------------------------------------------------------------------------
// axi_ram_burst.sv - AXI4 RAM with burst support
//
// 4KB RAM accessible via AXI4 with INCR burst support
// Uses M20K block RAM on Intel FPGAs
//
// Supported burst types: INCR only (ARBURST/AWBURST = 2'b01)
// Max burst length: 256 beats (ARLEN/AWLEN up to 255)
//-----------------------------------------------------------------------------
module axi_ram
  import rtile_pkg::*;
#(
    parameter int ADDR_W = 32,
    parameter int DATA_W = 64,
    parameter int DEPTH  = 512  // 512 x 64b = 4KB
) (
    input logic clk,
    input logic rst_n,

    // AXI4 Slave - Write Address Channel
    input  logic [ADDR_W-1:0] s_axi_awaddr,
    input  logic [       7:0] s_axi_awlen,    // Burst length - 1
    input  logic [       2:0] s_axi_awsize,   // Beat size (3 = 8 bytes)
    input  logic [       1:0] s_axi_awburst,  // Burst type (01 = INCR)
    input  logic              s_axi_awvalid,
    output logic              s_axi_awready,

    // AXI4 Slave - Write Data Channel
    input  logic [  DATA_W-1:0] s_axi_wdata,
    input  logic [DATA_W/8-1:0] s_axi_wstrb,
    input  logic                s_axi_wlast,   // Last beat of burst
    input  logic                s_axi_wvalid,
    output logic                s_axi_wready,

    // AXI4 Slave - Write Response Channel
    output logic [1:0] s_axi_bresp,
    output logic       s_axi_bvalid,
    input  logic       s_axi_bready,

    // AXI4 Slave - Read Address Channel
    input  logic [ADDR_W-1:0] s_axi_araddr,
    input  logic [       7:0] s_axi_arlen,    // Burst length - 1
    input  logic [       2:0] s_axi_arsize,   // Beat size (3 = 8 bytes)
    input  logic [       1:0] s_axi_arburst,  // Burst type (01 = INCR)
    input  logic              s_axi_arvalid,
    output logic              s_axi_arready,

    // AXI4 Slave - Read Data Channel
    output logic [DATA_W-1:0] s_axi_rdata,
    output logic [       1:0] s_axi_rresp,
    output logic              s_axi_rlast,   // Last beat of burst
    output logic              s_axi_rvalid,
    input  logic              s_axi_rready
);

  localparam ADDR_BITS = $clog2(DEPTH);
  localparam BYTE_OFFSET = $clog2(DATA_W / 8);  // 3 for 64-bit

  // RAM storage - explicit M20K inference for Intel FPGAs
  (* ramstyle = "M20K" *)
  logic [DATA_W-1:0] mem[DEPTH];

  //=========================================================================
  // Write Channel State Machine
  //=========================================================================
  typedef enum logic [1:0] {
    WR_IDLE,
    WR_DATA,
    WR_RESP
  } wr_state_e;

  wr_state_e                 wr_state;
  logic      [ADDR_BITS-1:0] wr_addr;
  logic      [          7:0] wr_beats_left;

  //=========================================================================
  // RAM write port: the W beat is registered first and written to the M20K
  // one cycle later (timing: the DMA write data comes from far away; build
  // 0x3D failed setup by 0.036 ns on that route). B is raised with the last
  // beat and seen a cycle later, when the write has landed, so a read
  // issued after B sees the data. Un-reset always_ff blocks so they map
  // cleanly onto the M20K.
  //=========================================================================
  wire                       wr_en = (wr_state == WR_DATA) && s_axi_wvalid && s_axi_wready;
  logic                      wr_en_r;
  logic      [ADDR_BITS-1:0] wr_addr_r;
  logic      [   DATA_W-1:0] wr_data_r;
  logic      [ DATA_W/8-1:0] wr_strb_r;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) wr_en_r <= 1'b0;
    else wr_en_r <= wr_en;
  end
  always_ff @(posedge clk) begin
    wr_addr_r <= wr_addr;
    wr_data_r <= s_axi_wdata;
    wr_strb_r <= s_axi_wstrb;
  end

  always_ff @(posedge clk) begin
    if (wr_en_r) begin
      for (int i = 0; i < DATA_W / 8; i++) begin
        if (wr_strb_r[i]) mem[wr_addr_r][i*8+:8] <= wr_data_r[i*8+:8];
      end
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      wr_state <= WR_IDLE;
      wr_addr <= '0;
      wr_beats_left <= '0;
      s_axi_awready <= 1;
      s_axi_wready <= 0;
      s_axi_bvalid <= 0;
      s_axi_bresp <= AXI_OKAY;
    end else begin
      case (wr_state)
        WR_IDLE: begin
          s_axi_awready <= 1;
          s_axi_wready  <= 0;
          s_axi_bvalid  <= 0;

          if (s_axi_awvalid && s_axi_awready) begin
            // Latch burst parameters
            wr_addr <= s_axi_awaddr[ADDR_BITS+BYTE_OFFSET-1:BYTE_OFFSET];
            wr_beats_left <= s_axi_awlen;  // len-1, so 0 means 1 beat
            s_axi_awready <= 0;
            s_axi_wready <= 1;
            wr_state <= WR_DATA;
          end
        end

        WR_DATA: begin
          if (s_axi_wvalid && s_axi_wready) begin
            // Data is written to mem by the RAM write port above

            // Increment address for next beat
            wr_addr <= wr_addr + 1;

            if (s_axi_wlast || wr_beats_left == 0) begin
              // Last beat - go to response
              s_axi_wready <= 0;
              s_axi_bvalid <= 1;
              wr_state <= WR_RESP;
            end else begin
              wr_beats_left <= wr_beats_left - 1;
            end
          end
        end

        WR_RESP: begin
          if (s_axi_bvalid && s_axi_bready) begin
            s_axi_bvalid <= 0;
            wr_state <= WR_IDLE;
          end
        end

        default: wr_state <= WR_IDLE;
      endcase
    end
  end

  //=========================================================================
  // Read Channel
  //
  // Synchronous M20K read: the RAM read lives in its own un-reset always_ff
  // (an async-reset output register or a second read address makes Quartus
  // give up on block RAM and build 32K flip-flops + a 512:1 mux).
  //
  //   RD_IDLE : accept AR, register the word address
  //   RD_FETCH: RAM reads mem[rd_addr] (address comes from a register)
  //   RD_DATA : s_axi_rdata = ram_rd_data. On each accepted beat the RAM is
  //             pointed at rd_addr+1 so beats stream at 1/cycle.
  //   Latency: first beat 2 cycles after AR (was 1).
  //=========================================================================
  typedef enum logic [1:0] {
    RD_IDLE,
    RD_FETCH,
    RD_DATA
  } rd_state_e;

  rd_state_e rd_state;
  logic [ADDR_BITS-1:0] rd_addr;
  logic [ADDR_BITS-1:0] rd_addr_nx;  // rd_addr + 1, registered
  logic [7:0] rd_beats_left;

  wire rd_accept = s_axi_rvalid && s_axi_rready;
  wire [ADDR_BITS-1:0] ram_rd_addr = (rd_state == RD_DATA && rd_accept) ? rd_addr_nx : rd_addr;

  logic [DATA_W-1:0] ram_rd_data;
  always_ff @(posedge clk) begin
    ram_rd_data <= mem[ram_rd_addr];
  end

  assign s_axi_rdata = ram_rd_data;
  assign s_axi_rresp = AXI_OKAY;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rd_state <= RD_IDLE;
      rd_addr <= '0;
      rd_addr_nx <= '0;
      rd_beats_left <= '0;
      s_axi_arready <= 1;
      s_axi_rlast <= 0;
      s_axi_rvalid <= 0;
    end else begin
      case (rd_state)
        RD_IDLE: begin
          s_axi_arready <= 1;
          s_axi_rvalid  <= 0;
          s_axi_rlast   <= 0;

          if (s_axi_arvalid && s_axi_arready) begin
            // Latch burst parameters
            rd_addr <= s_axi_araddr[ADDR_BITS+BYTE_OFFSET-1:BYTE_OFFSET];
            rd_addr_nx <= s_axi_araddr[ADDR_BITS+BYTE_OFFSET-1:BYTE_OFFSET] + 1'b1;
            rd_beats_left <= s_axi_arlen;
            s_axi_arready <= 0;
            rd_state <= RD_FETCH;
          end
        end

        RD_FETCH: begin
          // ram_rd_data is loaded at the end of this cycle
          s_axi_rvalid <= 1;
          s_axi_rlast <= (rd_beats_left == 0);
          rd_state <= RD_DATA;
        end

        RD_DATA: begin
          if (rd_accept) begin
            if (s_axi_rlast) begin
              // Done with burst
              s_axi_rvalid <= 0;
              s_axi_rlast <= 0;
              rd_state <= RD_IDLE;
            end else begin
              // Next beat: RAM is already reading rd_addr_nx
              rd_addr <= rd_addr_nx;
              rd_addr_nx <= rd_addr_nx + 1'b1;
              rd_beats_left <= rd_beats_left - 1;
              s_axi_rlast <= (rd_beats_left == 1);
            end
          end
        end

        default: rd_state <= RD_IDLE;
      endcase
    end
  end

endmodule
