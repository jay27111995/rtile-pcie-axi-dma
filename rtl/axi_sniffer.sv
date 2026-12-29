//-----------------------------------------------------------------------------
// axi_sniffer.sv - AXI4 Bus Trace with Burst Support
//
// Direct 64-bit AXI interface - host reads RAM directly.
// Used for both AXI Slave (BAR access) and AXI Master (DMA) sniffing.
//
// Memory Map (0x000-0x7FF within sniffer region):
//   0x000: control/status  - write [0]=start, [1]=stop, [2]=clear
//                          - read  [0]=running, [1]=full
//   0x008: write_ptr       - [5:0] current entry (0-63)
//   0x010: entry_count     - [6:0] entries captured
//   0x018: aw_count        - AW transactions seen
//   0x020: ar_count        - AR transactions seen
//   0x028: timestamp       - current global timestamp
//   0x030: lost_count      - events not stored while running and not full
//                            (more than 2 in one cycle, or the 4-entry
//                            event queue full)
//   0x038: reserved
//   0x040-0x7FF: trace entries (64 entries x 32 bytes each)
//
// Trace entry format (256 bits = 4 QWs = 32 bytes):
//   QW0 [63:0]:    {24'b0, arlen/awlen[7:0], addr[31:0]}
//   QW1 [127:64]:  data[63:0]
//   QW2 [191:128]: {beat_num[15:0], timestamp[31:0], 16'b0}
//   QW3 [255:192]: {48'b0, last, channel, phase[1:0], strb_resp[7:0]}
//
// Channel: 0=Write, 1=Read
// Phase: 0=addr (AW/AR), 1=data (W/Rdata), 2=resp (B)
// last: wlast or rlast flag
//-----------------------------------------------------------------------------
module axi_sniffer #(
    parameter DEPTH = 64
) (
    input logic clk,
    input logic rst_n,

    // Global timestamp
    input logic [31:0] global_timestamp,

    // Snoop AXI Write Channel (AXI4 with burst)
    input logic [31:0] axi_awaddr,
    input logic [ 7:0] axi_awlen,
    input logic        axi_awvalid,
    input logic        axi_awready,
    input logic [63:0] axi_wdata,
    input logic [ 7:0] axi_wstrb,
    input logic        axi_wlast,
    input logic        axi_wvalid,
    input logic        axi_wready,
    input logic [ 1:0] axi_bresp,
    input logic        axi_bvalid,
    input logic        axi_bready,

    // Snoop AXI Read Channel (AXI4 with burst)
    input logic [31:0] axi_araddr,
    input logic [ 7:0] axi_arlen,
    input logic        axi_arvalid,
    input logic        axi_arready,
    input logic [63:0] axi_rdata,
    input logic [ 1:0] axi_rresp,
    input logic        axi_rlast,
    input logic        axi_rvalid,
    input logic        axi_rready,

    // AXI-lite interface (directly from bridge)
    input  logic [12:0] s_araddr,
    input  logic        s_arvalid,
    output logic        s_arready,
    output logic [63:0] s_rdata,
    output logic        s_rvalid,
    input  logic        s_rready,

    input  logic [12:0] s_awaddr,
    input  logic [63:0] s_wdata,
    input  logic        s_awvalid,
    input  logic        s_wvalid,
    output logic        s_awready,
    output logic        s_wready,
    output logic        s_bvalid,
    input  logic        s_bready
);

  localparam PTR_W = $clog2(DEPTH);

  // The trace (entry n at 0x040 + 32 n) must fit the 8 KB BAR window: at
  // most 254 entries (DEPTH 256 put entries 254-255 at 0x2000+, unreadable;
  // docs 8.6.1)
  initial begin
    if (DEPTH > 254) $error("axi_sniffer: DEPTH %0d does not fit the 8 KB window (max 254)", DEPTH);
  end

  //=========================================================================
  // State registers
  //=========================================================================
  logic running;
  logic full;
  logic [PTR_W-1:0] write_ptr;
  logic [PTR_W:0] entry_count;
  logic [31:0] aw_count, ar_count;

  // Pending AW info for pairing with W beats
  logic [     31:0] pending_awaddr;
  logic [      7:0] pending_awlen;
  logic             pending_awvalid;
  logic [     15:0] wr_beat_num;

  // Pending AR info for pairing with R beats
  logic [     31:0] pending_araddr;
  logic [      7:0] pending_arlen;
  logic             pending_arvalid;
  logic [     15:0] rd_beat_num;

  //=========================================================================
  // Trace RAM: 256-bit wide for single-port block RAM inference
  // Each entry is one 256-bit word at address [write_ptr]
  //=========================================================================
  (* ramstyle = "M20K" *)
  logic [    255:0] trace_ram       [0:DEPTH-1];

  // Block RAM read port - registered
  logic [PTR_W-1:0] ram_rd_addr;
  logic [    255:0] ram_rd_data;

  // Synchronous read for block RAM inference
  always_ff @(posedge clk) begin
    ram_rd_data <= trace_ram[ram_rd_addr];
  end

  //=========================================================================
  // Build 256-bit entry from components
  //=========================================================================
  function automatic logic [255:0] build_entry(
      input logic [31:0] addr, input logic [7:0] len, input logic [63:0] data,
      input logic [31:0] timestamp, input logic [15:0] beat_num, input logic last,
      input logic channel,  // 0=write, 1=read
      input logic [1:0] phase,  // 0=addr, 1=data, 2=resp
      input logic [7:0] strb_resp);
    logic [63:0] qw0, qw1, qw2, qw3;
    qw0 = {24'b0, len, addr};
    qw1 = data;
    qw2 = {beat_num, timestamp, 16'b0};
    qw3 = {48'b0, last, channel, phase, strb_resp};
    return {qw3, qw2, qw1, qw0};
  endfunction

  //=========================================================================
  // Snoop stage: handshakes and fields registered first (timing: the
  // capture logic starts from local flops)
  //=========================================================================
  logic sn_aw, sn_w, sn_b, sn_ar, sn_r;
  logic [31:0] sn_awaddr, sn_araddr, sn_ts;
  logic [7:0] sn_awlen, sn_arlen, sn_wstrb;
  logic [63:0] sn_wdata, sn_rdata;
  logic [1:0] sn_bresp, sn_rresp;
  logic sn_wlast, sn_rlast;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      sn_aw <= 1'b0;
      sn_w  <= 1'b0;
      sn_b  <= 1'b0;
      sn_ar <= 1'b0;
      sn_r  <= 1'b0;
    end else begin
      sn_aw <= axi_awvalid && axi_awready;
      sn_w  <= axi_wvalid && axi_wready;
      sn_b  <= axi_bvalid && axi_bready;
      sn_ar <= axi_arvalid && axi_arready;
      sn_r  <= axi_rvalid && axi_rready;
    end
  end
  always_ff @(posedge clk) begin
    sn_awaddr <= axi_awaddr;
    sn_awlen  <= axi_awlen;
    sn_wdata  <= axi_wdata;
    sn_wstrb  <= axi_wstrb;
    sn_wlast  <= axi_wlast;
    sn_bresp  <= axi_bresp;
    sn_araddr <= axi_araddr;
    sn_arlen  <= axi_arlen;
    sn_rdata  <= axi_rdata;
    sn_rresp  <= axi_rresp;
    sn_rlast  <= axi_rlast;
    sn_ts     <= global_timestamp;
  end

  wire capture_ok = running && !full;

  //=========================================================================
  // Events of one cycle: AW, W, B, AR, R in this order. A W in the same
  // cycle as its AW (the bridge drives both together) belongs to that AW.
  //=========================================================================
  wire [31:0] w_base = sn_aw ? sn_awaddr : pending_awaddr;
  wire [7:0] w_len = sn_aw ? sn_awlen : pending_awlen;
  wire [15:0] w_beat = sn_aw ? 16'd0 : wr_beat_num;
  wire [31:0] r_base = sn_ar ? sn_araddr : pending_araddr;
  wire [7:0] r_len = sn_ar ? sn_arlen : pending_arlen;
  wire [15:0] r_beat = sn_ar ? 16'd0 : rd_beat_num;

  logic [255:0] ev[5];
  wire [4:0] ev_v = {sn_r, sn_ar, sn_b, sn_w, sn_aw};
  always_comb begin
    ev[0] = build_entry(sn_awaddr, sn_awlen, 64'b0, sn_ts, 16'b0, 1'b0, 1'b0, 2'd0, 8'b0);
    ev[1] = build_entry(
      w_base + {21'b0, w_beat[7:0], 3'b0},
      w_len,
      sn_wdata,
      sn_ts,
      w_beat,
      sn_wlast,
      1'b0,
      2'd1,
      sn_wstrb
    );
    ev[2] = build_entry(32'b0, 8'b0, 64'b0, sn_ts, 16'b0, 1'b0, 1'b0, 2'd2, {6'b0, sn_bresp});
    ev[3] = build_entry(sn_araddr, sn_arlen, 64'b0, sn_ts, 16'b0, 1'b0, 1'b1, 2'd0, 8'b0);
    ev[4] = build_entry(
      r_base + {21'b0, r_beat[7:0], 3'b0},
      r_len,
      sn_rdata,
      sn_ts,
      r_beat,
      sn_rlast,
      1'b1,
      2'd1,
      {
        6'b0, sn_rresp
      }
    );
  end

  // First and second event of the cycle (at most two are stored per cycle;
  // AW + W is the only overlap in this design, more are counted as lost)
  logic [2:0] e0, e1;
  logic [2:0] ev_n;
  always_comb begin
    e0   = 3'd0;
    e1   = 3'd0;
    ev_n = 3'd0;
    for (int k = 4; k >= 0; k--) begin
      if (ev_v[k]) begin
        e1 = e0;
        e0 = 3'(k);
      end
    end
    for (int k = 0; k < 5; k++) ev_n = ev_n + 3'(ev_v[k]);
  end

  //=========================================================================
  // Event queue (4 entries, registers): up to 2 in per cycle, 1 out per
  // cycle into the trace RAM
  //=========================================================================
  localparam int QD = 4;
  logic [255:0] q[QD];
  logic [1:0] q_wp, q_rp;
  logic [2:0] q_cnt;
  logic [31:0] lost_count;

  wire [2:0] want = capture_ok ? ((ev_n > 3'd2) ? 3'd2 : ev_n) : 3'd0;
  // No pop once the trace is full (the pointer would wrap onto entry 0)
  wire q_pop = q_cnt != 0 && !full;
  // Room before this cycle's pop (one entry conservative), so the slot
  // write enables depend only on registers (as in pcie_sniffer). A slot
  // written without a push is free and is overwritten later.
  wire [2:0] room = 3'(QD) - q_cnt;
  wire [2:0] push = (want > room) ? room : want;
  wire [2:0] drop = capture_ok ? (ev_n - push) : 3'd0;

  always_ff @(posedge clk) begin
    if (ev_n != 0 && q_cnt < 3'(QD)) q[q_wp] <= ev[e0];
    if (ev_n >= 3'd2 && q_cnt < 3'(QD - 1)) q[q_wp+2'd1] <= ev[e1];
  end

  // RAM write: address and data registered together
  logic [PTR_W-1:0] ram_wr_addr;
  logic             ram_wr_en;
  logic [    255:0] ram_wr_data;

  always_ff @(posedge clk) begin
    if (ram_wr_en) trace_ram[ram_wr_addr] <= ram_wr_data;
    ram_wr_data <= q[q_rp];
    ram_wr_addr <= write_ptr;
  end

  //=========================================================================
  // Capture state
  //=========================================================================
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      running <= 0;
      full <= 0;
      write_ptr <= 0;
      entry_count <= 0;
      aw_count <= 0;
      ar_count <= 0;
      lost_count <= 0;
      pending_awaddr <= 0;
      pending_awlen <= 0;
      pending_awvalid <= 0;
      pending_araddr <= 0;
      pending_arlen <= 0;
      pending_arvalid <= 0;
      wr_beat_num <= 0;
      rd_beat_num <= 0;
      ram_wr_en <= 0;
      q_wp <= 0;
      q_rp <= 0;
      q_cnt <= 0;
    end else begin
      // Burst tracking (independent of capture)
      if (sn_aw) begin
        pending_awaddr <= sn_awaddr;
        pending_awlen <= sn_awlen;
        pending_awvalid <= 1;
        aw_count <= aw_count + 1;
        wr_beat_num <= 0;
      end
      if (sn_w) begin
        wr_beat_num <= w_beat + 16'd1;
        if (sn_wlast) begin
          pending_awvalid <= 0;
          wr_beat_num <= 0;
        end
      end
      if (sn_ar) begin
        pending_araddr <= sn_araddr;
        pending_arlen <= sn_arlen;
        pending_arvalid <= 1;
        ar_count <= ar_count + 1;
        rd_beat_num <= 0;
      end
      if (sn_r) begin
        rd_beat_num <= r_beat + 16'd1;
        if (sn_rlast) begin
          pending_arvalid <= 0;
          rd_beat_num <= 0;
        end
      end

      // Queue: pop one entry into the RAM, push this cycle's events
      ram_wr_en <= q_pop;
      if (q_pop) begin
        q_rp <= q_rp + 2'd1;
        write_ptr <= write_ptr + 1;
        if (entry_count < DEPTH) entry_count <= entry_count + 1;
        if (write_ptr == PTR_W'(DEPTH - 1)) full <= 1;
      end
      q_wp  <= q_wp + 2'(push);
      q_cnt <= full ? 3'd0 : q_cnt + push - 3'(q_pop);
      if (drop != 0) lost_count <= lost_count + 32'(drop);

      //=================================================================
      // Control writes
      //=================================================================
      if (s_awvalid && s_wvalid && s_awaddr[12:3] == 0) begin
        if (s_wdata[0]) running <= 1;  // start
        if (s_wdata[1]) running <= 0;  // stop
        if (s_wdata[2]) begin  // clear
          write_ptr <= 0;
          entry_count <= 0;
          full <= 0;
          aw_count <= 0;
          ar_count <= 0;
          wr_beat_num <= 0;
          rd_beat_num <= 0;
          lost_count <= 0;
          q_wp <= 0;
          q_rp <= 0;
          q_cnt <= 0;
        end
      end
    end
  end

  //=========================================================================
  // Write response
  //=========================================================================
  logic wr_pending;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      wr_pending <= 0;
    end else begin
      if (s_awvalid && s_wvalid && !wr_pending) wr_pending <= 1;
      else if (wr_pending && s_bready) wr_pending <= 0;
    end
  end
  assign s_awready = !wr_pending;
  assign s_wready  = !wr_pending;
  assign s_bvalid  = wr_pending;

  //=========================================================================
  // Read logic - 3-cycle pipelined read for block RAM
  //
  // Cycle 0: Accept AR, latch address
  // Cycle 1: Calculate RAM address, start RAM read
  // Cycle 2: RAM data available, select QW
  // Cycle 3: Drive s_rdata and s_rvalid
  //=========================================================================
  typedef enum logic [2:0] {
    RD_IDLE,
    RD_CALC_ADDR,
    RD_RAM_WAIT,
    RD_VALID
  } rd_state_e;

  rd_state_e        rd_state;
  logic      [12:0] rd_addr_r;
  logic             rd_is_status;
  logic      [63:0] status_data_r;
  logic      [ 1:0] rd_qw_sel;  // Which QW of the 256-bit entry

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rd_state <= RD_IDLE;
      s_rvalid <= 0;
      s_rdata <= 0;
      rd_addr_r <= 0;
      rd_is_status <= 0;
      status_data_r <= 0;
      ram_rd_addr <= 0;
      rd_qw_sel <= 0;
    end else begin
      case (rd_state)
        RD_IDLE: begin
          s_rvalid <= 0;
          if (s_arvalid) begin
            rd_addr_r <= s_araddr;
            rd_is_status <= (s_araddr < 13'h040);
            rd_state <= RD_CALC_ADDR;
          end
        end

        RD_CALC_ADDR: begin
          // Pipeline stage: calculate addresses from registered input
          if (rd_is_status) begin
            case (rd_addr_r[5:3])
              3'd0: status_data_r <= {62'b0, full, running};
              3'd1: status_data_r <= {{(64 - PTR_W) {1'b0}}, write_ptr};
              3'd2: status_data_r <= {{(64 - PTR_W - 1) {1'b0}}, entry_count};
              3'd3: status_data_r <= {32'b0, aw_count};
              3'd4: status_data_r <= {32'b0, ar_count};
              3'd5: status_data_r <= {32'b0, global_timestamp};
              3'd6: status_data_r <= {32'b0, lost_count};
              default: status_data_r <= 64'b0;
            endcase
          end else begin
            // Entry N at 0x040 + N*0x20, QW M at offset M*8
            ram_rd_addr <= PTR_W'((rd_addr_r - 13'h040) >> 5);
            rd_qw_sel   <= rd_addr_r[4:3];
          end
          rd_state <= RD_RAM_WAIT;
        end

        RD_RAM_WAIT: begin
          // Wait one cycle for block RAM read
          rd_state <= RD_VALID;
        end

        RD_VALID: begin
          if (!s_rvalid) begin
            // First cycle in RD_VALID - output data
            if (rd_is_status) begin
              s_rdata <= status_data_r;
            end else begin
              // Select QW from 256-bit RAM data
              case (rd_qw_sel)
                2'd0: s_rdata <= ram_rd_data[63:0];
                2'd1: s_rdata <= ram_rd_data[127:64];
                2'd2: s_rdata <= ram_rd_data[191:128];
                2'd3: s_rdata <= ram_rd_data[255:192];
              endcase
            end
            s_rvalid <= 1;
          end else if (s_rready) begin
            // Handshake complete
            s_rvalid <= 0;
            rd_state <= RD_IDLE;
          end
        end

        default: rd_state <= RD_IDLE;
      endcase
    end
  end

  assign s_arready = (rd_state == RD_IDLE);

endmodule
