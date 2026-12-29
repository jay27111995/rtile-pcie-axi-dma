//-----------------------------------------------------------------------------
// rx_seg_fifo.sv - Lossless R-Tile RX segment FIFO
//
// The R-Tile RX Avalon-ST interface has 4 segments and readyLatency = 27
// (from the generated IP .sopcinfo): it may present up to 4 TLPs per cycle,
// and keeps presenting for 27 cycles after rx_st_ready drops. The sink must
// accept everything it is given.
//
// This FIFO accepts every valid segment, every cycle, in segment order, and
// hands the segments to the core one per cycle, in order, only when the core
// is ready. A segment is valid when it carries a header (hvalid) or data
// (dvalid): a TLP that spans several segments (or continues into the next
// cycle) comes out as several consecutive beats, the first with
// hvalid/sop, data-only continuation beats with hvalid = 0, the last with
// eop (UG-20316 4.3.1.3.1: process segments in index order, st0..st3, st0).
//
//   in segs ─► [stage0 regs] ─► [pack into 4 lanes] ─► lane FIFOs (M20K)
//                                                         │ read in order
//   core ◄── out_* (1 TLP when out_ready) ◄── [out reg] ◄─┘
//
// rx_ready is driven from occupancy, reserving room for the full readyLatency
// window at 4 TLPs/cycle plus pipeline margin.
//
// Assumption (matches the UG examples): the data on a segment belongs to the
// TLP whose header is on that segment if hvalid is set, else to the TLP in
// progress. Occupancy and ready count segments, as before.
//
// out_req (v8): the beat at the output is a header other than a CplD with
// data (a request the core must handle in its TX idle state). Decoded per
// segment when it enters the lanes and kept in the entry, so it is a
// register at the output: the core may take CplD and data beats in any
// state, and out_ready stays a function of registers.
//-----------------------------------------------------------------------------
module rx_seg_fifo
  import rtile_pkg::*;
#(
    parameter int RL         = 27,   // R-Tile RX readyLatency
    // 256 entries per lane (4 lanes) and rx_ready down at half: 128 cycles
    // of 4 segments may still arrive. 0x4A (32 host reads in flight) with
    // 64 entries and a 33-cycle reserve overflowed and lost CplDs. An entry
    // is 391 bits: a lane is 10 M20Ks up to 512 entries, so depth is free.
    parameter int LANE_DEPTH = 256,
    parameter int MARGIN     = 101   // cycles of reserve beyond RL
) (
    input logic clk,
    input logic rst_n,

    // R-Tile RX segments
    input  logic [3:0]        in_hvalid,
    input  logic [3:0][127:0] in_hdr,
    input  logic [3:0][255:0] in_data,
    input  logic [3:0]        in_sop,
    input  logic [3:0]        in_eop,
    input  logic [3:0]        in_dvalid,
    input  logic [3:0][  2:0] in_bar,
    output logic              rx_ready,   // to R-Tile rx_st_ready

    // To core (one segment beat per cycle)
    input  logic         out_ready,   // core can take a beat this cycle
    output logic         out_hvalid,
    output logic [127:0] out_hdr,
    output logic [255:0] out_data,
    output logic         out_sop,
    output logic         out_eop,
    output logic         out_dvalid,
    output logic [  2:0] out_bar,
    output logic         out_req,     // header beat other than CplD (register)

    output logic overflow  // sticky, should never be set
);

  // {req, hvalid, bar, dvalid, eop, sop, data, hdr}
  localparam int EW = 128 + 256 + 1 + 1 + 1 + 3 + 1 + 1;  // entry width
  localparam int AW = $clog2(LANE_DEPTH);
  localparam int TOTAL = 4 * LANE_DEPTH;
  localparam int RESERVE = 4 * (RL + MARGIN);
  localparam int CW = $clog2(TOTAL + 1) + 1;
  localparam logic [CW-1:0] READY_MAX = CW'(TOTAL - RESERVE);

  initial begin
    if (TOTAL <= RESERVE) $error("rx_seg_fifo: LANE_DEPTH too small for RL");
  end

  function automatic logic [2:0] popcount4(input logic [3:0] v);
    return 3'(v[0]) + 3'(v[1]) + 3'(v[2]) + 3'(v[3]);
  endfunction

  //===========================================================================
  // Stage 0: register R-Tile inputs (they come from far away on the die)
  //===========================================================================
  logic [3:0] v0;
  logic [EW-2:0] e0[4];  // registered segments
  logic [EW-1:0] e0x[4];  // with the req bit

  always_ff @(posedge clk) begin
    for (int i = 0; i < 4; i++)
    e0[i] <= {in_hvalid[i], in_bar[i], in_dvalid[i], in_eop[i], in_sop[i], in_data[i], in_hdr[i]};
  end
  // req bit from the registered segment (the R-Tile inputs come from far)
  always_comb begin
    for (int i = 0; i < 4; i++)
    e0x[i] = {
      e0[i][390] && e0[i][384] && !(hdr_type(
        e0[i][127:0]
      ) == 5'b01010 && has_data(
        hdr_fmt(e0[i][127:0])
      )),
      e0[i]
    };
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) v0 <= '0;
    else v0 <= in_hvalid | in_dvalid;
  end

  //===========================================================================
  // Stage 1: pack valid segments round-robin into lanes, keeping order.
  // Segment i goes to lane (wr_lane + #valid segments before i) mod 4.
  //===========================================================================
  logic [1:0] wr_lane;
  logic [3:0] we1;
  logic [EW-1:0] wd1[4];

  logic [1:0] pre[4];
  always_comb begin
    pre[0] = 2'd0;
    for (int i = 1; i < 4; i++) pre[i] = pre[i-1] + 2'(v0[i-1]);
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      we1 <= '0;
      wr_lane <= '0;
    end else begin
      for (int l = 0; l < 4; l++) begin
        we1[l] <= 1'b0;
        for (int i = 0; i < 4; i++) if (v0[i] && ((wr_lane + pre[i]) == 2'(l))) we1[l] <= 1'b1;
      end
      wr_lane <= wr_lane + 2'(popcount4(v0));
    end
  end

  always_ff @(posedge clk) begin
    for (int l = 0; l < 4; l++) begin
      wd1[l] <= e0x[0];
      for (int i = 0; i < 4; i++) if (v0[i] && ((wr_lane + pre[i]) == 2'(l))) wd1[l] <= e0x[i];
    end
  end

  //===========================================================================
  // Stage 2: lane FIFOs (one write + one synchronous read port each)
  //===========================================================================
  logic [AW-1:0] wptr [4];
  logic [AW-1:0] rptr [4];
  logic [EW-1:0] rdata[4];

  for (genvar l = 0; l < 4; l++) begin : g_lane
    (* ramstyle = "M20K" *)
    logic [EW-1:0] mem[LANE_DEPTH];

    always_ff @(posedge clk) begin
      if (we1[l]) mem[wptr[l]] <= wd1[l];
    end

    // Continuous synchronous read of the lane head
    always_ff @(posedge clk) begin
      rdata[l] <= mem[rptr[l]];
    end
  end

  //===========================================================================
  // Read side: up to 2 reads in flight into the out register + a skid
  // register, so one
  // segment per cycle goes to the core (before 0x4B one read at a time:
  // one segment every 2 cycles, 8 GB/s, below the CplD rate with 32 host
  // reads in flight).
  //   avail : entries written into lane memories, not yet read
  //===========================================================================
  logic [CW-1:0] avail;
  logic [1:0] rd_lane;
  logic pend;
  logic [1:0] pend_lane;
  // Output: register out_d (to the core) + skid register (timing: the
  // 2-entry queue of 0x4B / 0x4C became an MLAB whose output into the
  // bridge's RX decode failed by up to 0.171 ns)
  logic out_v, sk_v;
  logic [EW-1:0] out_d, sk_d;
  wire [1:0] oq_cnt = 2'(out_v) + 2'(sk_v);

  wire pop = out_v && out_ready;
  // room at the edge the read data arrives: queue after this cycle's write
  // (pend) and pop, plus this read
  wire issue = (avail != '0) && ((3'(oq_cnt) + 3'(pend) - 3'(pop)) < 3'd2);

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      for (int l = 0; l < 4; l++) begin
        wptr[l] <= '0;
        rptr[l] <= '0;
      end
      avail <= '0;
      rd_lane <= '0;
      pend <= 1'b0;
      pend_lane <= '0;
      out_v <= 1'b0;
      sk_v <= 1'b0;
    end else begin
      for (int l = 0; l < 4; l++) if (we1[l]) wptr[l] <= wptr[l] + 1'b1;

      // rdata[rd_lane] samples mem[rptr] at this edge -> valid next cycle
      if (issue) begin
        rptr[rd_lane] <= rptr[rd_lane] + 1'b1;
        rd_lane <= rd_lane + 1'b1;
        pend_lane <= rd_lane;
      end
      pend  <= issue;

      avail <= avail + CW'(popcount4(we1)) - CW'(issue);

      // out takes the skid entry, else the arriving data; the skid entry
      // takes the arriving data when out stays full
      if (pop) begin
        out_v <= sk_v || pend;
        sk_v  <= sk_v && pend;
      end else if (pend) begin
        out_v <= 1'b1;
        sk_v  <= out_v;
      end
    end
  end

  always_ff @(posedge clk) begin
    if (pop) begin
      if (sk_v) out_d <= sk_d;
      else if (pend) out_d <= rdata[pend_lane];
      if (sk_v && pend) sk_d <= rdata[pend_lane];
    end else if (pend) begin
      if (!out_v) out_d <= rdata[pend_lane];
      else sk_d <= rdata[pend_lane];
    end
  end

  //===========================================================================
  // Occupancy -> rx_ready (registered). Counts every TLP from stage 0 until
  // it is handed to the core.
  //===========================================================================
  logic [CW-1:0] occ;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      occ <= '0;
      rx_ready <= 1'b0;
      overflow <= 1'b0;
    end else begin
      occ <= occ + CW'(popcount4(v0)) - CW'(pop);
      rx_ready <= (occ <= READY_MAX);
      if (occ > CW'(TOTAL)) overflow <= 1'b1;
    end
  end

  //===========================================================================
  // To core
  //===========================================================================
  assign out_hvalid = out_d[390] && pop;
  assign out_hdr = out_d[127:0];
  assign out_data = out_d[383:128];
  assign out_sop = out_d[384] && out_d[390] && pop;
  assign out_eop = out_d[385] && pop;
  assign out_dvalid = out_d[386] && pop;
  assign out_bar = out_d[389:387];
  assign out_req = out_d[391] && out_v;

endmodule
