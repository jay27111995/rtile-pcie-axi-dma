//-----------------------------------------------------------------------------
// tx_rl_adapter.sv - TX readyLatency adapter and segment mapper for the R-Tile
//
// The R-Tile TX Avalon-ST sink has readyLatency = 3 (from the generated IP
// .sopcinfo): a beat may only be presented in cycle n+3 if tx_st_ready was
// high in cycle n. The core uses a plain valid/ready handshake (it holds valid
// until it sees ready), which would present illegal beats whenever the R-Tile
// deasserts ready.
//
//   core (valid/ready, RL 0) ─► [DEPTH-beat FIFO] ─► R-Tile (RL = 3)
//
// Core side : one 1024-bit beat per handshake (valid = hvalid | dvalid). A
//             TLP is 1..4 beats: the first carries the header (hvalid, sop),
//             the last has eop. Up to 128 DW (512 B) of payload.
//             core_ready = FIFO not full.
// R-Tile side: one beat per cycle on segments st0..st3 (UG-20316 4.3.1.4.1):
//             header, SOP and hvalid on st0 of the first beat, data on
//             st0..stN with dvalid, EOP on the segment that holds the last DW
//             (st0 for TLPs without data). Every TLP starts on st0.
//             Store and forward: a TLP is only started once all its beats are
//             in the FIFO, so between SOP and EOP a beat is missing only when
//             readyLatency forbids it (tx_st_ready was low), which the UG
//             allows. A beat is presented in cycle k only if ready(k-RL).
//-----------------------------------------------------------------------------
module tx_rl_adapter #(
    parameter int RL    = 3,
    parameter int DEPTH = 8   // beats; >= 2 TLPs of 512 B
) (
    input logic clk,
    input logic rst_n,

    // From core (one beat per handshake)
    input  logic          core_hvalid,
    input  logic          core_dvalid,
    input  logic          core_sop,
    input  logic          core_eop,
    input  logic [ 127:0] core_hdr,
    input  logic [1023:0] core_data,
    output logic          core_ready,

    // To R-Tile segments 0..3
    input  logic                tx_ready,   // tx_st_ready from R-Tile
    output logic                tx_hvalid,  // st0 only
    output logic                tx_sop,     // st0 only
    output logic [127:0]        tx_hdr,     // st0 only
    output logic [  3:0]        tx_dvalid,  // per segment
    output logic [  3:0]        tx_eop,     // per segment
    output logic [  3:0][255:0] tx_data     // per segment
);

  // Entry: {sop, eop, nseg[2:0], data, hdr}; nseg = data segments of this
  // beat (0..4; 0 = no data)
  localparam int EW = 128 + 1024 + 3 + 2;
  localparam int AW = $clog2(DEPTH);

  initial begin
    if (RL < 2) $error("tx_rl_adapter: RL must be >= 2");
  end

  logic [EW-1:0] mem[DEPTH];
  // Copy of the per-beat flags {sop, eop, nseg} in registers (timing): send
  // and the read pointer must not wait for the RAM output
  (* ramstyle = "logic" *) logic [4:0] flg[DEPTH];
  logic [AW-1:0] wptr, rptr;
  logic [AW:0] count;  // beats in the FIFO
  logic not_full;  // count != DEPTH, kept in a register (timing)
  logic [AW:0] tlps;  // complete TLPs (eop written) not yet started
  logic in_tlp;  // a TLP is being presented (SOP sent, EOP not yet)

  // ready history: rdy_d[i] = tx_ready (i+1) cycles before the current cycle
  logic [RL-2:0] rdy_d;

  // Data segments per beat: the TLP's DWs still to place, from its header
  logic [7:0] dw_left;  // DWs of the current core TLP not yet pushed
  wire [9:0] hdr_len = core_hdr[105:96];
  wire hdr_data = core_hdr[126];  // Fmt[1]: TLP has a payload
  // DWs of this TLP left at this beat (the first beat starts the count)
  wire [9:0] beat_left = (core_hvalid && core_sop) ?
      ((core_dvalid && hdr_data) ? ((hdr_len == 10'd0) ? 10'd1023 : hdr_len) : 10'd0) :
      {2'b0, dw_left};
  wire [2:0] beat_nseg = (beat_left >= 10'd32) ? 3'd4 : 3'((beat_left + 10'd7) >> 3);

  wire push = (core_hvalid || core_dvalid) && core_ready;
  wire head_sop = flg[rptr][4];
  wire head_eop = flg[rptr][3];
  wire [2:0] head_nseg = flg[rptr][2:0];
  // At this edge we decide what is presented in the next cycle k = c+1.
  // Legal only if ready was high in cycle k-RL = c+1-RL (rdy_d[RL-2]).
  // A TLP is started only when it is completely buffered.
  wire send = (count != '0) && rdy_d[RL-2] && (in_tlp || (head_sop && tlps != '0));

  assign core_ready = not_full;
  wire [AW:0] count_n = count + (AW + 1)'(push) - (AW + 1)'(send);

  // The free slot at wptr is written whenever there is one, whether or not
  // a beat is pushed: the write enable is one register, not the count
  // compare and the core's valid (timing: build 0x3D, count -> mem -0.010
  // ns). Only push advances wptr, so an unpushed write is overwritten.
  always_ff @(posedge clk) begin
    if (not_full) begin
      mem[wptr] <= {core_sop && core_hvalid, core_eop, beat_nseg, core_data, core_hdr};
      flg[wptr] <= {core_sop && core_hvalid, core_eop, beat_nseg};
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      wptr <= '0;
      rptr <= '0;
      count <= '0;
      not_full <= 1'b1;
      tlps <= '0;
      in_tlp <= 1'b0;
      dw_left <= '0;
      rdy_d <= '0;
      tx_hvalid <= 1'b0;
      tx_sop <= 1'b0;
      tx_dvalid <= '0;
      tx_eop <= '0;
    end else begin
      rdy_d <= (RL - 1)'({rdy_d, tx_ready});  // shift in, drop oldest
      if (push) begin
        wptr <= wptr + 1'b1;
        dw_left <= (beat_left > 10'd32) ? 8'(beat_left - 10'd32) : 8'd0;
      end
      if (send) rptr <= rptr + 1'b1;
      count <= count_n;
      not_full <= count_n != (AW + 1)'(DEPTH);
      tlps <= tlps + (AW + 1)'(push && core_eop) - (AW + 1)'(send && head_sop);
      if (send) in_tlp <= !head_eop;

      tx_hvalid <= send && head_sop;
      tx_sop <= send && head_sop;
      for (int s = 0; s < 4; s++) begin
        tx_dvalid[s] <= send && (3'(s) < head_nseg);
        // EOP on the last data segment of the last beat; st0 for a TLP
        // without data
        tx_eop[s] <= send && head_eop &&
            ((head_nseg == 3'd0) ? (s == 0) : (3'(s) == head_nseg - 3'd1));
      end
    end
  end

  always_ff @(posedge clk) begin
    if (send) begin
      tx_hdr <= mem[rptr][127:0];
      for (int s = 0; s < 4; s++) tx_data[s] <= mem[rptr][128+s*256+:256];
    end
  end

endmodule
