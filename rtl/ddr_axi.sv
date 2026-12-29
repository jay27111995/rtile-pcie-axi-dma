//-----------------------------------------------------------------------------
// ddr_axi - AXI slave for the DMA local port into the DDR4 sequencer
//-----------------------------------------------------------------------------
// Core clock side of DMA to DDR4 (docs/4-ddr4). Converts AXI bursts of DW
// bits (64..1024) into 64 B line requests for the sequencer in ddr_test
// (afi_clk), through two asynchronous FIFOs:
//   request  core -> afi: {write, line, data 512, byte mask 64}
//   response afi -> core: read data of one line, in request order (block
//            RAM, ddr_async_bfifo)
// Writes: W beats are merged into the line they belong to (byte mask from
// wstrb); a line is queued when the burst leaves it or ends; B is returned
// once the last line is queued (reads queue behind it, so a later read
// sees the data). Reads: the lines covering the burst are queued (at most
// RD_MAX in flight, within the response FIFO depth) and sliced into R beats.
// Writes one at a time; a read burst is taken while the previous one's R
// beats still leave, once all its lines are queued (v8: C2H reads ahead;
// up to v7 each burst waited for the previous one's last R beat, so every
// chunk paid the full DDR4 read latency).
// Address: byte address in the 8 GB DDR window, line = addr[32:6].
// Reset: the core reset (PCIe link reset, e.g. on every device open by
// vfio) and the EMIF afi reset are independent. Both FIFO sides and the
// core-side state reset when either asserts (each synchronized into the
// other clock), otherwise the two pointers of a FIFO disagree after a core
// reset and stale entries come out (build 0x36). port_rst_n tells the
// sequencer that the port is in reset.
//-----------------------------------------------------------------------------

module ddr_axi #(
    parameter int DW = 512
) (
    input logic clk,
    input logic rst_n,

    input  logic [    33:0] s_axi_awaddr,
    input  logic [     7:0] s_axi_awlen,
    input  logic            s_axi_awvalid,
    output logic            s_axi_awready,
    input  logic [  DW-1:0] s_axi_wdata,
    input  logic [DW/8-1:0] s_axi_wstrb,
    input  logic            s_axi_wlast,
    input  logic            s_axi_wvalid,
    output logic            s_axi_wready,
    output logic [     1:0] s_axi_bresp,
    output logic            s_axi_bvalid,
    input  logic            s_axi_bready,
    input  logic [    33:0] s_axi_araddr,
    input  logic [     7:0] s_axi_arlen,
    input  logic            s_axi_arvalid,
    output logic            s_axi_arready,
    output logic [  DW-1:0] s_axi_rdata,
    output logic [     1:0] s_axi_rresp,
    output logic            s_axi_rlast,
    output logic            s_axi_rvalid,
    input  logic            s_axi_rready,

    // afi_clk side (to the sequencer)
    input  logic         afi_clk,
    input  logic         afi_reset_n,
    output logic         req_valid,
    input  logic         req_pop,
    output logic         req_write,
    output logic [ 26:0] req_line,
    output logic [511:0] req_data,
    output logic [ 63:0] req_mask,
    input  logic         rsp_push,
    input  logic [511:0] rsp_data,
    output logic         port_rst_n,   // afi side: port out of reset
    // core side: lines to request, none allowed (DMA perf counter)
    output logic         line_wait
);

  //===========================================================================
  // Combined reset per clock: async assert, sync release (*_meta: first
  // stage, cut in fpga/ddr_test.sdc)
  //===========================================================================
  logic crs_meta, crs_n;  // core side: rst_n and afi_reset_n
  logic ars_meta, ars_n;  // afi side
  wire c_in_n = rst_n && afi_reset_n;
  always_ff @(posedge clk or negedge c_in_n)
    if (!c_in_n) {crs_n, crs_meta} <= 2'b00;
    else {crs_n, crs_meta} <= {crs_meta, 1'b1};
  always_ff @(posedge afi_clk or negedge c_in_n)
    if (!c_in_n) {ars_n, ars_meta} <= 2'b00;
    else {ars_n, ars_meta} <= {ars_meta, 1'b1};
  assign port_rst_n = ars_n;

  localparam int BB = DW / 8;  // bytes per beat
  // Lines per beat (DW > 512) and beats per line (DW < 512)
  localparam int LPB = (DW > 512) ? DW / 512 : 1;
  localparam int LLPB = (LPB > 1) ? $clog2(LPB) : 1;
  // Lines in flight. 16 (a register FIFO) limited C2H to 11.7 GB/s on
  // 0x5B; 32 in registers failed core timing by 0.159 ns (0x59), so the
  // response FIFO is a block RAM (ddr_async_bfifo, depth 2**RSP_LD)
  localparam int RD_MAX = 32;
  localparam int RSP_LD = 6;
  localparam int REQ_W = 1 + 27 + 512 + 64;

  //===========================================================================
  // FIFOs
  //===========================================================================
  // Request write registered (timing: the 512-bit write data goes into a
  // block RAM placed by the EMIF); req_afull leaves room for it
  logic req_wr_c, req_wr, req_full, req_afull;
  logic [REQ_W-1:0] req_wdata_c, req_wdata, req_rdata;
  always_ff @(posedge clk or negedge crs_n)
    if (!crs_n) req_wr <= 1'b0;
    else req_wr <= req_wr_c;
  always_ff @(posedge clk) req_wdata <= req_wdata_c;
  logic req_empty;
  ddr_async_fifo #(
      .W (REQ_W),
      .LD(4)
  ) u_req (
      .wclk(clk),
      .wrst_n(crs_n),
      .wr(req_wr),
      .wdata(req_wdata),
      .full(req_full),
      .afull(req_afull),
      .rclk(afi_clk),
      .rrst_n(ars_n),
      .rd(req_pop),
      .rdata(req_rdata),
      .empty(req_empty)
  );
  assign req_valid = !req_empty;
  assign {req_write, req_line, req_data, req_mask} = req_rdata;

  // Response FIFO in block RAM (never full: lines in flight <= RD_MAX <=
  // its depth)
  logic rsp_pop, rsp_empty;
  logic [511:0] rsp_line;
  ddr_async_bfifo #(
      .W (512),
      .LD(RSP_LD)
  ) u_rsp (
      .wclk(afi_clk),
      .wrst_n(ars_n),
      .wr(rsp_push),
      .wdata(rsp_data),
      .rclk(clk),
      .rrst_n(crs_n),
      .rd(rsp_pop),
      .rdata(rsp_line),
      .empty(rsp_empty)
  );

  //===========================================================================
  // Core side
  //===========================================================================
  typedef enum logic [2:0] {
    A_IDLE,
    A_W,      // collecting W beats
    A_WPUSH,  // DW > 512: queue the remaining lines of a beat
    A_B,
    A_R       // reading
  } ast_e;
  ast_e ast;

  // Write state
  logic [32:0] wa;  // byte address of the current beat (beat aligned)
  logic [511:0] lb_data;
  logic [63:0] lb_mask;
  logic [LPB*512-1:0] wbeat;  // DW > 512: the beat being queued
  logic [LPB*64-1:0] wbstrb;
  logic [LLPB-1:0] wl;  // DW > 512: next line of the beat to queue
  logic wbeat_last;

  // Read state
  logic [32:0] ra;  // byte address of the next R beat (beat aligned)
  logic [8:0] rbeats;  // R beats left
  logic [26:0] rq_line;  // next line to queue
  logic [26:0] rq_end;  // last line of the burst
  logic rq_done;
  logic [6:0] inflight;  // lines queued and not yet consumed
  // Next read bursts, taken while the current one's R beats leave: their
  // lines are queued at once (rq_*), their beats follow the current ones.
  // RPD deep: one pending burst of 8 lines did not cover the DDR4 latency
  // (simulation, 512 bits: the DMA port had a request 64 % of the time)
  localparam int RPD = 8;
  localparam int LRP = $clog2(RPD);
  logic [32:0] rp_ra[RPD];
  logic [8:0] rp_beats[RPD];
  logic [LRP-1:0] rp_wp, rp_rp;
  logic [LRP:0] rp_cnt;
  wire rp_v = rp_cnt != '0;
  logic [LLPB-1:0] rl;  // DW > 512: lines of the current beat collected
  // DW > 512: lines of the R beat collected so far (512 bits for DW 1024)
  localparam int RCW = (DW > 512) ? DW - 512 : 512;
  logic [RCW-1:0] rcol;

  wire [32:0] aw_beat = {s_axi_awaddr[32:$clog2(BB)], {$clog2(BB) {1'b0}}};
  wire [32:0] ar_beat = {s_axi_araddr[32:$clog2(BB)], {$clog2(BB) {1'b0}}};
  // Last line of a burst: last byte = start + beats * BB - 1
  wire [26:0] ar_end_line = 27'((34'(ar_beat) + (34'(s_axi_arlen) + 34'd1) * 34'(BB) - 34'd1) >> 6);

  // Byte offset of a beat inside its line (DW < 512)
  function automatic logic [5:0] loff(input logic [32:0] a);
    return (DW < 512) ? a[5:0] : 6'd0;
  endfunction

  // Beat data placed at its offset in a line (DW <= 512)
  function automatic logic [511:0] place_d(input logic [DW-1:0] d, input logic [5:0] off);
    logic [511:0] x;
    x = '0;
    if (DW <= 512) x = 512'(d) << (32'(off) * 8);
    return x;
  endfunction
  function automatic logic [63:0] place_m(input logic [DW/8-1:0] m, input logic [5:0] off);
    logic [63:0] x;
    x = '0;
    if (DW <= 512) x = 64'(m) << off;
    return x;
  endfunction

  wire w_fire = s_axi_wvalid && s_axi_wready;
  // A read burst taken in A_R (arready: all lines of the newest burst
  // queued, no burst pending), and the request-side state after this cycle
  wire ar_take = (ast == A_R) && s_axi_arvalid && s_axi_arready;
  logic rq_done_n;
  logic [LRP:0] rp_cnt_n;
  // Read line request (A_R), on its own: rq_line / rq_done / inflight use it
  // instead of req_wr_c, whose W-side term put s_axi_wready -> rq_done on a
  // timing path (0x4C, -0.192 ns; masked by ast, but not for timing)
  wire rd_req_c = (ast == A_R) && !rq_done && !req_afull && inflight < 7'(RD_MAX);
  assign line_wait = (ast == A_R) && !rq_done && !rd_req_c;
  assign rq_done_n = ar_take ? 1'b0 : (rq_done || (rd_req_c && rq_line == rq_end));
  wire rp_pop = (ast == A_R) && rbeats == 9'd0 && rp_v;
  assign rp_cnt_n = rp_cnt + (LRP + 1)'(ar_take) - (LRP + 1)'(rp_pop);
  // A line at the head of the response FIFO can be used for an R beat
  wire r_take = (ast == A_R) && !rsp_empty && (!s_axi_rvalid || s_axi_rready) && rbeats != 0;
  // DW > 512: the line completes a beat
  wire r_full_beat = (DW <= 512) || (32'(rl) == LPB - 1);
  // DW <= 512: the beat ends its line (or the burst)
  wire w_line_end = (DW >= 512) || (32'(loff(wa)) + BB == 64);

  always_comb begin
    req_wr_c    = 1'b0;
    req_wdata_c = '0;
    rsp_pop   = 1'b0;
    case (ast)
      A_W:
      if (w_fire) begin
        if (DW <= 512) begin
          if (w_line_end || s_axi_wlast) begin
            req_wr_c = 1'b1;
            req_wdata_c = {
              1'b1,
              wa[32:6],
              lb_data | place_d(s_axi_wdata, loff(wa)),
              lb_mask | place_m(s_axi_wstrb, loff(wa))
            };
          end
        end else begin
          req_wr_c = 1'b1;
          req_wdata_c = {1'b1, wa[32:6], 512'(s_axi_wdata), 64'(s_axi_wstrb)};
        end
      end
      A_WPUSH: begin
        req_wr_c = !req_afull;
        req_wdata_c = {1'b1, wa[32:6] + 27'(wl), wbeat[32'(wl)*512+:512], wbstrb[32'(wl)*64+:64]};
      end
      A_R: begin
        if (rd_req_c) begin
          req_wr_c = 1'b1;
          req_wdata_c = {1'b0, rq_line, 512'b0, 64'b0};
        end
        // DW <= 512: pop when the beat taken is the last of its line or of
        // the burst; DW > 512: pop every line
        if (r_take && (DW > 512 || 32'(loff(ra)) + BB == 64 || rbeats == 9'd1)) rsp_pop = 1'b1;
      end
      default: ;
    endcase
  end

  // Read beat from the line at the head of the response FIFO
  function automatic logic [DW-1:0] slice(input logic [511:0] l, input logic [5:0] off);
    logic [DW-1:0] x;
    x = '0;
    if (DW <= 512) x = DW'(l >> (32'(off) * 8));
    return x;
  endfunction

  always_ff @(posedge clk or negedge crs_n) begin
    if (!crs_n) begin
      ast           <= A_IDLE;
      s_axi_awready <= 1'b1;
      s_axi_arready <= 1'b1;
      s_axi_wready  <= 1'b0;
      s_axi_bvalid  <= 1'b0;
      s_axi_bresp   <= 2'b00;
      s_axi_rvalid  <= 1'b0;
      s_axi_rresp   <= 2'b00;
      s_axi_rlast   <= 1'b0;
      wa            <= '0;
      lb_data       <= '0;
      lb_mask       <= '0;
      wl            <= '0;
      wbeat_last    <= 1'b0;
      ra            <= '0;
      rbeats        <= '0;
      rq_line       <= '0;
      rq_end        <= '0;
      rq_done       <= 1'b0;
      rp_wp         <= '0;
      rp_rp         <= '0;
      rp_cnt        <= '0;
      inflight      <= '0;
      rl            <= '0;
    end else begin
      // Lines in flight: + queued read, - consumed response
      inflight <= inflight + 7'(rd_req_c) - 7'(rsp_pop);
      case (ast)
        A_IDLE: begin
          if (s_axi_awvalid && s_axi_awready) begin
            wa            <= aw_beat;
            lb_data       <= '0;
            lb_mask       <= '0;
            s_axi_awready <= 1'b0;
            s_axi_arready <= 1'b0;
            s_axi_wready  <= !req_afull;
            ast           <= A_W;
          end else if (s_axi_arvalid && s_axi_arready) begin
            ra <= ar_beat;
            rbeats <= 9'(s_axi_arlen) + 9'd1;
            rq_line <= ar_beat[32:6];
            rq_end <= ar_end_line;
            rq_done <= 1'b0;
            rl <= '0;
            s_axi_awready <= 1'b0;
            s_axi_arready <= 1'b0;
            ast <= A_R;
          end
        end

        A_W: begin
          // wready registered: only while 2 entries are free (a beat queues
          // at most one line here)
          s_axi_wready <= !req_afull;
          if (w_fire) begin
            if (DW <= 512) begin
              if (w_line_end || s_axi_wlast) begin
                lb_data <= '0;
                lb_mask <= '0;
              end else begin
                lb_data <= lb_data | place_d(s_axi_wdata, loff(wa));
                lb_mask <= lb_mask | place_m(s_axi_wstrb, loff(wa));
              end
              wa <= wa + 33'(BB);
              if (s_axi_wlast) begin
                s_axi_wready <= 1'b0;
                s_axi_bvalid <= 1'b1;
                ast          <= A_B;
              end
            end else begin
              // First line queued now, the others in A_WPUSH
              wl           <= LLPB'(1);
              wbeat_last   <= s_axi_wlast;
              s_axi_wready <= 1'b0;
              ast          <= A_WPUSH;
            end
          end
        end

        A_WPUSH: begin
          if (!req_afull) begin
            wl <= wl + 1'b1;
            if (32'(wl) == LPB - 1) begin
              wa <= wa + 33'(BB);
              if (wbeat_last) begin
                s_axi_bvalid <= 1'b1;
                ast          <= A_B;
              end else begin
                s_axi_wready <= !req_afull;
                ast          <= A_W;
              end
            end
          end
        end

        A_B: begin
          if (s_axi_bvalid && s_axi_bready) begin
            s_axi_bvalid  <= 1'b0;
            s_axi_awready <= 1'b1;
            s_axi_arready <= 1'b1;
            ast           <= A_IDLE;
          end
        end

        A_R: begin
          // Request side: lines of the newest burst; the next burst is taken
          // (arready) once they are all queued and none is pending
          if (rd_req_c) begin
            rq_line <= rq_line + 1'b1;
            if (rq_line == rq_end) rq_done <= 1'b1;
          end
          if (ar_take) begin
            rq_line <= ar_beat[32:6];
            rq_end  <= ar_end_line;
            rq_done <= 1'b0;
            rp_wp   <= rp_wp + 1'b1;
          end
          rp_cnt <= rp_cnt_n;
          s_axi_arready <= rq_done_n && rp_cnt_n < (LRP + 1)'(RPD);
          // Response side: beats of the current burst, then the oldest
          // pending one (rbeats = 0: all beats of the current burst taken)
          if (rp_pop) begin
            ra     <= rp_ra[rp_rp];
            rbeats <= rp_beats[rp_rp];
            rl     <= '0;
            rp_rp  <= rp_rp + 1'b1;
          end
          if (s_axi_rvalid && s_axi_rready) begin
            s_axi_rvalid <= 1'b0;
            if (s_axi_rlast) begin
              s_axi_rlast <= 1'b0;
              // last beat of the last burst: back to idle
              if (rbeats == 9'd0 && !rp_v && !ar_take) begin
                s_axi_awready <= 1'b1;
                s_axi_arready <= 1'b1;
                ast           <= A_IDLE;
              end
            end
          end
          if (r_take) begin
            if (DW > 512) rl <= r_full_beat ? '0 : rl + 1'b1;
            if (r_full_beat) begin
              s_axi_rvalid <= 1'b1;
              s_axi_rlast  <= rbeats == 9'd1;
              ra           <= ra + 33'(BB);
              rbeats       <= rbeats - 1'b1;
            end
          end
        end

        default: ast <= A_IDLE;
      endcase
    end
  end

  // Wide data registers (no reset, timing): DW > 512 write beat, read
  // beat assembly and R data; pending read bursts
  always_ff @(posedge clk) begin
    if (ar_take) begin
      rp_ra[rp_wp]    <= ar_beat;
      rp_beats[rp_wp] <= 9'(s_axi_arlen) + 9'd1;
    end
    if (ast == A_W && w_fire) begin
      wbeat  <= (LPB * 512)'(s_axi_wdata);
      wbstrb <= (LPB * 64)'(s_axi_wstrb);
    end
    if (r_take) begin
      if (DW <= 512) s_axi_rdata <= slice(rsp_line, loff(ra));
      else begin
        rcol[32'(rl)*512+:512] <= rsp_line;
        if (r_full_beat) s_axi_rdata <= DW'({rsp_line, rcol});
      end
    end
  end

endmodule


//-----------------------------------------------------------------------------
// ddr_async_fifo - dual-clock FIFO, gray-coded pointers, show-ahead
// Storage xmem (registers, see below): written on wclk, read on rclk only
// after the write pointer has crossed (2 rclk flops), so every path out of
// xmem is cut in fpga/ddr_test.sdc. Pointer synchronizers are named *_meta.
//-----------------------------------------------------------------------------
module ddr_async_fifo #(
    parameter int W  = 32,
    parameter int LD = 4    // log2 depth
) (
    input  logic         wclk,
    input  logic         wrst_n,
    input  logic         wr,
    input  logic [W-1:0] wdata,
    output logic         full,
    output logic         afull,   // fewer than 4 entries free (registered)
    input  logic         rclk,
    input  logic         rrst_n,
    input  logic         rd,
    output logic [W-1:0] rdata,
    output logic         empty
);
  // Registers, not block RAM: the head is read combinationally (show-ahead)
  // as soon as the write pointer crosses. A block RAM registers the read
  // address, so an entry written after the address was taken read back
  // stale (build 0x35: multi-line DDR reads returned old lines).
  (* ramstyle = "logic" *) logic [W-1:0] xmem[2**LD];
  logic [LD:0] wbin, wgray, rbin, rgray;
  logic [LD:0] wq_meta, wq_sync;  // wgray in the rclk domain
  logic [LD:0] rq_meta, rq_sync;  // rgray in the wclk domain

  function automatic logic [LD:0] b2g(input logic [LD:0] b);
    return b ^ (b >> 1);
  endfunction

  // Write side
  wire [LD:0] wbin_n = wbin + (LD + 1)'(wr && !full);
  always_ff @(posedge wclk) if (wr && !full) xmem[wbin[LD-1:0]] <= wdata;
  function automatic logic [LD:0] g2b(input logic [LD:0] g);
    logic [LD:0] b;
    b[LD] = g[LD];
    for (int i = LD - 1; i >= 0; i--) b[i] = b[i+1] ^ g[i];
    return b;
  endfunction
  // Almost full, registered (timing: synchronized pointer -> gray decode ->
  // compare -> the writer's decision was one core cycle, build 0x3B -0.186
  // ns). From the next write pointer; one cycle old when used, so it leaves
  // one more entry than before: 3 for the write in the writer's register,
  // the one it decides now and the one decided with the stale flag
  wire [LD:0] used_n = wbin_n - g2b(rq_sync);
  always_ff @(posedge wclk or negedge wrst_n) begin
    if (!wrst_n) begin
      wbin    <= '0;
      wgray   <= '0;
      rq_meta <= '0;
      rq_sync <= '0;
      afull   <= 1'b0;
    end else begin
      wbin    <= wbin_n;
      wgray   <= b2g(wbin_n);
      rq_meta <= rgray;
      rq_sync <= rq_meta;
      afull   <= used_n >= (LD + 1)'(2 ** LD - 3);
    end
  end
  // Full: write pointer one lap ahead of the synchronized read pointer
  assign full = wgray == {~rq_sync[LD:LD-1], rq_sync[LD-2:0]};

  // Read side
  wire [LD:0] rbin_n = rbin + (LD + 1)'(rd && !empty);
  always_ff @(posedge rclk or negedge rrst_n) begin
    if (!rrst_n) begin
      rbin    <= '0;
      rgray   <= '0;
      wq_meta <= '0;
      wq_sync <= '0;
    end else begin
      rbin    <= rbin_n;
      rgray   <= b2g(rbin_n);
      wq_meta <= wgray;
      wq_sync <= wq_meta;
    end
  end
  assign empty = rgray == wq_sync;
  assign rdata = xmem[rbin[LD-1:0]];
endmodule

//-----------------------------------------------------------------------------
// ddr_async_bfifo - dual-clock FIFO with block RAM storage, show-ahead
// output from registers (v8: the DDR4 read response FIFO, deeper than a
// register FIFO can be at 500 MHz: 32 x 512 bits in registers failed by
// 0.159 ns on 0x59).
// Storage bmem (block RAM): written on wclk; read on rclk with a registered
// address, only for entries whose write pointer has already crossed (2
// rclk flops), so a read never sees an entry being written (build 0x35: a
// show-ahead read of a block RAM at the write position returned stale
// lines). The RAM output goes into a 2-entry register buffer (ob); rdata
// is its head, a register. Reads are issued while the buffer, counting the
// read in progress, has room. No write-side flow control: the writer
// keeps entries in use (RAM + buffer) at or below 2**LD + 2.
//-----------------------------------------------------------------------------
module ddr_async_bfifo #(
    parameter int W  = 512,
    parameter int LD = 6     // log2 RAM depth
) (
    input  logic         wclk,
    input  logic         wrst_n,
    input  logic         wr,
    input  logic [W-1:0] wdata,
    input  logic         rclk,
    input  logic         rrst_n,
    input  logic         rd,
    output logic [W-1:0] rdata,
    output logic         empty
);
  (* ramstyle = "M20K" *) logic [W-1:0] bmem[2**LD];
  logic [LD:0] wbin, wgray, rbin, rgray;
  logic [LD:0] wq_meta, wq_sync;  // wgray in the rclk domain

  function automatic logic [LD:0] b2g(input logic [LD:0] b);
    return b ^ (b >> 1);
  endfunction

  // Write side
  always_ff @(posedge wclk) if (wr) bmem[wbin[LD-1:0]] <= wdata;
  always_ff @(posedge wclk or negedge wrst_n) begin
    if (!wrst_n) begin
      wbin  <= '0;
      wgray <= '0;
    end else if (wr) begin
      wbin  <= wbin + 1'b1;
      wgray <= b2g(wbin + 1'b1);
    end
  end

  // Read side: RAM read of entry rbin (crossed) into q, one cycle later
  // into the output buffer
  wire ram_empty = rgray == wq_sync;
  logic [W-1:0] q;
  logic q_v;  // q holds a RAM read issued last cycle
  logic [W-1:0] ob[2];
  logic [1:0] ob_cnt;
  wire pop = rd && ob_cnt != 2'd0;
  // room after this cycle's pop for the read in progress and a new one
  wire ram_rd = !ram_empty && (3'(ob_cnt) + 3'(q_v) - 3'(pop) < 3'd2);
  always_ff @(posedge rclk) if (ram_rd) q <= bmem[rbin[LD-1:0]];
  always_ff @(posedge rclk or negedge rrst_n) begin
    if (!rrst_n) begin
      rbin    <= '0;
      rgray   <= '0;
      wq_meta <= '0;
      wq_sync <= '0;
      q_v     <= 1'b0;
      ob_cnt  <= '0;
    end else begin
      wq_meta <= wgray;
      wq_sync <= wq_meta;
      q_v     <= ram_rd;
      if (ram_rd) begin
        rbin  <= rbin + 1'b1;
        rgray <= b2g(rbin + 1'b1);
      end
      ob_cnt <= ob_cnt + 2'(q_v) - 2'(pop);
    end
  end
  // Output buffer as a shift register: head ob[0], q goes to the first free
  // entry after this cycle's pop (no reset: data only)
  always_ff @(posedge rclk) begin
    if (pop) ob[0] <= ob[1];
    if (q_v) begin
      if (ob_cnt - 2'(pop) == 2'd0) ob[0] <= q;
      else ob[1] <= q;
    end
  end
  assign rdata = ob[0];
  assign empty = ob_cnt == 2'd0;
endmodule
