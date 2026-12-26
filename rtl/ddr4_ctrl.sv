//-----------------------------------------------------------------------------
// ddr4_ctrl - DDR4 command scheduler on the EMIF hard PHY (AFI, quarter rate)
//-----------------------------------------------------------------------------
// Everything runs on afi_clk (docs/4-ddr4/mas.md). Takes 64 B line
// requests in order and returns read data in order.
//
//   * open-page policy: a row stays open until a request needs another row
//     in the same bank (PRE, then ACT) or a refresh closes all banks
//   * one command per afi cycle, all in slot 0 (RD / WR need slot 0 for
//     afi_rdata_en_full); every timing rule is a down-counter in afi cycles
//     (4 memory clocks), set when the command that starts the rule issues
//   * columns are issued back to back (tCCD_S between bank groups, tCCD_L
//     within one); reads are pipelined (up to MAXRD in flight, data comes
//     back in order); a request that needs PRE / ACT waits for its turn
//   * write data leaves afi_wlat cycles after WR from a small ring; DQS
//     preamble one cycle before the first beat of a run, ODT while data is
//     pending (afi_wlat >= 1)
//   * refresh: when due, new commands stop, open banks are precharged (PREA)
//     once their tRAS / tRTP / write recovery have passed, REF, then tRFC
//   * a read that gets no data for RD_TIMEOUT cycles answers with all ones
//     and rsp_timeout
//
// Timing parameters in afi cycles, from the DDR4-2666 preset values in
// memory clocks (0.75 ns, 4 per afi cycle), rounded up; tFAW for a x16 part.
//-----------------------------------------------------------------------------

module ddr4_ctrl #(
    parameter int TRCD       = 5,     // 18 ck
    parameter int TRP        = 5,     // 18 ck
    parameter int TRAS       = 11,    // 43 ck
    parameter int TRC        = 16,    // 61 ck
    parameter int TRTP       = 3,     // 10 ck
    parameter int WR2PRE     = 11,    // CWL + 4 + tWR = 40 ck, +1 margin
    parameter int TRRD_S     = 1,     // 4 ck
    parameter int TRRD_L     = 2,     // 6 ck
    parameter int TFAW       = 10,    // 40 ck
    parameter int TCCD_S     = 1,     // 4 ck
    parameter int TCCD_L     = 2,     // 6 ck
    parameter int WR2RD_S    = 7,     // CWL + 4 + tWTR_S = 23 ck, +1 margin
    parameter int WR2RD_L    = 9,     // CWL + 4 + tWTR_L = 29 ck, +1 margin
    parameter int RD2WR      = 4,     // CL + 4 + 2 - CWL = 11 ck, +1 margin
    parameter int TRFC       = 120,   // 467 ck, +margin
    parameter int TREFI      = 2500,  // 7.5 us (tREFI 7.8 us)
    parameter int RD_TIMEOUT = 255,
    parameter int MAXRD      = 24     // reads in flight
) (
    input logic afi_clk,
    input logic afi_reset_n,

    // Line request (valid / ready), tag returned with the read data
    input  logic         req_valid,
    output logic         req_ready,
    input  logic         req_port,
    input  logic         req_write,
    input  logic [  1:0] req_bg,
    input  logic [  1:0] req_ba,
    input  logic [ 16:0] req_row,
    input  logic [  6:0] req_col,
    input  logic [511:0] req_data,
    input  logic [ 63:0] req_mask,

    // Read data, in order, one cycle per line (no back pressure)
    output logic         rsp_valid,
    output logic         rsp_port,
    output logic         rsp_timeout,
    output logic [511:0] rsp_data,

    output logic        ready,   // calibrated and precharged
    output logic        idle,    // nothing queued, no write data or read pending
    output logic [ 5:0] wlat_o,  // afi_wlat captured at calibration
    output logic [31:0] refcnt,  // refreshes issued

    // AFI
    input  logic         afi_cal_success,
    input  logic [  5:0] afi_wlat,
    output logic [ 67:0] afi_addr,
    output logic [  7:0] afi_ba,
    output logic [  7:0] afi_bg,
    output logic [  3:0] afi_cs_n,
    output logic [  3:0] afi_act_n,
    output logic [  3:0] afi_odt,
    output logic [ 71:0] afi_dm_n,
    output logic [  3:0] afi_dqs_burst,
    output logic [  3:0] afi_wdata_valid,
    output logic [575:0] afi_wdata,
    output logic [  3:0] afi_rdata_en_full,
    input  logic [575:0] afi_rdata,
    input  logic [  3:0] afi_rdata_valid
);

  // DDR4 command on slot 0: {A16 RAS_n, A15 CAS_n, A14 WE_n}
  localparam logic [2:0] C_RD = 3'b101;
  localparam logic [2:0] C_WR = 3'b100;
  localparam logic [2:0] C_PRE = 3'b010;
  localparam logic [2:0] C_REF = 3'b001;

  localparam int FD = 4;  // request FIFO depth
  localparam int WD = 8;  // write data ring depth
  localparam int TD = 32;  // read tag FIFO depth

  typedef struct packed {
    logic         port;
    logic         write;
    logic [1:0]   bg;
    logic [1:0]   ba;
    logic [16:0]  row;
    logic [6:0]   col;
    logic [63:0]  mask;
    logic [511:0] data;
  } rq_t;

  task automatic cmd_slot0(input logic act, input logic [16:0] a, input logic [1:0] ba,
                           input logic [1:0] bg);
    afi_cs_n  <= 4'b1110;
    afi_act_n <= {3'b111, !act};
    afi_addr  <= {51'b0, a};
    afi_ba    <= {6'b0, ba};
    afi_bg    <= {6'b0, bg};
  endtask

  // Column command address: A16-A14 command, A12 BC_n = 1 (BL8), A10 = 0
  function automatic logic [16:0] col_addr(input logic [2:0] c, input logic [6:0] col);
    return {c, 1'b0, 1'b1, 1'b0, 1'b0, col, 3'b000};
  endfunction

  function automatic logic [6:0] mx(input logic [6:0] a, input int b);
    return (a > 7'(b)) ? a : 7'(b);
  endfunction

  //===========================================================================
  // State
  //===========================================================================
  logic init_done, ref_due;
  logic [15:0] ref_cnt;
  logic [5:0] tick;

  // Request FIFO (registers: the head register loads from it, timing)
  (* ramstyle = "logic" *) rq_t f_q[FD];
  logic [1:0] f_wp, f_rp;
  logic [ 2:0] f_cnt;

  // Banks {bg, ba}
  logic [15:0] b_open;
  logic [16:0] b_row  [16];
  logic [ 6:0] c_act  [16];  // cycles until ACT is allowed (tRP, tRC, tRFC)
  logic [ 6:0] c_col  [16];  // until RD / WR (tRCD)
  logic [ 6:0] c_pre  [16];  // until PRE (tRAS, tRTP, write recovery)

  // Bank-group and global rules
  logic [6:0] c_rrd_s, c_ccd_s, c_wtr_s, c_rtw;
  logic [6:0] c_rrd_l[4], c_ccd_l[4], c_wtr_l[4], c_faw[4];
  logic [  1:0] faw_ptr;

  // Write data ring: pushed with WR, popped wlat cycles later
  logic [511:0] w_data  [WD];
  logic [ 63:0] w_mask  [WD];
  logic [  5:0] w_stamp [WD];
  logic [2:0] w_wp, w_rp;
  logic [3:0] w_cnt;

  // Reads in flight, tags in order
  logic t_q[TD];
  logic [4:0] t_wp, t_rp;
  logic [5:0] inflight;
  logic [8:0] rd_tmr;

  logic [5:0] wlat_r;
  assign wlat_o = wlat_r;

  //===========================================================================
  // Scheduling decision
  //===========================================================================
  // Head request in registers. h_match: the bank's row is the head's row,
  // compared when the head loads (b_row of that bank changes only by the
  // head's own ACT, which sets it), so the decision has no row compare
  rq_t h;
  logic h_valid, h_match;
  wire [3:0] hb = {h.bg, h.ba};
  wire hit = b_open[hb] && h_match;

  wire wr_room = w_cnt < 4'(WD - 1);
  wire rd_room = inflight < 6'(MAXRD);

  wire        col_ok = hit && c_col[hb] == 0 && c_ccd_s == 0 && c_ccd_l[h.bg] == 0
      && (h.write ? (c_rtw == 0 && wr_room)
                  : (c_wtr_s == 0 && c_wtr_l[h.bg] == 0 && rd_room));
  wire pre_ok = b_open[hb] && !hit && c_pre[hb] == 0;
  wire        act_ok = !b_open[hb] && c_act[hb] == 0 && c_rrd_s == 0 && c_rrd_l[h.bg] == 0
      && c_faw[faw_ptr] == 0;

  logic prea_ok, all_act_ok;
  always_comb begin
    prea_ok    = 1'b1;
    all_act_ok = 1'b1;
    for (int i = 0; i < 16; i++) begin
      if (b_open[i] && c_pre[i] != 0) prea_ok = 1'b0;
      if (c_act[i] != 0) all_act_ok = 1'b0;
    end
  end

  logic do_prea, do_ref, do_act, do_pre, do_rd, do_wr;
  always_comb begin
    do_prea = 1'b0;
    do_ref  = 1'b0;
    do_act  = 1'b0;
    do_pre  = 1'b0;
    do_rd   = 1'b0;
    do_wr   = 1'b0;
    if (init_done) begin
      if (ref_due) begin
        if (b_open != 16'h0) do_prea = prea_ok;
        else do_ref = all_act_ok;
      end else if (h_valid) begin
        do_rd  = col_ok && !h.write;
        do_wr  = col_ok && h.write;
        do_pre = pre_ok;
        do_act = act_ok;
      end
    end
  end

  assign req_ready = init_done && f_cnt != 3'(FD);
  wire f_push = req_valid && req_ready;
  wire h_done = do_rd || do_wr;  // head served
  wire f_pop = f_cnt != 0 && (!h_valid || h_done);  // next head loads
  rq_t f_head;
  assign f_head = f_q[f_rp];

  //===========================================================================
  // Write data: due wlat cycles after the WR command
  //===========================================================================
  wire [5:0] w_age = tick - w_stamp[w_rp];
  wire w_due = w_cnt != 0 && w_age == wlat_r;
  wire w_pre_next = w_cnt != 0 && wlat_r >= 6'd2 && w_age == wlat_r - 6'd1;

  //===========================================================================
  // Read data: in order, timeout on the oldest
  //===========================================================================
  wire rd_got = (afi_rdata_valid != 4'h0) && inflight != 0;
  wire rd_to = !rd_got && inflight != 0 && rd_tmr == 0;
  logic [511:0] rd_ext;
  always_comb begin
    for (int b = 0; b < 8; b++) rd_ext[b*64+:64] = afi_rdata[b*72+:64];
  end

  assign idle = f_cnt == 0 && !h_valid && w_cnt == 0 && inflight == 0;

  always_ff @(posedge afi_clk or negedge afi_reset_n) begin
    if (!afi_reset_n) begin
      init_done         <= 1'b0;
      ready             <= 1'b0;
      ref_due           <= 1'b0;
      ref_cnt           <= 16'(TREFI);
      refcnt            <= '0;
      tick              <= '0;
      wlat_r            <= '0;
      f_wp              <= '0;
      f_rp              <= '0;
      f_cnt             <= '0;
      h                 <= '0;
      h_valid           <= 1'b0;
      h_match           <= 1'b0;
      b_open            <= '0;
      c_rrd_s           <= '0;
      c_ccd_s           <= '0;
      c_wtr_s           <= '0;
      c_rtw             <= '0;
      faw_ptr           <= '0;
      w_wp              <= '0;
      w_rp              <= '0;
      w_cnt             <= '0;
      t_wp              <= '0;
      t_rp              <= '0;
      inflight          <= '0;
      rd_tmr            <= 9'(RD_TIMEOUT);
      rsp_valid         <= 1'b0;
      rsp_port          <= 1'b0;
      rsp_timeout       <= 1'b0;
      rsp_data          <= '0;
      afi_cs_n          <= 4'hF;
      afi_act_n         <= 4'hF;
      afi_addr          <= '0;
      afi_ba            <= '0;
      afi_bg            <= '0;
      afi_odt           <= 4'h0;
      afi_dqs_burst     <= 4'h0;
      afi_wdata_valid   <= 4'h0;
      afi_rdata_en_full <= 4'h0;
      for (int i = 0; i < 16; i++) begin
        b_row[i] <= '0;
        c_act[i] <= '0;
        c_col[i] <= '0;
        c_pre[i] <= '0;
      end
      for (int g = 0; g < 4; g++) begin
        c_rrd_l[g] <= '0;
        c_ccd_l[g] <= '0;
        c_wtr_l[g] <= '0;
        c_faw[g]   <= '0;
      end
    end else begin
      tick              <= tick + 1'b1;
      // Default: deselect, no data
      afi_cs_n          <= 4'hF;
      afi_act_n         <= 4'hF;
      afi_odt           <= 4'h0;
      afi_dqs_burst     <= 4'h0;
      afi_wdata_valid   <= 4'h0;
      afi_rdata_en_full <= 4'h0;

      // Timers
      for (int i = 0; i < 16; i++) begin
        if (c_act[i] != 0) c_act[i] <= c_act[i] - 1'b1;
        if (c_col[i] != 0) c_col[i] <= c_col[i] - 1'b1;
        if (c_pre[i] != 0) c_pre[i] <= c_pre[i] - 1'b1;
      end
      for (int g = 0; g < 4; g++) begin
        if (c_rrd_l[g] != 0) c_rrd_l[g] <= c_rrd_l[g] - 1'b1;
        if (c_ccd_l[g] != 0) c_ccd_l[g] <= c_ccd_l[g] - 1'b1;
        if (c_wtr_l[g] != 0) c_wtr_l[g] <= c_wtr_l[g] - 1'b1;
        if (c_faw[g] != 0) c_faw[g] <= c_faw[g] - 1'b1;
      end
      if (c_rrd_s != 0) c_rrd_s <= c_rrd_s - 1'b1;
      if (c_ccd_s != 0) c_ccd_s <= c_ccd_s - 1'b1;
      if (c_wtr_s != 0) c_wtr_s <= c_wtr_s - 1'b1;
      if (c_rtw != 0) c_rtw <= c_rtw - 1'b1;

      // Refresh timer (runs once calibrated and precharged)
      if (init_done && c_act[0] == 0) ready <= 1'b1;
      if (ready) begin
        if (ref_cnt == 0) begin
          ref_cnt <= 16'(TREFI);
          ref_due <= 1'b1;
        end else ref_cnt <= ref_cnt - 1'b1;
      end

      // Request FIFO
      if (f_push) begin
        f_q[f_wp] <= '{
            port: req_port,
            write: req_write,
            bg: req_bg,
            ba: req_ba,
            row: req_row,
            col: req_col,
            mask: req_mask,
            data: req_data
        };
        f_wp <= f_wp + 1'b1;
      end
      if (f_pop) f_rp <= f_rp + 1'b1;
      f_cnt <= f_cnt + 3'(f_push) - 3'(f_pop);

      // Head register
      if (f_pop) begin
        h       <= f_head;
        h_match <= b_row[{f_head.bg, f_head.ba}] == f_head.row;
      end
      if (f_pop) h_valid <= 1'b1;
      else if (h_done) h_valid <= 1'b0;

      // Calibration done: precharge all banks
      if (!init_done && afi_cal_success) begin
        wlat_r <= afi_wlat;
        cmd_slot0(1'b0, {C_PRE, 3'b000, 1'b1, 10'b0}, 2'b0, 2'b0);
        for (int i = 0; i < 16; i++) c_act[i] <= 7'(TRP - 1);
        init_done <= 1'b1;
      end

      // Refresh
      if (do_prea) begin
        cmd_slot0(1'b0, {C_PRE, 3'b000, 1'b1, 10'b0}, 2'b0, 2'b0);
        b_open <= '0;
        for (int i = 0; i < 16; i++) c_act[i] <= mx(c_act[i], TRP - 1);
      end
      if (do_ref) begin
        cmd_slot0(1'b0, {C_REF, 14'b0}, 2'b0, 2'b0);
        ref_due <= 1'b0;
        refcnt  <= refcnt + 1'b1;
        for (int i = 0; i < 16; i++) c_act[i] <= 7'(TRFC - 1);
      end

      // Request commands
      if (do_pre) begin
        cmd_slot0(1'b0, {C_PRE, 14'b0}, h.ba, h.bg);
        b_open[hb] <= 1'b0;
        c_act[hb]  <= mx(c_act[hb], TRP - 1);
      end
      if (do_act) begin
        cmd_slot0(1'b1, h.row, h.ba, h.bg);
        b_open[hb] <= 1'b1;
        b_row[hb] <= h.row;
        h_match <= 1'b1;
        c_col[hb] <= 7'(TRCD - 1);
        c_pre[hb] <= 7'(TRAS - 1);
        c_act[hb] <= 7'(TRC - 1);
        c_rrd_s <= 7'(TRRD_S - 1);
        c_rrd_l[h.bg] <= 7'(TRRD_L - 1);
        c_faw[faw_ptr] <= 7'(TFAW - 1);
        faw_ptr <= faw_ptr + 1'b1;
      end
      if (do_rd || do_wr) begin
        cmd_slot0(1'b0, col_addr(do_wr ? C_WR : C_RD, h.col), h.ba, h.bg);
        c_ccd_s <= 7'(TCCD_S - 1);
        c_ccd_l[h.bg] <= 7'(TCCD_L - 1);
      end
      if (do_rd) begin
        afi_rdata_en_full <= 4'hF;
        c_pre[hb] <= mx(c_pre[hb], TRTP - 1);
        c_rtw <= 7'(RD2WR - 1);
        t_q[t_wp] <= h.port;
        t_wp <= t_wp + 1'b1;
      end
      if (do_wr) begin
        c_pre[hb] <= mx(c_pre[hb], WR2PRE - 1);
        c_wtr_s <= 7'(WR2RD_S - 1);
        c_wtr_l[h.bg] <= 7'(WR2RD_L - 1);
        w_data[w_wp] <= h.data;
        w_mask[w_wp] <= h.mask;
        w_stamp[w_wp] <= tick;
        w_wp <= w_wp + 1'b1;
      end

      // Write data and DQS / ODT
      if (w_due) begin
        afi_dqs_burst   <= 4'hF;
        afi_wdata_valid <= 4'hF;
        w_rp            <= w_rp + 1'b1;
      end else if (w_pre_next || (do_wr && wlat_r == 6'd1)) begin
        afi_dqs_burst <= 4'b1000;
      end
      if (do_wr || w_cnt != 0) afi_odt <= 4'hF;
      w_cnt <= w_cnt + 4'(do_wr) - 4'(w_due);

      // Read data in order
      rsp_valid   <= rd_got || rd_to;
      rsp_timeout <= rd_to;
      rsp_port    <= t_q[t_rp];
      rsp_data    <= rd_to ? '1 : rd_ext;
      if (rd_got || rd_to) t_rp <= t_rp + 1'b1;
      inflight <= inflight + 6'(do_rd) - 6'(rd_got || rd_to);
      if (inflight == 0 || rd_got || rd_to) rd_tmr <= 9'(RD_TIMEOUT);
      else if (rd_tmr != 0) rd_tmr <= rd_tmr - 1'b1;
    end
  end

  // Write data and data mask (no reset): valid only with afi_wdata_valid.
  // afi_dm_n bit b*9+k is byte k of beat b (1 = written, DDR4 DM_n)
  always_ff @(posedge afi_clk) begin
    for (int b = 0; b < 8; b++) begin
      afi_wdata[b*72+:72] <= {8'h00, w_data[w_rp][b*64+:64]};
      afi_dm_n[b*9+:9]    <= {1'b1, w_mask[w_rp][b*8+:8]};
    end
  end

endmodule
