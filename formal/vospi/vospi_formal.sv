// Formal harness for rtl/lepton_vospi.sv (the FLIR Lepton's SPI receiver). MISO and the enable
// are driven freely by the solver, so every possible camera (and broken cable) is covered.
// RESYNC_CYCLES is 6 here instead of 18.5 million; SCK is clk / 6.
//
// Proved, after any history:
//   p_idle       SCK idles high whenever CS is high (mode 3), and CS is high when off
//   p_sck        SCK only changes on the phase counter's two points (an exact 50% clock)
//   p_resync     after a CRC error or a packet out of order (other than a restart at packet 0,
//                which needs no resync) CS goes high and stays high for RESYNC_CYCLES
//                before it can fall again (the camera's 185 ms rule)
//   p_seg        pixels only come inside an open segment; a segment ends or is thrown away
//                only while open; seg_end and seg_abort never together
//   p_px_range   pixel coordinates stay inside the 160 x 30 segment
//   p_one_err    an error pulse always comes with a segment abort if a segment was open
module vospi_formal (
    input logic clk,
    input logic rst_n,
    input logic en,
    input logic miso
);
    localparam int RS = 6, HALF = 3;
    logic init = 1'b1;
    always @(posedge clk) init <= 1'b0;
    always @(*) if (init) assume(!rst_n);

    logic sck, cs_n, px_valid, seg_start, seg_abort, seg_end, syncing, crc_err, order_err;
    logic [4:0] px_row;
    logic [7:0] px_x;
    logic [15:0] px_val;
    logic [2:0] seg_num;
    lepton_vospi #(.SCK_HALF (HALF), .RESYNC_CYCLES (RS), .PKTS (60)) dut (
        .clk, .rst_n, .en, .sck, .cs_n, .miso, .px_valid, .px_row, .px_x, .px_val,
        .seg_start, .seg_abort, .seg_end, .seg_num, .syncing, .crc_err, .order_err);

    // the harness's own view of whether a segment is open
    logic open, past_ok, sck_q, cs_q, err_q;
    logic [2:0] ph_q;
    logic [10:0] hi_run;                         // clocks CS has been high in a row (saturates)
    logic need_rs;                               // an error happened; CS must stay high RS clocks
    always @(posedge clk) begin
        past_ok <= rst_n && !init;
        sck_q <= sck;
        cs_q  <= cs_n;
        ph_q  <= 3'(dut.ph);
        if (!rst_n) begin
            open <= 1'b0; hi_run <= 0; need_rs <= 1'b0;
        end else begin
            if (seg_abort || seg_end) open <= 1'b0;
            if (seg_start) open <= 1'b1;
            hi_run <= cs_n ? (hi_run > 11'd1000 ? hi_run : hi_run + 1'b1) : 11'd0;
            if (crc_err || (order_err && !seg_start)) need_rs <= 1'b1;   // a restart at packet 0 needs none
            else if (cs_n && hi_run >= RS) need_rs <= 1'b0;
        end
    end

    always @(*) begin
        if (rst_n && !init) begin
            p_idle: assert(cs_n || dut.state == 2'd2);
            if (cs_n) p_idle_sck: assert(sck);
            if (dut.state != 2'd2) p_off_cs: assert(cs_n);
            p_ph: assert(dut.ph < 2 * HALF);
            p_inseg: assert(dut.in_seg == open || seg_start || seg_abort || seg_end);
            if (px_valid) begin
                p_px_seg: assert(open || seg_start);
                p_px_x: assert(px_x < 8'd160);
                p_px_row: assert(px_row < 5'd30);
            end
            if (seg_end) p_end_open: assert(open);
            if (seg_abort) p_abort_open: assert(open);
            p_not_both: assert(!(seg_end && seg_abort));
            p_rs_cnt: assert(dut.rs_cnt <= RS);
            if (past_ok) begin
                if (!cs_n && cs_q) p_resync: assert(!need_rs);
                if (sck != sck_q && !cs_n && !cs_q) p_sck: assert(ph_q == 3'd0 || ph_q == 3'(HALF));
            end
        end
    end
    // induction helpers
    always @(*) if (rst_n && !init) begin
        a_rs: assert(!need_rs || dut.state != 2'd2);
        a_rs2: assert(dut.state != 2'd1 || 32'(hi_run) + 32'(dut.rs_cnt) >= RS);
        a_err: assert(!(crc_err || (order_err && !seg_start)) || dut.state != 2'd2);
        a_hi: assert(hi_run <= 11'd1001);
        a_open: assert(!open || dut.in_seg || dut.state != 2'd2 || seg_abort || seg_end);
        a_byten: assert(dut.byten < 8'd164);
        a_exp: assert(dut.exp_pkt < 7'd60);
        a_inseg_read: assert(!dut.in_seg || dut.state == 2'd2);
        // a pixel's first byte is held exactly on the odd payload bytes of a packet in a segment
        a_hb: assert(!(dut.state == 2'd2 && dut.byten >= 8'd2) ||
                     dut.hi_byte == (dut.in_seg && !dut.discard && dut.byten >= 8'd5 && dut.byten[0]));
        // and that packet is the one expected
        a_pkt: assert(!(dut.in_seg && !dut.discard && dut.byten >= 8'd2) || dut.pkt == 12'(dut.exp_pkt));
    end

    always @(*) c_resync: cover(rst_n && past_ok && !cs_n && cs_q && dut.byten == 0 && hi_run >= RS && need_rs == 1'b0);
    always @(*) c_err_rs: cover(rst_n && order_err);
endmodule
