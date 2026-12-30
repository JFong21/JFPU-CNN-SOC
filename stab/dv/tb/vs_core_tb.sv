// Testbench of the stabilizer core (vs_core) without the network: the video input is driven
// from a stimulus file the test writes (stab/dv/vsdv.py), the estimator's results and the VGA
// pins are written out for the test to compare with the bit-exact model.
//
// Stimulus (+in=<file>): records of
//     wait (4 bytes, little-endian: clocks before the pair)  pair (1)  flags (1: bit 0 new frame,
//     bit 1 new stream, bit 2 gaps: one idle clock after every few bytes)  960 bytes
// Outputs (+out=<prefix>):
//     <prefix>.me    for each frame processed: "F <n> <input frame> ..." and its features,
//                    matches, motion and correction (vsdv.parse_me)
//     <prefix>.vga   with +vga: every VGA frame on the pins after the first frame is on the
//                    screen: a header (shown frame, settings, sampling map) and 480 x 640 pixels
//                    of 2 bytes (r | g << 4, b) sampled at the pins at their place after VSYNC
// Settings: +ash=<0..3> +bypass +nozoom +layout=<0..3> (+layout2=<n> +layout2_at=<clock>),
// +tail=<vsyncs> after the last input (default 3), +cycles=<max>.
`timescale 1ns/1ps
module vs_core_tb;
    import vs_pkg::*;
    logic clk = 1'b0;
    always #10 clk = !clk;
    logic rst_n = 1'b0;
    int   cyc = 0;
    always @(posedge clk) cyc <= cyc + 1;
    initial begin repeat (5) @(posedge clk); rst_n = 1'b1; end

    logic       vin_valid = 1'b0, vin_sop = 1'b0, vin_newf = 1'b0, vin_news = 1'b0;
    logic [7:0] vin_data = '0;
    logic [6:0] vin_pair = '0;
    logic [1:0] ash_sel = '0, layout = '0;
    logic       bypass = 1'b0, zoom = 1'b1;
    logic [3:0] vga_r, vga_g, vga_b;
    logic       vga_hs, vga_vs;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [31:0] n_frames, n_fdrop, n_plost, n_proc, n_shown, n_skip, n_nofit, last_cycles, shown_id;
    corr_t       last_motion, last_corr;
    logic [5:0]  last_match, last_inl, last_feat;
    logic        busy;
    /* verilator lint_on UNUSEDSIGNAL */
    vs_core dut (.clk, .rst_n, .vin_valid, .vin_data, .vin_sop, .vin_pair, .vin_newf, .vin_news,
                 .ash_sel, .bypass, .zoom, .layout, .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs,
                 .n_frames, .n_fdrop, .n_plost, .n_proc, .n_shown, .n_skip, .n_nofit,
                 .last_motion, .last_corr, .last_match, .last_inl, .last_feat, .last_cycles, .shown_id, .busy);

    int  fin = 0, fme = 0, fvga = 0, tail = 3, maxcyc = 400_000_000;
    bit  do_vga = 1'b0;
    int  layout2 = -1, layout2_at = -1;
    initial begin
        string s;
        int v;
        if ($value$plusargs("in=%s", s)) fin = $fopen(s, "rb");
        if (fin == 0) begin $display("no +in"); $finish; end
        if ($value$plusargs("out=%s", s)) begin
            fme = $fopen({s, ".me"}, "w");
            if ($test$plusargs("vga")) begin fvga = $fopen({s, ".vga"}, "wb"); do_vga = 1'b1; end
        end
        if ($value$plusargs("ash=%d", v)) ash_sel = 2'(v);
        if ($value$plusargs("layout=%d", v)) layout = 2'(v);
        if ($test$plusargs("bypass")) bypass = 1'b1;
        if ($test$plusargs("nozoom")) zoom = 1'b0;
        void'($value$plusargs("tail=%d", tail));
        void'($value$plusargs("cycles=%d", maxcyc));
        void'($value$plusargs("layout2=%d", layout2));
        void'($value$plusargs("layout2_at=%d", layout2_at));
    end
    always @(posedge clk) if (cyc == layout2_at) layout <= 2'(layout2);

    // ---- the input -------------------------------------------------------------------------------
    int  in_frame = -1;           // input frame number (counts records with "new frame")
    bit  in_done = 1'b0;
    initial begin
        byte unsigned hdr [6];
        byte unsigned pl [960];
        int n, w;
        @(posedge rst_n);
        repeat (10) @(negedge clk);
        forever begin
            n = $fread(hdr, fin);
            if (n < 6) break;
            n = $fread(pl, fin);
            w = {hdr[3], hdr[2], hdr[1], hdr[0]};
            repeat (w) @(negedge clk);
            if (hdr[5][0]) in_frame++;
            for (int i = 0; i < 960; i++) begin
                vin_valid = 1'b1;
                vin_data  = pl[i];
                vin_sop   = i == 0;
                vin_pair  = 7'(hdr[4]);
                vin_newf  = hdr[5][0];
                vin_news  = hdr[5][1];
                @(negedge clk);
                if (hdr[5][2] && (i % 7) == 3) begin vin_valid = 1'b0; vin_sop = 1'b0; @(negedge clk); end
            end
            vin_valid = 1'b0; vin_sop = 1'b0;
        end
        in_done = 1'b1;
    end

    // which input frame each buffer holds, and which one the estimator works on
    int  buf_frame [NBUF];
    int  me_frame = -1, me_buf = -1;
    always @(posedge clk) if (rst_n) begin
        if (dut.u_ctl.wr_open && dut.u_ctl.wr_grant) begin
            buf_frame[dut.u_ctl.gbuf] <= in_frame;
            if (fme != 0) $fwrite(fme, "W %0d %0d\n", in_frame, dut.u_ctl.gbuf);
        end
        if (dut.u_ctl.me_start) begin me_frame <= buf_frame[dut.me_buf]; me_buf <= int'(dut.me_buf); end
    end

    // bufctl events (debug trace in the log)
    always @(posedge clk) if (rst_n && (dut.u_ctl.wr_open || dut.u_ctl.wr_close || dut.u_ctl.me_done ||
                                        dut.u_ctl.swap_hit || dut.u_ctl.me_start))
        $display("T %0d open %0d grant %0d close %0d idle %0d done %0d swap %0d start %0d st %0d %0d %0d", cyc,
                 dut.u_ctl.wr_open, dut.u_ctl.wr_grant, dut.u_ctl.wr_close, dut.u_ctl.me_idle, dut.u_ctl.me_done,
                 dut.u_ctl.swap_hit, dut.u_ctl.me_start, dut.u_ctl.st[0], dut.u_ctl.st[1], dut.u_ctl.st[2]);

    // ---- the estimator's results ---------------------------------------------------------------------
    always @(posedge clk) if (rst_n && dut.u_me.me_done && fme != 0) begin
        $fwrite(fme, "F %0d %0d ok %0d match %0d inl %0d feat %0d cycles %0d news %0d buf %0d\n", dut.n_proc + 1, me_frame,
                dut.u_me.fit_ok, dut.u_me.n_match, dut.u_me.n_inl, dut.u_me.n_feat, dut.u_me.cycles, dut.u_me.news, me_buf);
        $fwrite(fme, "M %0d %0d %0d %0d\n", dut.u_me.motion.tx, dut.u_me.motion.ty, dut.u_me.motion.r, dut.u_me.motion.z);
        $fwrite(fme, "C %0d %0d %0d %0d\n", dut.u_me.corr.tx, dut.u_me.corr.ty, dut.u_me.corr.r, dut.u_me.corr.z);
        for (int k = 0; k < NF; k++)
            if (dut.u_me.fl_v[k]) $fwrite(fme, "P %0d %0d %0d\n", k, dut.u_me.fl_x[k], dut.u_me.fl_y[k]);
        for (int k = 0; k < 48; k++)
            if (k < int'(dut.u_me.n_match))
                $fwrite(fme, "Q %0d %0d %0d %0d\n", $signed(dut.u_me.ml_px[k]), $signed(dut.u_me.ml_py[k]),
                        $signed(dut.u_me.ml_qx[k]), $signed(dut.u_me.ml_qy[k]));
        $fwrite(fme, "E\n");
        $fflush(fme);
    end

    // ---- the VGA pins -------------------------------------------------------------------------------------
    logic vs_q = 1'b1;
    int   t_fall = -1, nvga = 0;
    always @(posedge clk) begin
        vs_q <= vga_vs;
        if (rst_n && vs_q && !vga_vs) begin
            t_fall = cyc;
            if (do_vga && dut.u_disp.on) begin
                $fwrite(fvga, "V %0d %0d %0d %0d %0d %0d %0d %0d %0d\n", dut.shown_id, dut.u_disp.lay,
                        dut.zoom, dut.bypass, dut.u_disp.a00, dut.u_disp.a10, dut.u_disp.ttx, dut.u_disp.tty, cyc);
                nvga++;
            end
        end
    end
    always @(posedge clk) if (do_vga && t_fall >= 0 && dut.u_disp.on) begin
        automatic int d = cyc - t_fall;
        if (d >= 35 * 1600 && d < (35 + 480) * 1600) begin
            automatic int line = d / 1600 - 35;
            automatic int px = d % 1600;
            if (px < 1280 && px[0] == 1'b1 && line >= 0) begin
                $fwrite(fvga, "%c%c", {vga_g, vga_r}, {4'd0, vga_b});
            end
        end
    end

    // ---- the end ------------------------------------------------------------------------------------------
    int vs_after = 0;
    always @(posedge clk) begin
        if (in_done && !busy && vs_q && !vga_vs) vs_after <= vs_after + 1;
        if ((in_done && vs_after >= tail) || cyc >= maxcyc) begin
            $display("END cyc %0d frames %0d dropped %0d lost %0d proc %0d shown %0d skip %0d nofit %0d vga %0d",
                     cyc, n_frames, n_fdrop, n_plost, n_proc, n_shown, n_skip, n_nofit, nvga);
            if (fme != 0) $fclose(fme);
            if (fvga != 0) $fclose(fvga);
            $finish;
        end
    end
endmodule
