// Testbench of the depth camera core (sd_core) without the network interface: rows are driven from
// a stimulus file the test writes (stereo/dv/sddv.py); every disparity frame the core finishes and
// the VGA pins are written out for the test to compare with the bit-exact model.
//
// Stimulus (+in=<file>): records of
//     wait (4 bytes, little-endian: clocks before the row)  row (1)  flags (1: bit 0 new frame,
//     bit 1 a byte every clock, bit 2 a byte every 4 clocks (the Ethernet's pace); else every 2)
//     then 640 bytes (left row, right row)
// Outputs (+out=<prefix>):
//     <prefix>.dsp  for each finished frame: "F <input frame> <buffer> <clocks> <preset> <lr> <med>"
//                   then 240 lines of 320 3-hex-digit words {unwritten, valid, 4 d + q}
//     <prefix>.ev   "S <frame>" engine started, "A <frame>" gave up, "D <frame>" finished,
//                   "W <frame> <buffer>" its buffer
//     <prefix>.vga  with +vga: each VGA frame once the input is over and the core idle: a header
//                   "V <depth frame shown> <view> <scale> <on> <grey frame> <clock>", then 480 lines
//                   of 640 pixels as 3 hex digits, sampled at the pins
// Settings: +view= +scale +preset= +lr_off +med_off; +set2=<hex: view | scale<<2 | preset<<3 |
// lr_off<<5 | med_off<<6> +at2=<clock>; +tail=<vsyncs> (default 2), +cycles=<max>, +nvga=<frames>,
// +views=<hex digits, one per captured VGA frame: view | scale<<2> (set as each capture starts, so
// the display takes it at its next vsync).
`timescale 1ns/1ps
module sd_core_tb;
    import sd_pkg::*;
    logic clk = 1'b0;
    always #10 clk = !clk;
    logic rst_n = 1'b0;
    int   cyc = 0;
    always @(posedge clk) cyc <= cyc + 1;
    initial begin repeat (5) @(posedge clk); rst_n = 1'b1; end

    logic       vin_valid = 1'b0, vin_sop = 1'b0, vin_newf = 1'b0;
    logic [7:0] vin_data = '0, vin_pair = '0;
    logic [1:0] view = '0, preset = '0;
    logic       scale = 1'b0, lr_on = 1'b1, med_on = 1'b1;
    logic [3:0] vga_r, vga_g, vga_b;
    logic       vga_hs, vga_vs;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [31:0] n_frames, n_rlost, n_rlate, n_proc, n_shown, n_abort, n_drop, last_cycles;
    logic        busy;
    /* verilator lint_on UNUSEDSIGNAL */
    sd_core #(.TIMEOUT (200_000)) dut (
        .clk, .rst_n, .vin_valid, .vin_data, .vin_sop, .vin_pair, .vin_newf,
        .view, .scale, .preset, .lr_on, .med_on, .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs,
        .n_frames, .n_rlost, .n_rlate, .n_proc, .n_shown, .n_abort, .n_drop, .last_cycles, .busy);

    int  fin = 0, fdsp = 0, fev = 0, fvga = 0, tail = 2, maxcyc = 400_000_000, nvga_max = 1;
    int  set2 = -1, at2 = -1;
    string views = "";
    bit  do_vga = 1'b0;
    initial begin
        string s;
        int v;
        if ($value$plusargs("in=%s", s)) fin = $fopen(s, "rb");
        if (fin == 0) begin $display("no +in"); $finish; end
        if ($value$plusargs("out=%s", s)) begin
            fdsp = $fopen({s, ".dsp"}, "w");
            fev  = $fopen({s, ".ev"}, "w");
            if ($test$plusargs("vga")) begin fvga = $fopen({s, ".vga"}, "w"); do_vga = 1'b1; end
        end
        if ($value$plusargs("view=%d", v)) view = 2'(v);
        if ($value$plusargs("preset=%d", v)) preset = 2'(v);
        if ($test$plusargs("scale")) scale = 1'b1;
        if ($test$plusargs("lr_off")) lr_on = 1'b0;
        if ($test$plusargs("med_off")) med_on = 1'b0;
        void'($value$plusargs("tail=%d", tail));
        void'($value$plusargs("cycles=%d", maxcyc));
        void'($value$plusargs("nvga=%d", nvga_max));
        void'($value$plusargs("set2=%h", set2));
        void'($value$plusargs("at2=%d", at2));
        void'($value$plusargs("views=%s", views));
        if (views.len() > 0) begin
            v = views.substr(0, 0).atohex(); view = 2'(v); scale = v[2];
            if (nvga_max < views.len()) nvga_max = views.len();
        end
    end
    always @(posedge clk) if (cyc == at2 && set2 >= 0) begin
        view <= 2'(set2); scale <= set2[2]; preset <= 2'(set2 >> 3); lr_on <= !set2[5]; med_on <= !set2[6];
    end

    // ---- the input --------------------------------------------------------------------------------------
    int  in_frame = -1;
    bit  in_done = 1'b0;
    initial begin
        byte unsigned hdr [6];
        byte unsigned pl [2 * W];
        int n, w, gap;
        @(posedge rst_n);
        repeat (10) @(negedge clk);
        forever begin
            n = $fread(hdr, fin);
            if (n < 6) break;
            n = $fread(pl, fin);
            w = {hdr[3], hdr[2], hdr[1], hdr[0]};
            gap = hdr[5][1] ? 0 : hdr[5][2] ? 3 : 1;
            repeat (w) @(negedge clk);
            if (hdr[5][0]) in_frame++;
            for (int i = 0; i < 2 * W; i++) begin
                vin_valid = 1'b1;
                vin_data  = pl[i];
                vin_sop   = i == 0;
                vin_pair  = hdr[4];
                vin_newf  = hdr[5][0];
                @(negedge clk);
                if (gap != 0) begin vin_valid = 1'b0; vin_sop = 1'b0; repeat (gap) @(negedge clk); end
            end
            vin_valid = 1'b0; vin_sop = 1'b0;
        end
        in_done = 1'b1;
    end

    // input frame of each frame number (sd_in's cur_seq), of each buffer, of the engine's frame
    int seq_frame [256];
    int buf_frame [3];
    int eng_frame = -1, grey_frame = -1, grey_start = -1;
    logic [7:0] seq_q = '0;
    always @(posedge clk) if (rst_n) begin
        seq_q <= dut.cur_seq;
        if (dut.cur_seq != seq_q) seq_frame[dut.cur_seq] = in_frame;
        if (dut.f_start) begin
            eng_frame = seq_frame[dut.u_eng.seq];
            grey_start = eng_frame;
            if (fev != 0) $fwrite(fev, "S %0d\n", eng_frame);
        end
        if (dut.f_abort && fev != 0) $fwrite(fev, "A %0d\n", eng_frame);
        if (dut.f_end) grey_frame = grey_start;
    end
    // the buffer is known a clock after wr_open
    logic wo_q = 1'b0;
    always @(posedge clk) begin
        wo_q <= rst_n && dut.wr_open;
        if (wo_q) begin
            buf_frame[dut.wr_buf] = eng_frame;
            if (fev != 0) $fwrite(fev, "W %0d %0d\n", eng_frame, dut.wr_buf);
        end
    end

    // ---- the frame the post stage writes ---------------------------------------------------------------
    logic [9:0] img [NPIX];
    always @(posedge clk) begin
        if (wo_q) for (int i = 0; i < NPIX; i++) img[i] = 10'h200;
        if (rst_n && dut.w_we) begin
            if (int'(dut.w_addr) >= NPIX) $fatal(1, "disparity address %0d", dut.w_addr);
            img[dut.w_addr] = {1'b0, dut.w_wd};
        end
        if (rst_n && dut.wr_done) begin
            if (fev != 0) $fwrite(fev, "D %0d\n", eng_frame);
            if (fdsp != 0) begin
                $fwrite(fdsp, "F %0d %0d %0d %0d %0d %0d\n", eng_frame, dut.wr_buf, dut.u_eng.cyc,
                        dut.u_eng.p1 == P1S[0] ? 0 : dut.u_eng.p1 == P1S[1] ? 1 : dut.u_eng.p1 == P1S[2] ? 2 : 3,
                        dut.u_eng.lr_on, dut.u_post.med);
                for (int y = 0; y < H; y++) begin
                    for (int x = 0; x < W; x++) $fwrite(fdsp, "%03h", img[y * W + x]);
                    $fwrite(fdsp, "\n");
                end
                $fflush(fdsp);
            end
        end
    end

    // ---- the VGA pins (once everything is quiet) --------------------------------------------------------
    logic vs_q = 1'b1;
    int   t_fall = -1, nvga = 0, vs_after = 0;
    bit   cap = 1'b0;
    always @(posedge clk) begin
        vs_q <= vga_vs;
        if (rst_n && vs_q && !vga_vs) begin
            t_fall = cyc;
            cap = do_vga && in_done && !busy && dut.post_idle && vs_after >= 1 && nvga < nvga_max;
            if (cap) begin
                $fwrite(fvga, "V %0d %0d %0d %0d %0d %0d\n", dut.ds_buf == 3 ? -1 : buf_frame[dut.ds_buf],
                        dut.u_disp.view, dut.u_disp.scale, dut.u_disp.on, grey_frame, cyc);
                nvga++;
                if (nvga < views.len()) begin
                    automatic int v = views.substr(nvga, nvga).atohex();
                    view <= 2'(v); scale <= v[2];
                end
            end
            if (in_done && !busy && dut.post_idle) vs_after <= vs_after + 1;
        end
    end
    always @(posedge clk) if (cap && t_fall >= 0) begin
        automatic int d = cyc - t_fall;
        if (d >= 35 * 1600 && d < (35 + 480) * 1600) begin
            automatic int px = d % 1600;
            if (px < 1280 && px[0] == 1'b1) begin
                $fwrite(fvga, "%h%h%h", vga_r, vga_g, vga_b);
                if (px == 1279) $fwrite(fvga, "\n");
            end
        end
    end

    // ---- the end ------------------------------------------------------------------------------------------
    always @(posedge clk) begin
        if ((in_done && vs_after >= tail + (do_vga ? nvga_max : 0)) || cyc >= maxcyc) begin
            $display("END cyc %0d frames %0d lost %0d late %0d proc %0d shown %0d abort %0d drop %0d cycles %0d",
                     cyc, n_frames, n_rlost, n_rlate, n_proc, n_shown, n_abort, n_drop, last_cycles);
            if (fdsp != 0) $fclose(fdsp);
            if (fev != 0) $fclose(fev);
            if (fvga != 0) $fclose(fvga);
            $finish;
        end
    end
endmodule
