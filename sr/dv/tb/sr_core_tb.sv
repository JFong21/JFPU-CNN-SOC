// Testbench of the upscaler core (sr_core) without the network interface: the video input is
// driven from a stimulus file the test writes (sr/dv/srdv.py), the engine's residuals and the VGA
// pins are written out for the test to compare with the bit-exact model.
//
// Stimulus (+in=<file>): records of
//     wait (4 bytes, little-endian: clocks before the pair)  pair (1)  flags (1: bit 0 new frame,
//     bit 1 new stream, bit 2 gaps: an idle clock after every few bytes, bit 3 slow: a byte every
//     4 clocks, the Ethernet's pace)  480 bytes
// Outputs (+out=<prefix>):
//     <prefix>.res   for each frame the engine finished: "F <input frame> <buffer> <clocks>", then
//                    one line of 38400 hex words: every residual word it wrote (a word never
//                    written shows bit 18 set)
//     <prefix>.wr    "W <input frame> <buffer>" for every frame the writer started
//     <prefix>.vga   with +vga: every VGA frame on the pins once a frame is on the screen: a
//                    header "V <input frame> <layout> <nearest> <resview> <div> <clock>" and 480
//                    lines of 640 pixels as 3 hex digits (r g b), sampled at the pins at their
//                    place after VSYNC
// Settings: +layout=<0..3> +nearest +resview +div=<0..320>, changes at a clock: +layout2=<n>
// +near2=<0/1> +rv2=<0/1> +div2=<n> +at2=<clock>; +tail=<vsyncs> after the last input (default 3),
// +cycles=<max>.
`timescale 1ns/1ps
module sr_core_tb #(parameter MEM = "../mem/");
    import sr_pkg::*;
    logic clk = 1'b0;
    always #10 clk = !clk;
    logic rst_n = 1'b0;
    int   cyc = 0;
    always @(posedge clk) cyc <= cyc + 1;
    initial begin repeat (5) @(posedge clk); rst_n = 1'b1; end

    logic       vin_valid = 1'b0, vin_sop = 1'b0, vin_newf = 1'b0, vin_news = 1'b0;
    logic [7:0] vin_data = '0;
    logic [6:0] vin_pair = '0;
    logic [1:0] layout = '0;
    logic       nearest = 1'b0, resview = 1'b0;
    logic [8:0] div = 9'd160;
    logic [3:0] vga_r, vga_g, vga_b;
    logic       vga_hs, vga_vs;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [31:0] n_frames, n_fdrop, n_plost, n_proc, n_shown, n_skip, last_cycles;
    logic        busy;
    /* verilator lint_on UNUSEDSIGNAL */
    sr_core #(.MEM (MEM)) dut (
        .clk, .rst_n, .vin_valid, .vin_data, .vin_sop, .vin_pair, .vin_newf, .vin_news,
        .layout, .nearest, .resview, .div, .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs,
        .n_frames, .n_fdrop, .n_plost, .n_proc, .n_shown, .n_skip, .last_cycles, .busy);

    int  fin = 0, fres = 0, fwr = 0, fvga = 0, tail = 3, maxcyc = 400_000_000;
    bit  do_vga = 1'b0;
    int  layout2 = -1, near2 = -1, rv2 = -1, div2 = -1, at2 = -1;
    initial begin
        string s;
        int v;
        if ($value$plusargs("in=%s", s)) fin = $fopen(s, "rb");
        if (fin == 0) begin $display("no +in"); $finish; end
        if ($value$plusargs("out=%s", s)) begin
            fres = $fopen({s, ".res"}, "w");
            fwr  = $fopen({s, ".wr"}, "w");
            if ($test$plusargs("vga")) begin fvga = $fopen({s, ".vga"}, "w"); do_vga = 1'b1; end
        end
        if ($value$plusargs("layout=%d", v)) layout = 2'(v);
        if ($value$plusargs("div=%d", v)) div = 9'(v);
        if ($test$plusargs("nearest")) nearest = 1'b1;
        if ($test$plusargs("resview")) resview = 1'b1;
        void'($value$plusargs("tail=%d", tail));
        void'($value$plusargs("cycles=%d", maxcyc));
        void'($value$plusargs("layout2=%d", layout2));
        void'($value$plusargs("near2=%d", near2));
        void'($value$plusargs("rv2=%d", rv2));
        void'($value$plusargs("div2=%d", div2));
        void'($value$plusargs("at2=%d", at2));
    end
    always @(posedge clk) if (cyc == at2) begin
        if (layout2 >= 0) layout <= 2'(layout2);
        if (near2 >= 0) nearest <= near2[0];
        if (rv2 >= 0) resview <= rv2[0];
        if (div2 >= 0) div <= 9'(div2);
    end

    // ---- the input -----------------------------------------------------------------------------------
    int  in_frame = -1;
    bit  in_done = 1'b0;
    initial begin
        byte unsigned hdr [6];
        byte unsigned pl [PAIR_BYTES];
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
            for (int i = 0; i < PAIR_BYTES; i++) begin
                vin_valid = 1'b1;
                vin_data  = pl[i];
                vin_sop   = i == 0;
                vin_pair  = 7'(hdr[4]);
                vin_newf  = hdr[5][0];
                vin_news  = hdr[5][1];
                @(negedge clk);
                if (hdr[5][3]) begin vin_valid = 1'b0; vin_sop = 1'b0; repeat (3) @(negedge clk); end
                else if (hdr[5][2] && (i % 7) == 3) begin vin_valid = 1'b0; vin_sop = 1'b0; @(negedge clk); end
            end
            vin_valid = 1'b0; vin_sop = 1'b0;
        end
        in_done = 1'b1;
    end

    // which input frame each buffer holds, and which one the engine works on
    int  buf_frame [3];
    int  me_frame = -1, me_buf = -1;
    always @(posedge clk) if (rst_n) begin
        if (dut.u_ctl.wr_open && dut.u_ctl.wr_grant) begin
            buf_frame[dut.u_ctl.gbuf] <= in_frame;
            if (fwr != 0) begin $fwrite(fwr, "W %0d %0d\n", in_frame, dut.u_ctl.gbuf); $fflush(fwr); end
        end
        if (dut.u_ctl.me_start) begin me_frame <= buf_frame[dut.me_buf]; me_buf <= int'(dut.me_buf); end
    end

    // ---- the engine's writes ---------------------------------------------------------------------------
    logic [18:0] rimg [RWORDS];
    always @(posedge clk) begin
        if (dut.u_ctl.me_start) for (int i = 0; i < RWORDS; i++) rimg[i] = 19'h40000;
        if (rst_n && dut.er_en) begin
            if (int'(dut.er_addr) >= RWORDS) $fatal(1, "residual address %0d", dut.er_addr);
            rimg[dut.er_addr] = {1'b0, dut.er_data};
        end
        if (rst_n && dut.me_done && fres != 0) begin
            $fwrite(fres, "F %0d %0d %0d\n", me_frame, me_buf, dut.u_eng.cycles);
            for (int i = 0; i < RWORDS; i++) $fwrite(fres, "%05h ", rimg[i]);
            $fwrite(fres, "\n");
            $fflush(fres);
        end
    end

    // ---- the VGA pins -------------------------------------------------------------------------------------
    logic vs_q = 1'b1;
    int   t_fall = -1, nvga = 0, line_px = 0;
    string ln;
    always @(posedge clk) begin
        vs_q <= vga_vs;
        if (rst_n && vs_q && !vga_vs) begin
            t_fall = cyc;
            if (do_vga && dut.u_disp.on) begin
                $fwrite(fvga, "V %0d %0d %0d %0d %0d %0d\n", buf_frame[dut.ds_buf], dut.u_disp.lay,
                        dut.u_disp.near, dut.u_disp.rview, dut.u_disp.div, cyc);
                nvga++;
            end
        end
    end
    always @(posedge clk) if (do_vga && t_fall >= 0 && dut.u_disp.on) begin
        automatic int d = cyc - t_fall;
        if (d >= 35 * 1600 && d < (35 + 480) * 1600) begin
            automatic int px = d % 1600;
            if (px < 1280 && px[0] == 1'b1) begin
                $fwrite(fvga, "%h%h%h", vga_r, vga_g, vga_b);
                if (px == 1279) $fwrite(fvga, "\n");
            end
        end
    end

    // debug: +dbgrow=<HR row>: the display's bicubic values of that row (layout 0..2 jobs)
    int dbgrow = -1;
    initial void'($value$plusargs("dbgrow=%d", dbgrow));
    always @(posedge clk) if (dbgrow >= 0 && dut.u_disp.hv[4] && int'(dut.u_disp.j_row) == dbgrow)
        $display("DBG x %0d b %0d s %0d", dut.u_disp.h4_x, dut.u_disp.h4_b, dut.u_disp.h3_s);
    always @(posedge clk) if (dbgrow >= 0 && dut.u_disp.hv[2] && int'(dut.u_disp.j_row) == dbgrow)
        $display("DBGT x %0d t %0d %0d %0d %0d b0 %0d", dut.u_disp.h2_x, dut.u_disp.h2_t[0], dut.u_disp.h2_t[1],
                 dut.u_disp.h2_t[2], dut.u_disp.h2_t[3], dut.u_disp.h2_b0);
    always @(posedge clk) if (dbgrow >= 0 && dut.u_disp.dv_o && int'(dut.u_disp.j_row) == dbgrow)
        $display("DBGV c %0d v %0d", dut.u_disp.vp_c[3], dut.u_disp.vsum);

    // ---- the end ------------------------------------------------------------------------------------------
    int vs_after = 0;
    always @(posedge clk) begin
        if (in_done && !busy && vs_q && !vga_vs) vs_after <= vs_after + 1;
        if ((in_done && vs_after >= tail) || cyc >= maxcyc) begin
            $display("END cyc %0d frames %0d dropped %0d lost %0d proc %0d shown %0d skip %0d vga %0d",
                     cyc, n_frames, n_fdrop, n_plost, n_proc, n_shown, n_skip, nvga);
            if (fres != 0) $fclose(fres);
            if (fwr != 0) $fclose(fwr);
            if (fvga != 0) $fclose(fvga);
            $finish;
        end
    end
endmodule
