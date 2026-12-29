// The decoder core (mp_core) on a stream file.
//   +in=<file>     2 bytes an entry: flags (bit 0 = gap mark), byte
//   +out=<prefix>  <prefix>.log  events:  D <picture no> <buffer>  (complete; its 115,200 bytes
//                                         follow in <prefix>.yuv in the same order)
//                                         P <picture no>  (joined the display queue)
//                                         S <picture no>  (shown)
//                                and at the end CNT <pictures> <shown> <errors> <skipped> <concealed> <bytes> <clocks>
//   +stall=<n>     the FIFO is empty on n% of the clocks (random)
//   +tick=<n>      a display tick every n clocks (testbench ticks); 0 = the real 60 Hz VGA timing
//   +drain         end only once every picture has been on the screen
//   +vga=<file>    write every VGA pixel of active lines (r g b hex, one display frame a line)
`timescale 1ns/1ps
module mp_core_tb;
    import mp_pkg::*;
    logic clk = 0, rst_n = 0;
    always #10 clk = !clk;

    logic        f_valid, f_pop, ext_tick = 0, busy, ev_push, ev_done, ev_show, dbg_w_en, dbg_idle;
    logic [8:0]  f_data;
    logic [3:0]  vga_r, vga_g, vga_b;
    logic        vga_hs, vga_vs;
    logic [31:0] n_bytes, n_pics, n_shown, n_err, n_skip, n_conc, ev_push_no, ev_done_no, ev_show_no;
    logic [8:0]  seq_w;
    logic [7:0]  seq_h;
    logic [1:0]  ev_done_buf, dbg_w_buf;
    logic [FB_AW-1:0] dbg_w_addr;
    logic [7:0]  dbg_w_data;
    int          tick = 1000, stall = 0;
    logic        ext_en;
    mp_core dut (
        .clk, .rst_n, .f_valid, .f_data, .f_pop, .fast (1'b0), .pause (1'b0), .ext_en, .ext_tick,
        .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs, .n_bytes, .n_pics, .n_shown, .n_err, .n_skip, .n_conc,
        .seq_w, .seq_h, .busy, .ev_push, .ev_push_no, .ev_done, .ev_done_no, .ev_done_buf, .ev_show,
        .ev_show_no, .dbg_w_en, .dbg_w_buf, .dbg_w_addr, .dbg_w_data, .dbg_idle
    );

    // ---- input ----------------------------------------------------------------------------
    logic [8:0] ent [];
    int         n_ent = 0, ip = 0;
    logic       hold = 0;
    initial begin
        string fin;
        int fi, a, b;
        if (!$value$plusargs("in=%s", fin)) $fatal(1, "+in");
        void'($value$plusargs("stall=%d", stall));
        void'($value$plusargs("tick=%d", tick));
        fi = $fopen(fin, "rb");
        if (fi == 0) $fatal(1, "can't open %s", fin);
        ent = new[16000000];
        while (1) begin
            a = $fgetc(fi);
            b = $fgetc(fi);
            if (a < 0 || b < 0) break;
            ent[n_ent] = {a[0], b[7:0]};
            n_ent++;
        end
        $fclose(fi);
    end
    assign ext_en  = tick != 0;
    assign f_valid = ip < n_ent && !hold && rst_n;
    assign f_data  = f_valid ? ent[ip] : 9'd0;
    always @(posedge clk) begin
        if (f_valid && f_pop) ip <= ip + 1;
        hold <= stall != 0 && ($urandom % 100) < stall;
    end

    // ---- display ticks ----------------------------------------------------------------------
    int tc = 0;
    always @(posedge clk) begin
        ext_tick <= 1'b0;
        if (tick != 0) begin
            tc <= tc + 1;
            if (tc >= tick - 1) begin tc <= 0; ext_tick <= 1'b1; end
        end
    end

    // ---- shadow of the frame buffers, events ----------------------------------------------------
    logic [7:0] shadow [NBUF][FB_BYTES];
    int flog, fyuv, fvga;
    string pre;
    longint cyc = 0;
    always @(posedge clk) cyc <= cyc + 1;
    initial begin
        if (!$value$plusargs("out=%s", pre)) $fatal(1, "+out");
        flog = $fopen({pre, ".log"}, "w");
        fyuv = $fopen({pre, ".yuv"}, "wb");
        fvga = 0;
        begin string fv; if ($value$plusargs("vga=%s", fv)) fvga = $fopen(fv, "w"); end
        repeat (4) @(posedge clk);
        rst_n = 1;
    end
    always @(posedge clk) if (rst_n) begin
        if (dbg_w_en) begin
            if (dbg_w_addr >= FB_AW'(FB_BYTES)) $fatal(1, "write past the frame buffer %0d", dbg_w_addr);
            shadow[dbg_w_buf][dbg_w_addr] <= dbg_w_data;
            // never into the buffer on the screen, a complete picture waiting to be shown, or a
            // reference picture
            if (dut.u_ctl.shown_ok && dbg_w_buf == dut.u_ctl.shown)
                $fatal(1, "write into the buffer on the screen (%0d)", dbg_w_buf);
            for (int k = 0; k < NBUF; k++)
                if (k < int'(dut.u_ctl.qn) && dut.u_ctl.qrdy[k] && dut.u_ctl.qid[k] == dbg_w_buf)
                    $fatal(1, "write into a picture waiting to be shown (%0d)", dbg_w_buf);
            // (an I or P picture is the newer reference from its start; the older one, and a B
            // picture's two, must stay as they are)
            if (dbg_w_buf != dut.u_ctl.tgt) $fatal(1, "write outside the picture being decoded");
            if ((dut.u_ctl.prev_v && dut.u_ctl.prev_id == dbg_w_buf) ||
                (dut.u_ctl.cur_b && dut.u_ctl.last_v && dut.u_ctl.last_id == dbg_w_buf))
                $fatal(1, "write into a reference picture (%0d)", dbg_w_buf);
        end
        if (ev_push) $fwrite(flog, "P %0d\n", ev_push_no);
        if (ev_show) $fwrite(flog, "S %0d %0d\n", ev_show_no, cyc);
        if (ev_done) begin
            $fwrite(flog, "D %0d %0d %0d\n", ev_done_no, ev_done_buf, cyc);
            for (int k = 0; k < FB_BYTES; k++) $fwrite(fyuv, "%c", shadow[ev_done_buf][k]);
        end
    end

    // ---- VGA capture: a new line in the file at each vsync (its falling edge) ------------------
    logic vs_q = 1;
    always @(posedge clk) if (fvga != 0 && rst_n) begin
        vs_q <= vga_vs;
        if (vs_q && !vga_vs) $fwrite(fvga, "\n");
    end
    // the display's own counters say when a pixel is active (taken from the DUT); the pins show
    // that pixel three clocks later (stages 1..3 + the output register, counted from the clock
    // the counters had it), and hold it for the pixel's two clocks
    logic act_d [3];
    logic pe_d [3];
    always @(posedge clk) begin
        act_d[0] <= dut.u_disp.hx < 640 && dut.u_disp.vy < 480;
        pe_d[0] <= dut.u_disp.pe;
        for (int n = 1; n < 3; n++) begin act_d[n] <= act_d[n-1]; pe_d[n] <= pe_d[n-1]; end
        if (fvga != 0 && rst_n && act_d[2] && pe_d[2]) $fwrite(fvga, "%h%h%h", vga_r, vga_g, vga_b);
    end

    // ---- +trace: the parser's states ----------------------------------------------------------
    bit trace_on;
    initial trace_on = $test$plusargs("trace");
    logic [5:0] st_q = 0;
    always @(posedge clk) if (trace_on && rst_n) begin
        st_q <= 6'(dut.u_vld.st);
        if (6'(dut.u_vld.st) != st_q)
            $display("%0d st %s nb %0d win %08x gap %0d take %0d sc %0d/%02x cx %0d cy %0d blk %0d seq_ok %0d",
                     cyc, dut.u_vld.st.name(), dut.nb, dut.win, dut.gap, dut.take, dut.sc_valid, dut.sc_code,
                     dut.u_vld.cx, dut.u_vld.cy, dut.u_vld.blk, dut.u_vld.seq_ok);
    end

    // ---- end ------------------------------------------------------------------------------
    int idle_n = 0;
    bit drain;                           // +drain: also wait until every picture has been shown
    initial drain = $test$plusargs("drain");
    longint maxc = 400000000;
    initial void'($value$plusargs("max=%d", maxc));
    always @(posedge clk) if (rst_n) begin
        idle_n <= (ip >= n_ent && dbg_idle && (!drain || dut.u_ctl.qn == 0)) ? idle_n + 1 : 0;
        if (idle_n > (drain ? 1_700_000 : 3000) || cyc > maxc) begin   // (drain: two display frames of the last picture)
            $fwrite(flog, "CNT %0d %0d %0d %0d %0d %0d %0d\n", n_pics, n_shown, n_err, n_skip, n_conc, n_bytes, cyc);
            if (cyc > maxc) $fwrite(flog, "TIMEOUT\n");
            $fclose(flog); $fclose(fyuv);
            if (fvga != 0) $fclose(fvga);
            $finish;
        end
    end
endmodule
