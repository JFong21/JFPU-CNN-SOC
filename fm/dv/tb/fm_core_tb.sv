// fm_core with band bytes from a file, at the pacer's pace or slower (random gaps), everything it
// puts out written to a text file for fm/dv/test_core.py to compare with fm_model.receive.
//   +in=<file> (I, Q bytes)  +out=<file>  +tune=<kHz>  +mode= +deemph= +maxb= +gap=<max extra clocks>
//   +mpx=1 (also the multiplex)  +chips=1 (also RDS chips)  +seed=
// Lines: A l r mono | K kind status | G a b c d statuses cp | M mpx | C chip | S ... (at the end)
module fm_core_tb;
    logic clk = 1'b0, rst_n = 1'b0;
    always #10 clk = !clk;                       // 50 MHz

    int dbg = 0, tune_khz = 0, mode = 0, deemph = 1, maxb = 2, gapmax = 0, dump_mpx = 0, dump_chips = 0, seed = 1;
    string fin, fout;
    int fi, fo, ci, cq;
    initial begin
        if (!$value$plusargs("in=%s", fin)) fin = "band.bin";
        if (!$value$plusargs("out=%s", fout)) fout = "out.txt";
        void'($value$plusargs("tune=%d", tune_khz));
        void'($value$plusargs("mode=%d", mode));
        void'($value$plusargs("deemph=%d", deemph));
        void'($value$plusargs("maxb=%d", maxb));
        void'($value$plusargs("gap=%d", gapmax));
        void'($value$plusargs("mpx=%d", dump_mpx));
        void'($value$plusargs("chips=%d", dump_chips));
        void'($value$plusargs("seed=%d", seed));
        void'($value$plusargs("dbg=%d", dbg));
    end

    logic               s_valid, s_ready;
    logic [7:0]         s_i, s_q;
    logic               av, mv, kv, gv, gcp, rds_sync, pi_v, tp, ta, ct_v, stereo, chip_v;
    logic signed [15:0] al, ar, amono, mpx;
    logic [2:0]         kt;
    logic [1:0]         ks;
    logic [63:0]        gd;
    logic [7:0]         gs, ps_c, rt_c;
    logic [15:0]        n_sync, n_loss, pi;
    logic [4:0]         pty, ct_h, blend;
    logic [16:0]        ct_mjd;
    logic [5:0]         ct_m, rt_a;
    logic signed [5:0]  ct_off;
    logic [2:0]         ps_a;
    logic [23:0]        q_m1;
    logic [41:0]        q_var;
    logic [32:0]        q_pw;
    logic signed [20:0] p_li4, chip_d;
    logic signed [11:0] p_snr;
    logic [24:0]        rds_amp;
    logic [15:0]        tune_inc;
    assign tune_inc = 16'(tune_khz * 32);

    fm_core dut (.clk, .rst_n, .tune_inc, .mode (2'(mode)), .deemph (2'(deemph)), .maxb (3'(maxb)), .rds_clr (1'b0),
                 .s_valid, .s_ready, .s_i, .s_q, .av, .al, .ar, .amono, .mv, .mpx, .kv, .kt, .ks, .gv, .gd, .gs, .gcp,
                 .rds_sync, .n_sync, .n_loss, .pi_v, .pi, .pty, .tp, .ta, .ct_v, .ct_mjd, .ct_h, .ct_m, .ct_off,
                 .ps_a, .ps_c, .rt_a, .rt_c, .q_m1, .q_var, .q_pw, .p_li4, .p_snr, .stereo, .blend, .chip_v, .chip_d,
                 .rds_amp);

    int k, wait_n;
    initial begin
        fi = $fopen(fin, "rb");
        if (fi == 0) $fatal(1, "no %s", fin);
        fo = $fopen(fout, "w");
        void'($urandom(seed));
        s_valid = 1'b0; s_i = '0; s_q = '0; ps_a = '0; rt_a = '0;
        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        k = 0;
        forever begin
            ci = $fgetc(fi);
            cq = $fgetc(fi);
            if (ci < 0 || cq < 0) break;
            s_valid <= 1'b1; s_i <= 8'(ci); s_q <= 8'(cq);
            @(posedge clk);
            while (!s_ready) @(posedge clk);
            k++;
            if (gapmax > 0) begin
                s_valid <= 1'b0;
                wait_n = $urandom_range(gapmax, 0);
                repeat (wait_n) @(posedge clk);
            end
        end
        s_valid <= 1'b0;
        repeat (20000) @(posedge clk);
        $fwrite(fo, "S %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d\n", q_m1, q_var, q_pw, p_li4, p_snr, stereo, blend,
                n_sync, n_loss, rds_sync, rds_amp);
        $fwrite(fo, "D %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d", pi_v, pi, pty, tp, ta, ct_v, ct_mjd, ct_h, ct_m, ct_off);
        for (int a = 0; a < 8; a++) begin ps_a = 3'(a); #1; $fwrite(fo, " %0d", ps_c); end
        for (int a = 0; a < 64; a++) begin rt_a = 6'(a); #1; $fwrite(fo, " %0d", rt_c); end
        $fwrite(fo, "\n");
        $fclose(fo);
        $finish;
    end

    always_ff @(posedge clk) if (rst_n) begin     // (the first clock still shows the random power-up state)
        if (av) $fwrite(fo, "A %0d %0d %0d\n", al, ar, amono);
        if (kv) $fwrite(fo, "K %0d %0d\n", kt, ks);
        if (gv) $fwrite(fo, "G %0d %0d %0d %0d %0d %0d %0d %0d %0d\n", gd[63:48], gd[47:32], gd[31:16], gd[15:0],
                        gs[7:6], gs[5:4], gs[3:2], gs[1:0], gcp);
        if (mv && dump_mpx != 0) $fwrite(fo, "M %0d\n", mpx);
        if (chip_v && dump_chips != 0) $fwrite(fo, "C %0d\n", chip_d);
        if (dbg != 0 && dut.v_mx) $fwrite(fo, "X %0d %0d\n", dut.mx_i, dut.mx_q);
        if (dbg != 0 && dut.v_h1) $fwrite(fo, "H %0d %0d\n", dut.h1_i, dut.h1_q);
        if (dbg != 0 && dut.v_ch) $fwrite(fo, "Y %0d %0d\n", dut.ch_i, dut.ch_q);
    end
endmodule
