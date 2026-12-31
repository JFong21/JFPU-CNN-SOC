// The state engine (qs_engine) alone, driven from a text file (qsim/dv/test_engine.py):
//   N nq                       qubits for the passes that follow
//   R                          a reset pass
//   G t cmask cval u0 .. u7    a gate pass
//   S thr                      a sample pass        -> "P index clocks"
//   D lo cnt                   read amplitudes      -> "A i re im"
//   V lo cnt                   read display bytes   -> "V i byte"
// after every pass: "X clocks T E s_pend sat" and "M q M_q" for each qubit.
`timescale 1ns/1ps
module qs_engine_tb;
    import qs_pkg::*;
    logic clk = 1'b0, rst_n = 1'b0;
    always #5 clk = !clk;
    logic go = 1'b0, busy, done, rd = 1'b0, rd_v;
    mode_t mode = M_GATE;
    logic [3:0] t = '0;
    logic [4:0] nq = 5'd16;
    logic [15:0] cmask = '0, cval = '0, sample, rd_i = '0;
    logic [7:0][CW-1:0] u = '0;
    logic [TW-1:0] thr = '0, tot, marg [NQ];
    logic signed [5:0] s_pend;
    logic signed [31:0] e_exp;
    logic [31:0] n_sat, n_pass, pass_clk;
    logic signed [W-1:0] rd_re, rd_im;
    logic [BA-1:0] vd_loc = '0;
    logic [3:0] vd_bank = '0;
    logic [7:0] vd_q;
    qs_engine dut (.*);

    int fi, fo;
    task automatic pass(input mode_t m);
        @(negedge clk);
        mode = m; go = 1'b1;
        @(negedge clk);
        go = 1'b0;
        while (!done) @(negedge clk);
        if (m != M_SAMPLE) begin
            $fwrite(fo, "X %0d %0d %0d %0d %0d\n", pass_clk, tot, e_exp, s_pend, n_sat);
            for (int q = 0; q < NQ; q++) $fwrite(fo, "M %0d %0d\n", q, marg[q]);
        end else $fwrite(fo, "P %0d %0d\n", sample, pass_clk);
    endtask
    initial begin
        string fn, c;
        int a, b, n, k;
        int v [11];
        repeat (3) @(posedge clk);
        rst_n = 1'b1;
        if (!$value$plusargs("in=%s", fn)) $fatal(1, "+in=");
        fi = $fopen(fn, "r");
        if (!$value$plusargs("out=%s", fn)) $fatal(1, "+out=");
        fo = $fopen(fn, "w");
        while ($fscanf(fi, "%s", c) == 1) begin
            if (c == "N") begin k = $fscanf(fi, "%d", a); nq = 5'(a); end
            else if (c == "R") pass(M_RESET);
            else if (c == "G") begin
                for (int i = 0; i < 11; i++) k = $fscanf(fi, "%d", v[i]);
                t = 4'(v[0]); cmask = 16'(v[1]); cval = 16'(v[2]);
                for (int i = 0; i < 8; i++) u[i] = CW'(v[3 + i]);
                pass(M_GATE);
            end else if (c == "S") begin
                longint unsigned x;
                k = $fscanf(fi, "%d", x); thr = TW'(x);
                pass(M_SAMPLE);
            end else if (c == "D") begin
                k = $fscanf(fi, "%d %d", a, n);
                for (int i = a; i < a + n; i++) begin
                    @(negedge clk); rd_i = 16'(i); rd = 1'b1;
                    @(negedge clk); rd = 1'b0;
                    while (!rd_v) @(negedge clk);
                    $fwrite(fo, "A %0d %0d %0d\n", i, rd_re, rd_im);
                end
            end else if (c == "V") begin
                k = $fscanf(fi, "%d %d", a, n);
                for (int i = a; i < a + n; i++) begin
                    @(negedge clk);
                    vd_loc = BA'(i >> 4);
                    vd_bank = 4'(i ^ (i >> 4) ^ (i >> 8) ^ (i >> 12));
                    repeat (4) @(negedge clk);
                    $fwrite(fo, "V %0d %0d\n", i, vd_q);
                end
            end
        end
        $fclose(fo);
        $finish;
    end
endmodule
