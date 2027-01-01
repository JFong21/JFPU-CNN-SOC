// qs_core (controller + engine + VGA) driven through its command port from a text file
// (qsim/dv/test_core.py), as qs_udp would:
//   L i op t cbit cmask cval ccmask ccval u0..u7   load instruction i
//   N n | Z | E seed | R i n fpg | H n | X           set n / zero / seed / run / shots / abort
//   A lo cnt   -> "A i re im"      B lo cnt -> "B i v"      Q -> "Q w0..w15", "T tot", "M q m"
`timescale 1ns/1ps
module qs_core_tb;
    import qs_pkg::*;
    logic clk = 1'b0, rst_n = 1'b0;
    always #5 clk = !clk;
    logic cmd_t = 1'b0, cmd_a, done_t, busy, running;
    op_t cmd_op = OP_NONE;
    logic [15:0] cmd_i = '0, cmd_n = '0;
    logic [7:0] cmd_fpg = '0;
    logic [31:0] cmd_seed = '0;
    ins_t cmd_ins = '0;
    logic [35:0] cmd_q;
    logic [3:0] vga_r, vga_g, vga_b;
    logic vga_hs, vga_vs;
    logic [31:0] stv [16];
    logic [TW-1:0] tot, marg [NQ];
    logic [8:0] pc_o;
    logic [4:0] nq_o;
    qs_core #(.SEC (1000)) dut (.*);

    int fi, fo;
    task automatic cmd(input op_t op, input logic wait_done);
        logic d0;
        @(negedge clk);
        d0 = done_t;
        cmd_op = op; cmd_t = !cmd_t;
        while (cmd_a != cmd_t) @(negedge clk);
        if (wait_done) while (done_t == d0) @(negedge clk);
    endtask
    initial begin
        string fn, c;
        int a, n, k;
        longint v [17];
        repeat (3) @(posedge clk);
        rst_n = 1'b1;
        while (busy) @(negedge clk);           // the reset pass out of reset
        if (!$value$plusargs("in=%s", fn)) $fatal(1, "+in=");
        fi = $fopen(fn, "r");
        if (!$value$plusargs("out=%s", fn)) $fatal(1, "+out=");
        fo = $fopen(fn, "w");
        while ($fscanf(fi, "%s", c) == 1) begin
            if (c == "L") begin
                for (int i = 0; i < 17; i++) k = $fscanf(fi, "%d", v[i]);
                cmd_i = 16'(v[0]);
                cmd_ins.op = 3'(v[1]); cmd_ins.t = 4'(v[2]); cmd_ins.cbit = 4'(v[3]);
                cmd_ins.cmask = 16'(v[4]); cmd_ins.cval = 16'(v[5]); cmd_ins.ccmask = 16'(v[6]); cmd_ins.ccval = 16'(v[7]);
                for (int i = 0; i < 8; i++) cmd_ins.u[i] = CW'(v[8 + i]);
                cmd(OP_LOAD, 0);
            end else if (c == "N") begin k = $fscanf(fi, "%d", a); cmd_n = 16'(a); cmd(OP_SETN, 1); end
            else if (c == "Z") cmd(OP_ZERO, 1);
            else if (c == "E") begin k = $fscanf(fi, "%d", v[0]); cmd_seed = 32'(v[0]); cmd(OP_SEED, 0); repeat (80) @(posedge clk); end  // (fmix32: 68 clocks)
            else if (c == "R") begin
                k = $fscanf(fi, "%d %d %d", v[0], v[1], v[2]);
                cmd_i = 16'(v[0]); cmd_n = 16'(v[1]); cmd_fpg = 8'(v[2]);
                cmd(OP_RUN, 1);
            end else if (c == "H") begin k = $fscanf(fi, "%d", a); cmd_n = 16'(a); cmd(OP_SHOTS, 1); end
            else if (c == "A" || c == "B") begin
                k = $fscanf(fi, "%d %d", a, n);
                for (int i = a; i < a + n; i++) begin
                    cmd_i = 16'(i);
                    cmd(c == "A" ? OP_AMP : OP_SHOT, 0);
                    if (c == "A") $fwrite(fo, "A %0d %0d %0d\n", i, $signed(cmd_q[35:18]), $signed(cmd_q[17:0]));
                    else $fwrite(fo, "B %0d %0d\n", i, cmd_q[15:0]);
                end
            end else if (c == "Q") begin
                $fwrite(fo, "Q");
                for (int i = 0; i < 16; i++) $fwrite(fo, " %0d", stv[i]);
                $fwrite(fo, "\nT %0d\n", tot);
                for (int q = 0; q < NQ; q++) $fwrite(fo, "M %0d %0d\n", q, marg[q]);
            end
        end
        $fclose(fo);
        $finish;
    end
endmodule
