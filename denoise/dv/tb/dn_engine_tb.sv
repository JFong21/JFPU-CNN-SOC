// dn_engine from samples: one input sample every 2048 clocks (the mic rate), the switches fixed.
//   +x=<file>  hex 16-bit samples        +n=<samples to run>     +sw=<hex, 3 bits>   +out=<dir>
// Logs: play.txt (o_x at every o_v), gain.txt (each frame's 85 gains as the network writes them),
//       cyc.txt (clocks from each frame's start to idle), ovr.txt (overruns at the end)
`timescale 1ns/1ps
module dn_engine_tb #(parameter MEM = ".")();
    import dn_pkg::*;
    logic clk = 0;
    always #5 clk = !clk;
    logic rst_n = 0;
    logic s_v = 0;
    logic signed [15:0] s_x = 0;
    logic [2:0] sw = 0;
    logic o_v, busy;
    logic signed [15:0] o_x;
    logic [7:0] overruns;
    dn_engine #(.WIN_INIT ({MEM, "/dn_win.hex"}), .TW_INIT ({MEM, "/dn_tw.hex"}),
                .W_INIT ({MEM, "/dn_w.hex"}), .B_INIT ({MEM, "/dn_b.hex"}),
                .ACT_INIT ({MEM, "/dn_act.hex"})) dut (.*);

    logic [15:0] xm [1 << 22];
    int fp, fg, fcy;
    always @(posedge clk) if (rst_n) begin
        if (o_v) $fwrite(fp, "%0d\n", o_x);
        if (dut.u_nn.g_we) $fwrite(fg, "%0d%s", dut.u_nn.g_wd, dut.u_nn.g_wa == 7'(DN_NB - 1) ? "\n" : " ");
    end
    longint tb0;
    logic busy_q = 0;
    always @(posedge clk) begin
        busy_q <= busy;
        if (busy && !busy_q) tb0 <= $time;
        if (!busy && busy_q) $fwrite(fcy, "%0d\n", ($time - tb0) / 10);
    end

    task automatic tick(); @(posedge clk); #1; endtask

    initial begin
        string fn, out_dir;
        int n, fo;
        if (!$value$plusargs("x=%s", fn)) $fatal(1, "+x=");
        if (!$value$plusargs("n=%d", n)) n = 4096;
        if (!$value$plusargs("sw=%h", sw)) sw = 0;
        if (!$value$plusargs("out=%s", out_dir)) out_dir = ".";
        $readmemh(fn, xm);
        fp  = $fopen({out_dir, "/play.txt"}, "w");
        fg  = $fopen({out_dir, "/gain.txt"}, "w");
        fcy = $fopen({out_dir, "/cyc.txt"}, "w");
        repeat (3) tick();
        rst_n = 1;
        repeat (500) tick();
        for (int c = 0; c < n; c++) begin
            s_v = 1; s_x = xm[c];
            tick();
            s_v = 0;
            repeat (2047) tick();
        end
        fo = $fopen({out_dir, "/ovr.txt"}, "w");
        $fwrite(fo, "%0d\n", overruns);
        $fclose(fo); $fclose(fp); $fclose(fg); $fclose(fcy);
        $finish;
    end
endmodule
