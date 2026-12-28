// dn_nn on its own: features from a file, frame after frame; logs every frame's 85 gains.
//   +x=<file>   NB hex 16-bit features per frame, frames back to back   +frames=<n>
//   +out=<dir>  writes g.txt: one line per frame, 85 decimal gains; cycles.txt: clocks per frame
`timescale 1ns/1ps
module dn_nn_tb #(parameter MEM = ".")();
    import dn_pkg::*;
    logic clk = 0;
    always #5 clk = !clk;
    logic rst_n = 0;
    logic start = 0, busy, done, x_we = 0;
    logic [6:0] x_wa = 0, g_ra = 0;
    logic signed [15:0] x_wd = 0;
    logic [15:0] g_q;
    dn_nn #(.W_INIT ({MEM, "/dn_w.hex"}), .B_INIT ({MEM, "/dn_b.hex"}),
            .ACT_INIT ({MEM, "/dn_act.hex"})) dut (.*);

    logic [15:0] xm [1 << 20];
    task automatic tick(); @(posedge clk); #1; endtask

    initial begin
        string fn, out_dir;
        int frames, fg, fc;
        longint t0;
        if (!$value$plusargs("x=%s", fn)) $fatal(1, "+x=");
        if (!$value$plusargs("frames=%d", frames)) frames = 1;
        if (!$value$plusargs("out=%s", out_dir)) out_dir = ".";
        $readmemh(fn, xm);
        fg = $fopen({out_dir, "/g.txt"}, "w");
        fc = $fopen({out_dir, "/cycles.txt"}, "w");
        repeat (3) tick();
        rst_n = 1;
        while (busy) tick();
        for (int f = 0; f < frames; f++) begin
            for (int k = 0; k < DN_NB; k++) begin
                x_we = 1; x_wa = 7'(k); x_wd = xm[f * DN_NB + k];
                tick();
            end
            x_we = 0;
            start = 1; tick(); start = 0;
            t0 = $time;
            while (!done) tick();
            $fwrite(fc, "%0d\n", ($time - t0) / 10);
            tick();
            for (int k = 0; k < DN_NB; k++) begin
                g_ra = 7'(k);
                tick();                               // the read register takes gram[k] here
                $fwrite(fg, "%0d ", g_q);
            end
            $fwrite(fg, "\n");
        end
        $fclose(fg); $fclose(fc);
        $finish;
    end
endmodule
