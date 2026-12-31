// ld_dec on its own: codewords from a file are loaded into alternating banks (as ld_in would:
// value << SH, sign = channel hard decision), decoded, and every unloaded block and the job's
// result printed (ldpc/dv/test_dec.py compares them with the model).
//   stimulus  (+in=FILE) a job: "rate maxit", then 24 lines, one per block column, of the 81
//             values as one hex number (lane z in nibble z, two's complement)
//   output    (+out=FILE) "U col dec_hex raw_hex" per block, "D bank iters conv cycles" per job
`timescale 1ns/1ps
module ld_dec_tb;
    import ld_pkg::*;
    logic clk = 0, rst_n = 0;
    always #10 clk = ~clk;
    logic start = 0, s_bank = 0, taken;
    logic [1:0] s_rate = 0;
    logic [6:0] s_maxit = 1;
    logic lw_en = 0, lw_bank = 0;
    logic [4:0] lw_col = 0;
    logic [Z*AB-1:0] lw_app = 0;
    logic [Z-1:0] lw_raw = 0;
    logic uo_we, done, d_bank, d_conv, busy;
    logic [4:0] uo_col;
    logic [Z-1:0] uo_dec, uo_raw;
    logic [6:0] d_iters;
    logic [19:0] d_cycles;
    ld_dec dut (.*);

    integer fi, fo, n, rate_i, maxit_i;
    string line;
    logic [Z*4-1:0] colv;
    initial begin
        string fin, fout;
        if (!$value$plusargs("in=%s", fin)) fin = "stim.txt";
        if (!$value$plusargs("out=%s", fout)) fout = "out.txt";
        fi = $fopen(fin, "r");
        fo = $fopen(fout, "w");
        repeat (3) @(posedge clk);
        rst_n = 1;
        @(posedge clk);
        while ($fscanf(fi, "%d %d\n", rate_i, maxit_i) == 2) begin
            for (int c = 0; c < NB; c++) begin
                n = $fscanf(fi, "%h\n", colv);
                @(negedge clk);
                lw_en = 1; lw_bank = s_bank; lw_col = 5'(c);
                for (int z = 0; z < Z; z++) begin
                    lw_app[z*AB +: AB] = AB'($signed(colv[z*4 +: 4]) <<< SH);
                    lw_raw[z] = colv[z*4 + 3];
                end
            end
            @(negedge clk);
            lw_en = 0; start = 1; s_rate = 2'(rate_i); s_maxit = 7'(maxit_i);
            @(negedge clk);
            while (!taken) @(negedge clk);
            start = 0;
            while (!done) begin
                if (uo_we) $fwrite(fo, "U %0d %h %h\n", uo_col, uo_dec, uo_raw);
                @(negedge clk);
            end
            $fwrite(fo, "D %0d %0d %0d %0d\n", d_bank, d_iters, d_conv, d_cycles);
            s_bank = !s_bank;
        end
        $fclose(fo);
        $finish;
    end
endmodule
