// rd_fft alone: samples from a file (+in=FILE: one "re im" pair of signed decimals a line), fed
// with random gaps (+gaps=<percent>), every output written to +out=FILE as "re im".
`timescale 1ns/1ps
module rd_fft_tb #(parameter int LOG2N = 9, parameter int W = 18, parameter int SCALE = 0);
    logic clk = 0, rst_n = 0;
    always #10 clk = ~clk;
    logic in_v = 0, out_v;
    logic signed [W-1:0] in_re = 0, in_im = 0, out_re, out_im;
    rd_fft #(.LOG2N (LOG2N), .W (W), .SCALE (16'(SCALE))) dut (.*);
    integer fi, fo, gaps, a, b, n_in = 0, n_out = 0, idle = 0;
    initial begin
        string fin, fout;
        if (!$value$plusargs("in=%s", fin)) fin = "in.txt";
        if (!$value$plusargs("out=%s", fout)) fout = "out.txt";
        if (!$value$plusargs("gaps=%d", gaps)) gaps = 0;
        fi = $fopen(fin, "r");
        fo = $fopen(fout, "w");
        repeat (3) @(posedge clk);
        rst_n = 1;
        while ($fscanf(fi, "%d %d\n", a, b) == 2) begin
            @(negedge clk);
            while (gaps > 0 && ($urandom % 100) < gaps) begin
                in_v = 0;
                @(negedge clk);
            end
            in_v = 1; in_re = W'(a); in_im = W'(b); n_in++;
        end
        @(negedge clk);
        in_v = 0;
        repeat (40) @(posedge clk);
        $fclose(fo);
        $finish;
    end
    always @(posedge clk) if (rst_n && out_v) $fwrite(fo, "%0d %0d\n", out_re, out_im);
endmodule
