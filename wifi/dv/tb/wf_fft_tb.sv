// wf_fft against wf_model.fft64: +in has windows of 64 "re im" lines; each is fed when the
// FFT's counter is at 0, with a random number of idle blocks between; +out gets "pos re im".
`timescale 1ns/1ps
module wf_fft_tb;
    logic clk = 0, rst_n = 0;
    always #10 clk = !clk;
    logic [5:0] in_cnt, out_pos;
    logic in_valid = 0, out_valid;
    logic signed [12:0] in_r = 0, in_i = 0;
    logic signed [18:0] out_r, out_i;
    wf_fft dut (.*);
    int fi, fo, nw = 0, got = 0;
    int wr [64000]; int wi [64000];
    initial begin
        string fin, fout; int a, b, n;
        void'($value$plusargs("in=%s", fin)); void'($value$plusargs("out=%s", fout));
        fi = $fopen(fin, "r"); fo = $fopen(fout, "w");
        n = 0;
        while ($fscanf(fi, "%d %d", a, b) == 2) begin wr[n] = a; wi[n] = b; n++; end
        nw = n / 64;
        repeat (3) @(posedge clk); rst_n = 1;
        for (int w = 0; w < nw; w++) begin
            if ($urandom_range(0, 1)) repeat (64) @(posedge clk);
            while (in_cnt != 0) begin @(negedge clk); end
            for (int k = 0; k < 64; k++) begin
                in_valid = 1; in_r = 13'(wr[64*w+k]); in_i = 13'(wi[64*w+k]);
                @(negedge clk);
            end
            in_valid = 0; in_r = 13'($urandom); in_i = 13'($urandom);
        end
        repeat (200) @(posedge clk);
        $fclose(fo); $finish;
    end
    always @(posedge clk) if (out_valid) $fdisplay(fo, "%0d %0d %0d", out_pos, out_r, out_i);
endmodule
