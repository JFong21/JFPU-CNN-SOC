// Unit testbench of one convolution layer (sr_conv) with random stalls on both sides: the test
// (sr/dv/test_conv.py) writes random weights and frames, this drives them in and writes out what
// comes out, for the model to check.
//   +in=<file>    hex lines, one input pixel (CIN*8 bits) each, NF frames of W*H in raster order
//   +out=<file>   hex lines, one output pixel each, "F" before each frame
//   +nf=<frames>  +seed=<n>  +pin=<0..100> chance (%) that the input offers a pixel in a clock
//   +pout=<0..100> chance that the output is taken in a clock
`timescale 1ns/1ps
module sr_conv_tb #(
    parameter int CIN = 16, COUT = 16, K = 4, RQ = 1, LAST = 0, W = 12, H = 9, SH = 20,
    parameter WFILE = "w.hex", BFILE = "b.hex", MFILE = "m.hex",
    localparam int OB = LAST ? 9 : 8
);
    logic clk = 1'b0;
    always #5 clk = !clk;
    logic rst_n = 1'b0;
    logic start = 1'b0;
    logic in_valid = 1'b0, in_ready, out_valid, out_ready = 1'b0;
    logic [CIN*8-1:0] in_data = '0;
    logic [COUT*OB-1:0] out_data;
    sr_conv #(.CIN (CIN), .COUT (COUT), .K (K), .RQ (RQ), .LAST (LAST[0]), .W (W), .H (H), .SH (SH),
              .WFILE (WFILE), .BFILE (BFILE), .MFILE (MFILE)) dut (
        .clk, .rst_n, .start, .in_valid, .in_ready, .in_data, .out_valid, .out_ready, .out_data);

    int nf = 1, pin = 100, pout = 100, seed = 1, fo, fi;
    logic [CIN*8-1:0] pix [4 * W * H];
    int got = 0, cyc = 0;
    initial begin
        string s;
        void'($value$plusargs("nf=%d", nf));
        void'($value$plusargs("pin=%d", pin));
        void'($value$plusargs("pout=%d", pout));
        void'($value$plusargs("seed=%d", seed));
        void'($urandom(seed));

        if (!$value$plusargs("in=%s", s)) $fatal(1, "no +in");
        $readmemh(s, pix);
        if (!$value$plusargs("out=%s", s)) $fatal(1, "no +out");
        fo = $fopen(s, "w");
        repeat (3) @(posedge clk);
        rst_n = 1'b1;
        for (int f = 0; f < nf; f++) begin
            @(negedge clk); start = 1'b1; @(negedge clk); start = 1'b0;
            $fwrite(fo, "F\n");
            fork
                begin   // the input
                    for (int i = 0; i < W * H; i++) begin
                        while ($urandom_range(99) >= pin) @(negedge clk);
                        in_valid = 1'b1; in_data = pix[f * W * H + i];
                        @(posedge clk);
                        while (!in_ready) @(posedge clk);
                        @(negedge clk);
                        in_valid = 1'b0;
                    end
                end
                begin   // the output
                    automatic int n = 0;
                    while (n < W * H) begin
                        @(negedge clk);
                        out_ready = $urandom_range(99) < pout;
                        @(posedge clk);
                        if (out_valid && out_ready) begin $fwrite(fo, "%h\n", out_data); n++; end
                    end
                    @(negedge clk); out_ready = 1'b0;
                end
            join
            // the layer must be empty now
            repeat (20) @(posedge clk);
            if (out_valid) $fatal(1, "an extra output");
        end
        $fwrite(fo, "E %0d\n", cyc);
        $fclose(fo);
        $finish;
    end
    always @(posedge clk) begin
        cyc <= cyc + 1;
        if (cyc > 50_000_000) $fatal(1, "timeout");
    end
endmodule
