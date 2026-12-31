// The RAM delay line of the radar FFT's stages (rd_fft_stage g_ram in radar/rtl/rd_fft.sv, guide 84),
// D = 8: for any pattern of gaps, the word it offers (dl_re, dl_im) is the one written D samples
// before, from the D-th sample on. k-induction with the memory's contents as the invariant: the
// word at (ptr + j) mod D is the one written D - j samples ago, and the read register holds the
// one at ptr. (A long bounded run of the whole stage with free gaps grows too slowly for a SAT
// solver through this memory; with this proven, rd_fft_formal checks the stage's schedule
// against the reference with gaps at D <= 2, and with a sample every clock at D = 8.)
module rd_fft_dl_formal (
    input logic              clk,
    input logic              in_v,
    input logic signed [7:0] in_re,
    input logic signed [7:0] in_im
);
    localparam int D = 8;
    logic rst_n = 1'b0;
    always_ff @(posedge clk) rst_n <= 1'b1;
    wire iv = in_v && rst_n;
    logic                out_v;
    logic signed [7:0]   out_re, out_im;
    rd_fft_stage #(.LOG2N (4), .S (0), .W (8), .HALVE (1'b0)) dut (
        .clk, .rst_n, .in_v (iv), .in_re, .in_im, .out_v, .out_re, .out_im
    );
    // what went in, newest first (packed), and how many
    logic [16*D-1:0] sh;
    logic [3:0]      fill = '0;
    always_ff @(posedge clk)
        if (iv) begin
            sh <= {sh[16*(D-1)-1:0], dut.di_re, dut.di_im};
            if (fill != 4'(D)) fill <= fill + 1'b1;
        end
    always_comb if (rst_n) begin
        assert (fill <= 4'(D));
        if (fill == 4'(D)) assert ({dut.dl_re, dut.dl_im} == sh[16*(D-1) +: 16]);
        for (int j = 0; j < D; j++)
            if (D - 1 - j < int'(fill))
                assert (dut.g_ram.mem[(int'(dut.g_ram.ptr) + j) % D] == sh[16*(D-1-j) +: 16]);
        if (fill == 4'(D)) assert (dut.g_ram.q == dut.g_ram.mem[dut.g_ram.ptr]);
        if (fill != 4'(D)) assert (int'(dut.g_ram.ptr) == int'(fill));
    end
endmodule
