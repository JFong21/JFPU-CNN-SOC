// One stage of the radar's streaming FFT (rd_fft_stage in radar/rtl/rd_fft.sv, guide 84) at N = 16,
// W = 8, against a butterfly written here from the textbook definition, with its own twiddle
// constants. For the n-th input (counting from the first; i = n mod 2D, D = 16 >> (S+1)) the stage's
// output 4 clocks later is
//   i >= D: a + b of x[n-D] and x[n]                 (halved rounding to even if HALVE, saturated)
//   i <  D: (a - b of x[n-2D] and x[n-D]) x W_16^(i 2^S), (re re' - im im' + 2^15) >>> 16, saturated
// (the first D outputs carry the empty delay line and are not checked). Bounded (bmc), 2-3 blocks.
//   S = 3: the last stage (twiddle 1), S = 2: the 1 / -j stage, both with free gaps between samples
//   (GAPS = 1) and shift-register delay lines.
//   S = 0: the RAM delay line and real multipliers. Two things are too slow for a SAT solver here:
//   proving two multiplier circuits equal (minutes an output), and following the RAM through free
//   gaps (each step doubles the time). So this stage is checked with a sample every clock
//   (GAPS = 0), its differences at the multiplier's operands (the value, and W^k as the table gives
//   it), and rd_fft_dl_formal.sv proves the RAM delay line by itself with free gaps (k-induction).
//   The rest of the stage's logic (the counter, the output pipeline) is the same code as S = 2's.
// What the multiplier does with its operands is checked against the model and numpy in
// radar/dv/test_fft.py and test_model.py, and whole FFTs of every size run there.
module rd_fft_formal #(
    parameter int LOG2N = 4,
    parameter int S     = 0,
    parameter int HALVE = 0,
    parameter int LIM   = 8,          // inputs limited to LIM-bit values
    parameter int GAPS  = 1           // 0: a sample every clock
)(
    input logic              clk,
    input logic              in_v,
    input logic signed [7:0] in_re,
    input logic signed [7:0] in_im
);
    localparam int W = 8, D = (1 << LOG2N) >> (S + 1);
    logic rst_n = 1'b0;
    always_ff @(posedge clk) rst_n <= 1'b1;
    wire iv = in_v && rst_n;
    logic                out_v;
    logic signed [W-1:0] out_re, out_im;
    rd_fft_stage #(.LOG2N (LOG2N), .S (S), .W (W), .HALVE (1'(HALVE))) dut (
        .clk, .rst_n, .in_v (iv), .in_re, .in_im, .out_v, .out_re, .out_im
    );

    function automatic int sat(input int x);
        return x > 127 ? 127 : x < -128 ? -128 : x;
    endfunction
    function automatic int bf(input int x);          // halve (round half to even), saturate
        int q;
        if (HALVE == 0) return sat(x);
        q = x >>> 1;
        if (x[0] && q[0]) q = q + 1;
        return sat(q);
    endfunction
    // x times cos(2 pi k / 16) and times -sin(2 pi k / 16), both x 65536 rounded (W_16^k = c + j s);
    // a constant product per k, so the solver sees no general multiplier on this side
    function automatic logic signed [27:0] mc(input logic signed [8:0] x, input int k);
        case (k)
            0: return 28'(x) * 28'sd65536;  1: return 28'(x) * 28'sd60547;  2: return 28'(x) * 28'sd46341;
            3: return 28'(x) * 28'sd25080;  4: return '0;                   5: return -(28'(x) * 28'sd25080);
            6: return -(28'(x) * 28'sd46341); default: return -(28'(x) * 28'sd60547);
        endcase
    endfunction
    function automatic logic signed [27:0] ms(input logic signed [8:0] x, input int k);
        case (k)
            0: return '0;                     1: return -(28'(x) * 28'sd25080); 2: return -(28'(x) * 28'sd46341);
            3: return -(28'(x) * 28'sd60547); 4: return -(28'(x) * 28'sd65536); 5: return -(28'(x) * 28'sd60547);
            6: return -(28'(x) * 28'sd46341); default: return -(28'(x) * 28'sd25080);
        endcase
    endfunction

    always_comb if (!GAPS && rst_n) assume (in_v);
    always_comb if (LIM < 8) begin
        assume ($signed(in_re) >= -(1 <<< (LIM - 1)) && $signed(in_re) < (1 <<< (LIM - 1)));
        assume ($signed(in_im) >= -(1 <<< (LIM - 1)) && $signed(in_im) < (1 <<< (LIM - 1)));
    end

    // the last 2D inputs, newest first, and how many came
    logic [16*D-1:0] hr = '0, hi = '0;                // packed: entry k at bits 8k (not a memory)
    logic [6:0] n = '0;
    always_ff @(posedge clk)
        if (iv) begin
            hr <= {hr[16*D-9:0], in_re};
            hi <= {hi[16*D-9:0], in_im};
            if (n != 7'h7f) n <= n + 1'b1;
        end
    // the expected output for this input
    int  i, er, ei, ar, ai, dr, dii, k;
    logic ok;
    always_comb begin
        i = int'(n & 7'(2 * D - 1));
        ok = 1'b0; er = 0; ei = 0; ar = 0; ai = 0; dr = 0; dii = 0; k = 0;
        if (i >= D) begin
            ok = n >= 7'(D);
            er = bf(int'($signed(hr[8*(D-1) +: 8])) + int'(in_re));
            ei = bf(int'($signed(hi[8*(D-1) +: 8])) + int'(in_im));
        end else begin
            ok = n >= 7'(2 * D);
            ar = int'($signed(hr[8*(2*D-1) +: 8])); ai = int'($signed(hi[8*(2*D-1) +: 8]));                    // x[n-2D]
            dr = bf(ar - int'($signed(hr[8*(D-1) +: 8]))); dii = bf(ai - int'($signed(hi[8*(D-1) +: 8])));    // minus x[n-D]
            k = ((i << S) << (4 - LOG2N)) & 7;             // as a power of W_16
            er = sat(int'((mc(9'(dr), k) - ms(9'(dii), k) + 28'sd32768) >>> 16));
            ei = sat(int'((ms(9'(dr), k) + mc(9'(dii), k) + 28'sd32768) >>> 16));
        end
    end
    // 4 clocks to the output
    localparam bit MUL = S < LOG2N - 2;                 // this stage's differences go through multipliers
    // Where real multipliers work (every stage but the last two), the stage's multiplier
    // operands are checked a clock into the pipeline (the value and W^k, as the table gives it,
    // against this file's constants) instead of the products: proving two multiplier circuits equal
    // bit for bit takes a SAT solver minutes per output. What the multiplier does with them is
    // (re re' - im im' + 2^15) >>> 16, saturated: radar/dv/test_fft.py and test_model.py check that
    // against the model and numpy.
    logic        qv = 1'b0, qv1 = 1'b0, qmul = 1'b0, qmul1 = 1'b0;
    logic signed [7:0]  qd_r = '0, qd_i = '0, qd_r1 = '0, qd_i1 = '0;
    logic signed [17:0] qw_r = '0, qw_i = '0, qw_r1 = '0, qw_i1 = '0;
    always_ff @(posedge clk) begin
        qv <= iv && ok && i < D; qmul <= MUL;
        qd_r <= 8'(dr); qd_i <= 8'(dii); qw_r <= 18'(mc(9'sd1, k)); qw_i <= 18'(ms(9'sd1, k));
        qv1 <= qv; qmul1 <= qmul; qd_r1 <= qd_r; qd_i1 <= qd_i; qw_r1 <= qw_r; qw_i1 <= qw_i;
    end
    always_comb if (rst_n && qv1 && qmul1) begin
        assert (dut.m1 && dut.a1r == qd_r1 && dut.a1i == qd_i1);
        assert (dut.w1r == qw_r1 && dut.w1i == qw_i1);
    end
    logic [3:0]  pmul = '0;
    always_ff @(posedge clk) pmul <= {pmul[2:0], i < D && MUL};

    logic [3:0]  pv = '0;
    logic [31:0] pr = '0, pim = '0;
    always_ff @(posedge clk) begin
        pv <= {pv[2:0], iv && ok};
        pr <= {pr[23:0], 8'(er)};
        pim <= {pim[23:0], 8'(ei)};
    end
    always_comb if (rst_n) begin
        if (pv[3]) assert (out_v);
        if (pv[3] && !pmul[3]) begin
            assert (out_re == $signed(pr[31:24]));
            assert (out_im == $signed(pim[31:24]));
        end
    end
`ifdef COVER
    always_comb cover (rst_n && pv[3] && n >= 7'(6 * D));
`endif
endmodule
