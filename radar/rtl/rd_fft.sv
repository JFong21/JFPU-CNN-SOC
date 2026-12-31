// Streaming radix-2 FFT, decimation in frequency, single-path delay feedback (R2SDF): one complex
// sample in and one out per clock (or slower: everything that holds samples moves only on in_v),
// LOG2N stages in a row. radar/model/rd_model.py fft_sdf() is the arithmetic, bit for bit.
//
// Stage s (D = N >> (s+1)) counts its input samples mod 2D:
//   first half  (count < D):  the sample goes into a D-long delay line; out goes the delay line's
//                             oldest word (the difference stored a block-half ago) times the
//                             twiddle W^(count 2^s)
//   second half (count >= D): a = the delay line's oldest (the sample D earlier), b = the sample:
//                             out goes a + b, into the delay line goes a - b
// (both halved, rounding to even, when SCALE[s] is set, then saturated to W bits). So a stage
// delays by D samples, the chain by N - 1: the output that comes out with the (N-1+p)-th input of
// a block (counting from the block's first) is position p, X[bitrev(p)]. Blocks must start on
// input counts that are multiples of N (feed whole blocks: the user pads with zeros).
// The multiply (and its bypass for the sums) is a fixed 4-clock pipeline after each stage that
// runs every clock with a valid bit, so a stage's output can come out between inputs.
// Products are rounded once: (re re' - im im' + 2^15) >>> 16 (twiddles are Q16, +1.0 = 65536),
// saturated to W bits. The last stage's twiddle is 1 and the one before's 1 or -j: no multipliers.
// Sizes: N = 512 (the range FFT's table) or any N <= 128 (the 128-point table, every 128/N-th).
module rd_fft #(
    parameter int          LOG2N = 9,
    parameter int          W     = 18,
    parameter logic [15:0] SCALE = 16'd0     // bit s: stage s halves
)(
    input  logic                clk,
    input  logic                rst_n,
    input  logic                in_v,
    input  logic signed [W-1:0] in_re,
    input  logic signed [W-1:0] in_im,
    output logic                out_v,
    output logic signed [W-1:0] out_re,
    output logic signed [W-1:0] out_im
);
    logic                v   [LOG2N+1];
    logic signed [W-1:0] xre [LOG2N+1];
    logic signed [W-1:0] xim [LOG2N+1];
    assign v[0] = in_v;
    assign xre[0] = in_re;
    assign xim[0] = in_im;
    for (genvar s = 0; s < LOG2N; s++) begin : g_st
        rd_fft_stage #(.LOG2N (LOG2N), .S (s), .W (W), .HALVE (SCALE[s])) u_st (
            .clk, .rst_n, .in_v (v[s]), .in_re (xre[s]), .in_im (xim[s]),
            .out_v (v[s+1]), .out_re (xre[s+1]), .out_im (xim[s+1])
        );
    end
    assign out_v  = v[LOG2N];
    assign out_re = xre[LOG2N];
    assign out_im = xim[LOG2N];
endmodule

module rd_fft_stage #(
    parameter int   LOG2N = 9,
    parameter int   S     = 0,
    parameter int   W     = 18,
    parameter logic HALVE = 1'b0
)(
    input  logic                clk,
    input  logic                rst_n,
    input  logic                in_v,
    input  logic signed [W-1:0] in_re,
    input  logic signed [W-1:0] in_im,
    output logic                out_v,
    output logic signed [W-1:0] out_re,
    output logic signed [W-1:0] out_im
);
`include "rd_tables.svh"
    localparam int D  = 1 << (LOG2N - 1 - S);
    localparam int CW = LOG2N - S;           // count bits (mod 2D)
    localparam int KW = LOG2N - 1;           // twiddle index bits
    localparam logic signed [W-1:0] MAXV = W'((1 << (W - 1)) - 1);
    localparam logic signed [W-1:0] MINV = -MAXV - 1;
    localparam logic signed [W+17:0] RND = (W+18)'(32768);

    function automatic logic signed [W-1:0] sat_w(input logic signed [W+1:0] x);
        if (x > (W+2)'(MAXV)) return MAXV;
        if (x < (W+2)'(MINV)) return MINV;
        return W'(x);
    endfunction
    // a + b or a - b (W+1 bits), halved rounding to even when HALVE, saturated
    function automatic logic signed [W-1:0] bfly(input logic signed [W:0] x);
        logic signed [W+1:0] y;
        y = (W+2)'(x);
        if (HALVE) y = (y >>> 1) + $signed({{(W+1){1'b0}}, x[0] & x[1]});
        return sat_w(y);
    endfunction

    logic [CW-1:0] cnt;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)    cnt <= '0;
        else if (in_v) cnt <= cnt + 1'b1;
    wire second = cnt[CW-1];

    // ---- the delay line: D words, the oldest always ready (dl_re/dl_im) ----------------------------
    logic signed [W-1:0] dl_re, dl_im, di_re, di_im;
    if (D <= 2) begin : g_sr
        logic [2*W-1:0] sr [D];
        always_ff @(posedge clk)
            if (in_v) begin
                sr[0] <= {di_re, di_im};
                for (int i = 1; i < D; i++) sr[i] <= sr[i-1];
            end
        assign {dl_re, dl_im} = sr[D-1];
    end else begin : g_ram
        localparam int AW = $clog2(D);
        logic [2*W-1:0] mem [D];
        logic [AW-1:0]  ptr;
        logic [2*W-1:0] q;
        wire  [AW-1:0]  nxt = (ptr == AW'(D - 1)) ? '0 : ptr + 1'b1;
        always_ff @(posedge clk or negedge rst_n)
            if (!rst_n)    ptr <= '0;
            else if (in_v) ptr <= nxt;
        always_ff @(posedge clk) begin
            if (in_v) mem[ptr] <= {di_re, di_im};
            q <= mem[in_v ? nxt : ptr];          // the next oldest, ready before the next sample
        end
        assign {dl_re, dl_im} = q;
    end

    // ---- butterfly ------------------------------------------------------------------------------
    logic signed [W-1:0] s_re, s_im, d_re, d_im;
    assign s_re = bfly((W+1)'(dl_re) + (W+1)'(in_re));
    assign s_im = bfly((W+1)'(dl_im) + (W+1)'(in_im));
    assign d_re = bfly((W+1)'(dl_re) - (W+1)'(in_re));
    assign d_im = bfly((W+1)'(dl_im) - (W+1)'(in_im));
    assign di_re = second ? d_re : in_re;
    assign di_im = second ? d_im : in_im;

    logic [KW-1:0] kidx;
    if (CW > 1) begin : g_k
        assign kidx = KW'(cnt[CW-2:0]) << S;
    end else begin : g_k0
        assign kidx = '0;
    end

    // ---- output pipeline: p0 value + twiddle index, p1 twiddle, p2 products, p3 sum/round -----
    logic                v0, v1, v2, m0, m1, m2;
    logic signed [W-1:0] a0r, a0i, a1r, a1i, a2r, a2i;
    logic [KW-1:0]       k0;
    logic signed [17:0]  w1r, w1i;
    logic signed [W+17:0] prr, pii, pri, pir;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            v0 <= 1'b0; v1 <= 1'b0; v2 <= 1'b0; out_v <= 1'b0;
        end else begin
            v0 <= in_v; v1 <= v0; v2 <= v1; out_v <= v2;
        end
    end
    // (stage LOG2N-2: the index is 0 or N/4; remember which, three clocks on)
    logic a0_j, a1_j, a2_j;
    always_ff @(posedge clk) begin
        a0_j <= cnt[0];
        a1_j <= a0_j;
        a2_j <= a1_j;
    end
    always_ff @(posedge clk) begin
        // p0: a sum goes out as it is; a stored difference goes out times W^(cnt 2^S)
        m0  <= !second;
        a0r <= second ? s_re : dl_re;
        a0i <= second ? s_im : dl_im;
        k0  <= kidx;
        // p1
        m1 <= m0; a1r <= a0r; a1i <= a0i;
        if (LOG2N == 9) begin w1r <= rd_twr_re(8'(k0)); w1i <= rd_twr_im(8'(k0)); end
        else begin                                          // N <= 128: W_N^k = W_128^(k 128/N)
            w1r <= rd_twd_re(6'(32'(k0) << (7 - LOG2N)));
            w1i <= rd_twd_im(6'(32'(k0) << (7 - LOG2N)));
        end
        // p2
        m2 <= m1; a2r <= a1r; a2i <= a1i;
        prr <= a1r * w1r; pii <= a1i * w1i; pri <= a1r * w1i; pir <= a1i * w1r;
        // p3
        if (!m2 || S == LOG2N - 1) begin                    // a sum, or the last stage (W^0)
            out_re <= a2r; out_im <= a2i;
        end else if (S == LOG2N - 2) begin                  // W^0 or W^(N/4) = -j
            if (a2_j) begin
                out_re <= a2i; out_im <= sat_w(-(W+2)'(a2r));
            end else begin
                out_re <= a2r; out_im <= a2i;
            end
        end else begin
            out_re <= sat_w((W+2)'((prr - pii + RND) >>> 16));
            out_im <= sat_w((W+2)'((pri + pir + RND) >>> 16));
        end
    end
endmodule
