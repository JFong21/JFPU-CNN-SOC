// The output engine: the decoded information bits of one codeword at a time (a slot, filled by
// the decoder's unloading) go out six bits a clock, as half pixels:
//   pictures  (not test) half pixel A = codeword x (k / 6) + h of both pictures: the channel's
//             hard decisions (RAW) and the decoded bits, if A is inside the 320 x 240 picture
//             (two halves a 12-bit pixel; the last codeword's padding falls off the end)
//   test      the bits are compared with the PRBS-31 the PC sent (ld_model.prbs_bits): errors
//             before decoding (RAW) and after, and codewords with any error left
//   always    bits the decoder changed, codewords, iterations, codewords not converged
// k / 6 is 162, 216, 243 or 270 for the four rates: every codeword ends on a half pixel.
// Info bit i is lane i mod 81 of word i / 81; chunk h is bits 6h..6h+5, read from the window of
// two words (w, w + 1) at offset o, the first bit the most significant of the half pixel.
module ld_out import ld_pkg::*; (
    input  logic        clk,
    input  logic        rst_n,
    // the decoder's unloading into slot up
    input  logic        uo_we,
    input  logic        up,
    input  logic [4:0]  uo_col,
    input  logic [Z-1:0] uo_dec,
    input  logic [Z-1:0] uo_raw,
    // the slot's codeword (written with the decoder's done)
    input  logic        sm_we,
    input  logic [1:0]  sm_rate,
    input  logic        sm_test,
    input  logic [15:0] sm_cw,
    input  logic [15:0] sm_seq,
    input  logic [6:0]  sm_iters,
    input  logic        sm_conv,
    // ld_ctl
    input  logic        go,
    input  logic        op,
    output logic        done,
    // the pictures' write port
    output logic        pw_en,
    output logic [16:0] pw_pix,
    output logic        pw_half,
    output logic [5:0]  pw_raw,
    output logic [5:0]  pw_dec,
    // counters
    output logic [31:0] n_cw,
    output logic [31:0] n_unconv,
    output logic [31:0] n_iters,
    output logic [31:0] n_fixed,
    output logic [31:0] n_tcw,
    output logic [39:0] n_tbits,
    output logic [31:0] n_raw_err,
    output logic [31:0] n_dec_err,
    output logic [31:0] n_cw_err,
    output logic [1:0]  last_rate
);
    localparam int HALVES = 320 * 240 * 2;

    logic [Z-1:0] dm [64];
    logic [Z-1:0] rm [64];
    always_ff @(posedge clk) if (uo_we) begin
        dm[{up, uo_col}] <= uo_dec;
        rm[{up, uo_col}] <= uo_raw;
    end
    logic [1:0]  m_rate [2];
    logic        m_test [2], m_conv [2];
    logic [15:0] m_cw [2], m_seq [2];
    logic [6:0]  m_iters [2];
    always_ff @(posedge clk) if (sm_we) begin
        m_rate[up] <= sm_rate; m_test[up] <= sm_test; m_cw[up] <= sm_cw; m_seq[up] <= sm_seq;
        m_iters[up] <= sm_iters; m_conv[up] <= sm_conv;
    end

    // ---- the walk ------------------------------------------------------------------------------
    typedef enum logic [1:0] {O_IDLE, O_RUN, O_END} ost_t;
    ost_t        st;
    logic        test, issuing;
    logic [8:0]  nh, h;                    // chunks, chunk issued
    logic [4:0]  w;
    logic [6:0]  o;
    logic [24:0] base;                    // (codeword x k/6: 25 bits, any codeword number)
    logic [30:0] prbs;
    logic        anyerr;
    logic [4:0]  w1;
    assign w1 = (w == 5'(KBMAX - 1)) ? w : w + 1'b1;
    logic [2*Z-1:0] win_d, win_r;
    assign win_d = {dm[{op, w1}], dm[{op, w}]};
    assign win_r = {rm[{op, w1}], rm[{op, w}]};
    logic [2*Z-1:0] sh_d, sh_r;
    assign sh_d = win_d >> o;
    assign sh_r = win_r >> o;
    logic [5:0] cd, cr;
    always_comb for (int j = 0; j < 6; j++) begin cd[5 - j] = sh_d[j]; cr[5 - j] = sh_r[j]; end

    // stage 2
    logic        c_v, c_last;
    logic [5:0]  c_dec, c_raw;
    logic [24:0] c_a;
    // the next six PRBS bits (first in bit 5) and state
    logic [5:0]  pexp;
    logic [30:0] pnext;
    always_comb begin
        pnext = prbs;
        for (int j = 0; j < 6; j++) begin
            automatic logic b = pnext[30] ^ pnext[27];
            pexp[5 - j] = b;
            pnext = {pnext[29:0], b};
        end
    end
    function automatic logic [2:0] pop6(input logic [5:0] v);
        return 3'(v[0]) + 3'(v[1]) + 3'(v[2]) + 3'(v[3]) + 3'(v[4]) + 3'(v[5]);
    endfunction
    function automatic logic [8:0] kdiv6(input logic [1:0] r);
        return r == 2'd0 ? 9'd162 : r == 2'd1 ? 9'd216 : r == 2'd2 ? 9'd243 : 9'd270;
    endfunction
    /* verilator lint_off UNUSEDSIGNAL */
    function automatic logic [30:0] seed(input logic [15:0] sq, input logic [15:0] c);   // (seq's top bit unused)
        logic [30:0] s;
        s = {sq[14:0], c} ^ 31'h5A5A5A5A;
        return (s == '0) ? 31'd1 : s;
    endfunction
    /* verilator lint_on UNUSEDSIGNAL */

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= O_IDLE; test <= 1'b0; issuing <= 1'b0; nh <= '0; h <= '0; w <= '0; o <= '0; base <= '0;
            prbs <= 31'd1; anyerr <= 1'b0; done <= 1'b0;
            c_v <= 1'b0; c_last <= 1'b0; c_dec <= '0; c_raw <= '0; c_a <= '0;
            pw_en <= 1'b0; pw_pix <= '0; pw_half <= 1'b0; pw_raw <= '0; pw_dec <= '0;
            n_cw <= '0; n_unconv <= '0; n_iters <= '0; n_fixed <= '0; n_tcw <= '0; n_tbits <= '0;
            n_raw_err <= '0; n_dec_err <= '0; n_cw_err <= '0; last_rate <= '0;
        end else begin
            done <= 1'b0; c_v <= 1'b0; pw_en <= 1'b0;
            case (st)
                O_IDLE: if (go && !done) begin      // (done: ld_ctl frees the slot next clock)
                    test <= m_test[op]; nh <= kdiv6(m_rate[op]); base <= 25'(m_cw[op]) * 25'(kdiv6(m_rate[op]));
                    prbs <= seed(m_seq[op], m_cw[op]); anyerr <= 1'b0; h <= '0; w <= '0; o <= '0;
                    issuing <= 1'b1; st <= O_RUN;
                end
                O_RUN: begin
                    if (issuing) begin
                        c_v <= 1'b1; c_dec <= cd; c_raw <= cr; c_a <= base + 25'(h); c_last <= h == nh - 1'b1;
                        if (h == nh - 1'b1) issuing <= 1'b0;
                        h <= h + 1'b1;
                        if (o + 7'd6 >= 7'(Z)) begin o <= o + 7'd6 - 7'(Z); w <= w + 1'b1; end
                        else o <= o + 7'd6;
                    end
                    if (c_v) begin
                        n_fixed <= n_fixed + 32'(pop6(c_raw ^ c_dec));
                        if (test) begin
                            prbs <= pnext;
                            n_raw_err <= n_raw_err + 32'(pop6(c_raw ^ pexp));
                            n_dec_err <= n_dec_err + 32'(pop6(c_dec ^ pexp));
                            if (c_dec != pexp) anyerr <= 1'b1;
                        end else if (c_a < 25'(HALVES)) begin
                            pw_en <= 1'b1; pw_pix <= c_a[17:1]; pw_half <= c_a[0]; pw_raw <= c_raw; pw_dec <= c_dec;
                        end
                        if (c_last) st <= O_END;
                    end
                end
                O_END: begin
                    n_cw <= n_cw + 1'b1;
                    n_iters <= n_iters + 32'(m_iters[op]);
                    if (!m_conv[op]) n_unconv <= n_unconv + 1'b1;
                    last_rate <= m_rate[op];
                    if (test) begin
                        n_tcw <= n_tcw + 1'b1;
                        n_tbits <= n_tbits + 40'(6 * int'(nh));
                        if (anyerr) n_cw_err <= n_cw_err + 1'b1;
                    end
                    done <= 1'b1; st <= O_IDLE;
                end
                default: st <= O_IDLE;
            endcase
        end
    end
endmodule
