// The board's random bits: free-running ring oscillators, sampled, XORed together, with the two
// continuous health tests of NIST SP 800-90B section 4.4 on the raw bits, into a 256-byte ring
// buffer that the engine's RNG hashes (with its pool) whenever a job needs seeds.
//
// HONEST LIMITS (docs/learn/86-ml-kem.md "Randomness"): nobody has measured these oscillators'
// entropy. The health test cutoffs assume 0.5 bits of min-entropy a raw bit, which is a guess, not
// an SP 800-90B assessment; the tests only catch a source that has stopped or become badly
// biased. Sampling every DIV clocks makes neighbouring bits correlated. Treat keys made from this
// as demonstration keys.
//
//   raw bit      XOR of NRO oscillators (lengths 3, 5, 7, ... inverters), each through two
//                flip-flops, every DIV clocks
//   RCT          repetition count: RCT_C identical bits in a row -> fail (C = 1 + 20 / H, H = 0.5)
//   APT          adaptive proportion: in each window of APT_W bits, APT_C or more equal to the
//                window's first -> fail (C = 1 + CRITBINOM(1024, 2^-H, 1 - 2^-20) = 793)
//   ok           after the first full window has passed (start-up test), the buffer has been
//                filled once (so the first seeds hash 256 fresh bytes, not the power-up zeros),
//                and no test has failed; a failure holds until reset
// In simulation (and the open-source estimate, which can't take combinational loops) each
// oscillator is a xorshift generator; +trng_stuck=<n> holds the raw bit at 0 from bit n on.
module mk_trng #(
    parameter int NRO   = 8,
    parameter int DIV   = 4,
    parameter int RCT_C = 41,
    parameter int APT_W = 1024,
    parameter int APT_C = 793
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic [7:0]  rd_addr,
    output logic [7:0]  rd_data,         // a clock after rd_addr
    output logic        ok,
    output logic        fail,
    output logic [31:0] n_bits,          // raw bits made
    output logic [15:0] n_ones_win,      // ones in the last full APT window (a bias gauge)
    output logic [1:0]  fail_why         // bit 0 RCT, bit 1 APT
);
    // ---- the source ---------------------------------------------------------------------------------
    logic [NRO-1:0] ro;                  // oscillator outputs, asynchronous
`ifdef SYNTHESIS
`ifndef OSS_EST
    for (genvar i = 0; i < NRO; i++) begin : g_ro
        localparam int L = 3 + 2 * i;
        (* DONT_TOUCH = "true", ALLOW_COMBINATORIAL_LOOPS = "true" *) wire [L-1:0] n;
        // stage 0 is a NAND with the enable (the loop is broken in reset), the rest inverters
        (* DONT_TOUCH = "true" *) LUT2 #(.INIT (4'b0111)) u_nand (.I0 (n[L-1]), .I1 (rst_n), .O (n[0]));
        for (genvar j = 1; j < L; j++) begin : g_inv
            (* DONT_TOUCH = "true" *) LUT1 #(.INIT (2'b01)) u_inv (.I0 (n[j-1]), .O (n[j]));
        end
        assign ro[i] = n[L-1];
    end
`define MK_TRNG_REAL
`endif
`endif
`ifndef MK_TRNG_REAL
    logic [31:0] xs [NRO];
    int stuck_at = -1;
`ifndef SYNTHESIS
    initial void'($value$plusargs("trng_stuck=%d", stuck_at));
`endif
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int i = 0; i < NRO; i++) xs[i] <= 32'h9E3779B9 * 32'(i + 1);
        end else begin
            for (int i = 0; i < NRO; i++) begin
                automatic logic [31:0] x = xs[i];
                x = x ^ (x << 13); x = x ^ (x >> 17); x = x ^ (x << 5);
                xs[i] <= x;
            end
        end
    end
    always_comb for (int i = 0; i < NRO; i++) ro[i] = xs[i][0] && !(stuck_at >= 0 && n_bits >= 32'(stuck_at));
`endif
`undef MK_TRNG_REAL

    (* ASYNC_REG = "true" *) logic [NRO-1:0] s1, s2;
    always_ff @(posedge clk) begin
        s1 <= ro;
        s2 <= s1;
    end

    // ---- raw bits, the buffer ----------------------------------------------------------------------
    localparam int DW = $clog2(DIV + 1);
    logic [DW-1:0] dc;
    logic          bv, bit_;
    logic [7:0]    sh;
    logic [2:0]    shn;
    logic [7:0]    wp;
    logic [7:0]    buf_ [256];
    logic          full;                 // every byte of buf_ written since reset
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dc <= '0; bv <= 1'b0; bit_ <= 1'b0; sh <= '0; shn <= '0; wp <= '0; n_bits <= '0; full <= 1'b0;
        end else begin
            bv <= 1'b0;
            dc <= (dc == DW'(DIV - 1)) ? '0 : dc + 1'b1;
            if (dc == '0) begin
                bv <= 1'b1;
                bit_ <= ^s2;
            end
            if (bv) begin
                n_bits <= n_bits + 1'b1;
                sh <= {bit_, sh[7:1]};
                shn <= shn + 1'b1;
                if (shn == 3'd7) begin
                    wp <= wp + 1'b1;
                    if (wp == 8'd255) full <= 1'b1;
                end
            end
        end
    end
    always_ff @(posedge clk) if (bv && shn == 3'd7) buf_[wp] <= {bit_, sh[7:1]};
    always_ff @(posedge clk) rd_data <= buf_[rd_addr];

    // ---- health tests ----------------------------------------------------------------------------------
    logic        last;
    logic [7:0]  rc;                     // repetition count
    logic        aref;
    logic [10:0] ai;                     // position in the APT window
    logic [10:0] ac;                     // matches of the window's first bit
    logic [10:0] a1;                     // ones in the window
    logic        started;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            last <= 1'b0; rc <= '0; aref <= 1'b0; ai <= '0; ac <= '0; a1 <= '0; started <= 1'b0;
            fail <= 1'b0; fail_why <= '0; n_ones_win <= '0;
        end else if (bv) begin
            // RCT
            if (n_bits != 0 && bit_ == last) begin
                if (rc != 8'hFF) rc <= rc + 1'b1;
                if (32'(rc) + 1 >= RCT_C - 1) begin fail <= 1'b1; fail_why[0] <= 1'b1; end
            end else rc <= '0;
            last <= bit_;
            // APT
            if (ai == '0) begin
                aref <= bit_; ac <= 11'd1; a1 <= 11'(bit_); ai <= 11'd1;
            end else begin
                automatic logic [10:0] c = ac + 11'(bit_ == aref);
                ac <= c;
                a1 <= a1 + 11'(bit_);
                if (32'(c) >= APT_C) begin fail <= 1'b1; fail_why[1] <= 1'b1; end
                if (32'(ai) == APT_W - 1) begin
                    ai <= '0;
                    started <= 1'b1;
                    n_ones_win <= 16'(a1 + 11'(bit_));
                end else ai <= ai + 1'b1;
            end
        end
    end
    assign ok = started && full && !fail;
endmodule
