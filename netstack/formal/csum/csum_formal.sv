// Formal harness for the Internet checksum adder (net_pkg::csum_add), which both net_rx and
// net_engine use one 16-bit word at a time.
//
// The checksum is defined on the plain sum S of all the words: fold the carries out of bit
// 15 back in until it fits 16 bits. The hardware instead folds after every addition (an
// "end-around carry"), so it never needs a wide register. This proves the two always agree:
//
//   p_equiv   acc == fold(S) after any number of words (k-induction, so unbounded; S is a
//             32-bit shadow sum, and the solver must keep it below 2^32 - 2^16, which is
//             65537 words of 0xFFFF: longer than any IPv4 packet's 32768 words)
//   p_zero    acc is 0 only if every word so far was 0: a valid packet always sums to FFFF,
//             never 0, so "== FFFF" is the right receive check
// and covers a run whose result is FFFF after a word that carried (the fold mattered).
module csum_formal (
    input logic        clk,
    input logic        rst_n,
    input logic        add_v,
    input logic [15:0] w                 // any word
);
    import net_pkg::*;
    logic init = 1'b1;
    always @(posedge clk) init <= 1'b0;
    always @(*) if (init) assume (!rst_n);

    logic [15:0] acc;
    logic [31:0] S;
    logic        nz;                     // a nonzero word has been added
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            acc <= '0; S <= '0; nz <= 1'b0;
        end else if (add_v) begin
            acc <= csum_add(acc, w);
            S   <= S + 32'(w);
            nz  <= nz || w != 16'd0;
        end
    end

    function automatic logic [15:0] fold(input logic [31:0] s);
        logic [16:0] t;
        t = {1'b0, s[15:0]} + {1'b0, s[31:16]};
        return t[15:0] + {15'd0, t[16]};
    endfunction

    always @(*) if (!init) assume (S < 32'hFFFF_0000);
    always @(*) if (!init && rst_n) begin
        p_equiv: assert (acc == fold(S));
        p_zero:  assert ((acc == 16'd0) == !nz);
    end
    logic carried;
    always_ff @(posedge clk) carried <= rst_n && add_v && ({1'b0, acc} + {1'b0, w}) > 17'hFFFF;
    always @(*) if (!init && rst_n) c_fold: cover (carried && acc == 16'hFFFF);
endmodule
