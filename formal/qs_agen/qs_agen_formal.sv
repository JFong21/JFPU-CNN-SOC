// Formal check of the quantum simulator's bank layout (qsim/rtl/qs_pkg.sv: qs_base, qs_idx,
// qs_loc, qs_fold, the functions qs_engine computes its addresses with; guide 88). For every qubit
// count nq, target t < nq and two different groups g, g2 of a pass:
//   * lane r's index is in bank fold(base) ^ r at address qs_loc: the 16 lanes hit 16 different
//     banks, and the RTL's address for each bank is the index's address
//   * lanes r and r ^ 2^tb (tb = t mod 4) are a pair: indices i and i | 2^t, bit t of i clear
//   * the base has the chosen bits (t and 0..3 but tb) clear, the lanes only change chosen bits,
//     and two groups have different bases: no index is touched twice in a pass; with
//     2^max(nq, 4) / 16 groups of 16, each index of the state exactly once
//   * every index is below 2^max(nq, 4)
// No clock needed (the functions are combinational): one step proves it for all inputs.
module qs_agen_formal import qs_pkg::*; (
    input logic        clk,
    input logic [3:0]  t,                  // (free inputs: one step covers every value)
    input logic [4:0]  nq,
    input logic [11:0] g, g2
);
    wire [4:0]  nr   = (nq < 5'd4) ? 5'd4 : nq;
    wire [11:0] gmax = 12'((1 << (nr - 5'd4)) - 1);
    wire [1:0]  tb   = t[1:0];
    wire [15:0] chosen = (16'hF & ~(16'd1 << tb)) | (16'd1 << t);
    always_comb begin
        assume (nq >= 5'd1 && nq <= 5'd16);
        assume (5'(t) < nq);
        assume (g <= gmax && g2 <= gmax && g != g2);
    end
    wire [15:0] b  = qs_base(g, t);
    wire [15:0] b2 = qs_base(g2, t);
    always_comb begin
        assert ((b & chosen) == '0);
        assert (b != b2);
        for (int r = 0; r < 16; r++) begin
            automatic logic [15:0] i = qs_idx(b, 4'(r), t);
            assert (qs_fold(i) == (qs_fold(b) ^ 4'(r)));
            assert (i[15:4] == qs_loc(b, 4'(r), t));
            assert ((i & ~chosen) == b);
            assert (32'(i) < (32'd1 << nr));
            if (!r[tb]) begin
                assert (!i[t]);
                assert (qs_idx(b, 4'(r) | (4'd1 << tb), t) == (i | (16'd1 << t)));
            end
        end
    end
`ifdef COVER
    always_comb begin
        cover (nq == 5'd16 && t == 4'd15 && g == 12'hFFF);
        cover (nq == 5'd5 && t == 4'd4 && g == 12'd1);
    end
`endif
endmodule
