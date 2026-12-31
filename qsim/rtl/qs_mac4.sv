// Four products added up, DSP48 style: p = rc + c0 b0 + c1 b1 + c2 b2 + c3 b3, all exact
// (18 x 25 products, 45-bit sum). The inputs come in together; term j goes through its multiplier
// j clocks after term 0 (input register, product register, then the running sum: one DSP48E1
// each, chained by PCIN). Each coefficient is cu_j when en is high, ci_j when it is low (en and
// both coefficient sets are taken with the amplitudes). Latency 7.
module qs_mac4 import qs_pkg::*; (
    input  logic                   clk,
    input  logic signed [W-1:0]    b [4],
    input  logic                   en,
    input  logic signed [CW-1:0]   cu [4],
    input  logic signed [CW-1:0]   ci [4],
    input  logic signed [44:0]     rc,
    output logic signed [44:0]     p
);
    // term j's inputs delayed j clocks (shift registers: no reset)
    logic signed [W-1:0]  bd [4][4];
    logic                 ed [4];
    always_ff @(posedge clk) begin
        for (int j = 0; j < 4; j++) bd[j][0] <= b[j];
        for (int d = 1; d < 4; d++)
            for (int j = 0; j < 4; j++) bd[j][d] <= bd[j][d-1];
        ed[0] <= en;
        for (int d = 1; d < 4; d++) ed[d] <= ed[d-1];
    end
    // the coefficients are the pass's (constant through it): only en's choice is delayed
    logic signed [W-1:0]  br [4];
    logic signed [CW-1:0] cr [4];
    logic signed [42:0]   m [4];
    logic signed [44:0]   s [4];
    always_ff @(posedge clk) begin
        for (int j = 0; j < 4; j++) begin
            br[j] <= bd[j][j];
            cr[j] <= ed[j] ? cu[j] : ci[j];
            m[j]  <= br[j] * cr[j];
        end
        s[0] <= rc + 45'(m[0]);
        for (int j = 1; j < 4; j++) s[j] <= s[j-1] + 45'(m[j]);
    end
    // (bd[j][0] is b[j] one clock late: term 0 is registered once like the others)
    assign p = s[3];
endmodule
