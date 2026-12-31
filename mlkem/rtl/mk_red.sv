// x mod 3329 for 0 <= x < 2^25, Barrett: t = (x * 10079) >> 25 under-estimates x / q by at most one,
// so r = x - t q is in [0, 2q) and one conditional subtract finishes it (model/test_model.py checks
// the formula over every x). Three clocks.
module mk_red (
    input  logic        clk,
    input  logic [24:0] x,
    output logic [11:0] r
);
    logic [24:0] x1;
    logic [13:0] t1;
    logic [12:0] r2;
    always_ff @(posedge clk) begin
        x1 <= x;
        t1 <= 14'((39'(x) * 39'd10079) >> 25);
        r2 <= 13'(x1 - 25'(t1) * 25'd3329);
        r  <= (r2 >= 13'd3329) ? 12'(r2 - 13'd3329) : r2[11:0];
    end
endmodule
