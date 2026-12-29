// LIGHT unit (the SHADE2 pass): the colour a hit adds to its pixel once the shadow ray is
// back, and the weight of the reflected ray. Latency LAT = 16. Bit for bit the second half of
// rt_model.render()'s bounce loop.
//
//   lit  = occluded ? 0 : n.L
//   I    = ambient + (1 - ambient) lit
//   loc  = base * I + (occluded ? 0 : spec * (r.L)^32),  then faded into the horizon by fog
//   k    = reflectivity if another bounce is allowed, else 0 (the surface keeps all its colour)
//   inc  = w (1 - k) loc          added to the pixel
//   w'   = w k                    weight of the reflected ray; more = it is worth tracing
module rt_light import rt_pkg::*; (
    input  logic        clk,
    input  logic [16:0] diff,
    input  logic        occ,
    input  logic [16:0] sp,
    input  logic [7:0]  br, bg, bb,
    input  logic [7:0]  refl,
    input  logic [7:0]  spec,
    input  logic [8:0]  fog,
    input  logic [8:0]  w,
    input  logic [1:0]  bounce,
    input  logic [1:0]  maxb,
    output logic [13:0] ir, ig, ib,       // Q.4
    output logic [8:0]  wn,
    output logic        more
);
    localparam int LAT = 16;

    // c0 -> c1
    logic signed [17:0] lit1;
    logic [7:0]         k1;
    logic               more1, occ1;
    logic [8:0]         w1;
    always_ff @(posedge clk) begin
        lit1  <= occ ? 18'sd0 : signed'({1'b0, diff});
        more1 <= (refl != 8'd0) && (bounce < maxb);
        k1    <= ((refl != 8'd0) && (bounce < maxb)) ? refl : 8'd0;
        occ1  <= occ;
        w1    <= w;
    end

    // c1 -> c4: (1 - ambient) lit, w (256 - k), w k;  c4 -> c5
    logic signed [35:0] il;
    logic signed [19:0] wk4, wkn4;
    rt_mul #(18, 18) m0 (.clk, .a (18'sd65536 - 18'(AMB)), .b (lit1), .p (il));
    rt_mul #(10, 10) m1 (.clk, .a (signed'({1'b0, w1})), .b (signed'(10'd256 - 10'(k1))), .p (wk4));
    rt_mul #(10, 10) m2 (.clk, .a (signed'({1'b0, w1})), .b (signed'({2'b00, k1})), .p (wkn4));
    logic       more4;
    logic [8:0] w4;
    rt_dly #(10, 3) d4 (.clk, .d ({more1, w1}), .q ({more4, w4}));
    logic signed [17:0] inten5;
    logic [8:0]         wn5;
    logic               more5;
    rt_dly #(10, 11) dwn (.clk, .d ({wn5, more5}), .q ({wn, more}));
    always_ff @(posedge clk) begin
        inten5 <= 18'(AMB) + 18'(il >>> 16);
        wn5    <= more4 ? 9'(wkn4 >>> 8) : w4;
        more5  <= more4 && (9'(wkn4 >>> 8) != 9'd0);
    end

    // c5 -> c8: base x I, spec x sp;  c8 -> c9
    logic [23:0] b5;
    logic [7:0]  spec5;
    logic [16:0] sp5;
    logic        occ8;
    rt_dly #(49, 5) d5 (.clk, .d ({br, bg, bb, spec, sp}), .q ({b5, spec5, sp5}));
    rt_dly #(1, 7)  d8 (.clk, .d (occ1), .q (occ8));
    logic signed [26:0] bi [3];
    logic signed [26:0] ss;
    rt_mul #(9, 18) m3 (.clk, .a (signed'({1'b0, b5[23:16]})), .b (inten5), .p (bi[0]));
    rt_mul #(9, 18) m4 (.clk, .a (signed'({1'b0, b5[15:8]})),  .b (inten5), .p (bi[1]));
    rt_mul #(9, 18) m5 (.clk, .a (signed'({1'b0, b5[7:0]})),   .b (inten5), .p (bi[2]));
    rt_mul #(9, 18) m6 (.clk, .a (signed'({1'b0, spec5})),     .b (signed'({1'b0, sp5})), .p (ss));
    logic signed [10:0] loc9 [3];
    always_ff @(posedge clk)
        for (int c = 0; c < 3; c++)
            loc9[c] <= 11'(bi[c] >>> 16) + (occ8 ? 11'sd0 : 11'(ss >>> 16));

    // c9 -> c12: (horizon - loc) x fog;  c12 -> c13
    logic [8:0] fog9;
    rt_dly #(9, 9) d9 (.clk, .d (fog), .q (fog9));
    function automatic logic signed [11:0] hz(input int c, input logic signed [10:0] l);
        return 12'(signed'({1'b0, SKY_HOR[23-8*c -: 8]})) - 12'(l);
    endfunction
    logic signed [21:0] fm [3];
    rt_mul #(12, 10) m7 (.clk, .a (hz(0, loc9[0])), .b (signed'({1'b0, fog9})), .p (fm[0]));
    rt_mul #(12, 10) m8 (.clk, .a (hz(1, loc9[1])), .b (signed'({1'b0, fog9})), .p (fm[1]));
    rt_mul #(12, 10) m9 (.clk, .a (hz(2, loc9[2])), .b (signed'({1'b0, fog9})), .p (fm[2]));
    logic signed [10:0] loc10 [3], loc11 [3], loc12 [3];
    always_ff @(posedge clk) begin
        loc10 <= loc9;
        loc11 <= loc10;
        loc12 <= loc11;
    end
    logic signed [11:0] loc13 [3];
    always_ff @(posedge clk)
        for (int c = 0; c < 3; c++) loc13[c] <= 12'(loc12[c]) + 12'(fm[c] >>> 8);

    // c13 -> c16: w (256 - k) loc >> 12
    logic signed [19:0] wk13;
    rt_dly #(20, 9) d13 (.clk, .d (wk4), .q (wk13));
    logic signed [31:0] ic [3];
    rt_mul #(20, 12) m10 (.clk, .a (wk13), .b (loc13[0]), .p (ic[0]));
    rt_mul #(20, 12) m11 (.clk, .a (wk13), .b (loc13[1]), .p (ic[1]));
    rt_mul #(20, 12) m12 (.clk, .a (wk13), .b (loc13[2]), .p (ic[2]));
    assign ir = 14'(ic[0] >>> 12);
    assign ig = 14'(ic[1] >>> 12);
    assign ib = 14'(ic[2] >>> 12);
endmodule
