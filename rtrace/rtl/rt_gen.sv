// GEN unit: the primary ray direction of pixel (x, y), as a unit vector. Latency LAT = 24.
//
//   v  = forward + px * right_step + py * up_step         (Q.24; px = 2x - (W-1), py = (H-1) - 2y)
//   q  = |v|^2                                            (Q.16, between 1 and 2 for a 60 degree view)
//   y0 = table[(q - 1) * 256]                             first guess of 1/sqrt(q)
//   y1 = y0 * (3 - q y0^2) / 2                            one Newton step: ~16 correct bits
//   d  = v * y1
// Bit for bit rt_model.primary().
module rt_gen import rt_pkg::*; #(
    parameter int W = 320,
    parameter int H = 240
)(
    input  logic       clk,
    input  logic [8:0] x,
    input  logic [7:0] y,
    input  frame_t     fr,
    output dir_t       dx, dy, dz
);
    localparam int LAT = 24;

    // c0 -> c1: pixel offsets in half pixels from the image centre
    logic signed [10:0] px, py;
    always_ff @(posedge clk) begin
        px <= 11'(signed'({2'b00, x, 1'b0})) - 11'(W - 1);
        py <= 11'(H - 1) - 11'(signed'({2'b00, y, 1'b0}));
    end

    // c1 -> c4: offset x step
    logic signed [28:0] mrx, mry, mrz, mux, muy, muz;
    rt_mul #(11, 18) m0 (.clk, .a (px), .b (fr.rx), .p (mrx));
    rt_mul #(11, 18) m1 (.clk, .a (px), .b (fr.ry), .p (mry));
    rt_mul #(11, 18) m2 (.clk, .a (px), .b (fr.rz), .p (mrz));
    rt_mul #(11, 18) m3 (.clk, .a (py), .b (fr.ux), .p (mux));
    rt_mul #(11, 18) m4 (.clk, .a (py), .b (fr.uy), .p (muy));
    rt_mul #(11, 18) m5 (.clk, .a (py), .b (fr.uz), .p (muz));

    // c4 -> c5: v (Q.24), kept as vs = v >> 8 (Q.16)
    logic signed [30:0] vx, vy, vz;
    always_ff @(posedge clk) begin
        vx <= 31'(signed'({fr.fx, 8'd0})) + 31'(mrx) + 31'(mux);
        vy <= 31'(signed'({fr.fy, 8'd0})) + 31'(mry) + 31'(muy);
        vz <= 31'(signed'({fr.fz, 8'd0})) + 31'(mrz) + 31'(muz);
    end
    wire signed [17:0] sx = 18'(vx >>> 8), sy = 18'(vy >>> 8), sz = 18'(vz >>> 8);

    // c5 -> c8: squares;  c8 -> c9: q
    logic signed [35:0] qx, qy, qz;
    rt_mul #(18, 18) m6 (.clk, .a (sx), .b (sx), .p (qx));
    rt_mul #(18, 18) m7 (.clk, .a (sy), .b (sy), .p (qy));
    rt_mul #(18, 18) m8 (.clk, .a (sz), .b (sz), .p (qz));
    logic [17:0] q9;
    always_ff @(posedge clk) q9 <= 18'((37'(qx) + 37'(qy) + 37'(qz)) >>> 16);

    // c9 -> c10: table index;  c10 -> c11: table (a 256 x 17 ROM in LUTs)
    logic [16:0] y0;
    logic [17:0] q10, q11;
    logic [7:0]  idx10;
    wire  signed [18:0] qi = signed'({1'b0, q9}) - 19'sd65536;
    always_ff @(posedge clk) begin
        idx10 <= (qi < 0) ? 8'd0 : (qi >= 19'sd65536) ? 8'd255 : 8'(qi >>> 8);
        q10   <= q9;
        y0    <= rt_rsq(idx10);
        q11   <= q10;
    end

    // c11 -> c14: e = y0^2;  c14 -> c17: h = q e;  c17 -> c18: 3 - h;  c18 -> c21: y1
    logic signed [35:0] e_p, h_p;
    logic signed [36:0] y1_p;
    logic signed [17:0] y0s;
    assign y0s = signed'({1'b0, y0});
    rt_mul #(18, 18) m9 (.clk, .a (y0s), .b (y0s), .p (e_p));
    logic [17:0] q13;
    rt_dly #(18, 3) dq (.clk, .d (q11), .q (q13));
    wire signed [17:0] e = 18'(e_p >>> 16);
    rt_mul #(18, 18) m10 (.clk, .a (signed'(q13)), .b (e), .p (h_p));
    logic signed [18:0] t3;
    always_ff @(posedge clk) t3 <= 19'sd196608 - 19'(h_p >>> 16);
    logic [16:0] y0_17;
    rt_dly #(17, 7) dy0 (.clk, .d (y0), .q (y0_17));
    rt_mul #(18, 19) m11 (.clk, .a (signed'({1'b0, y0_17})), .b (t3), .p (y1_p));
    wire signed [17:0] y1 = 18'(y1_p >>> 17);

    // c21 -> c24: d = vs * y1
    logic [53:0] s20;
    rt_dly #(54, 16) ds (.clk, .d ({sx, sy, sz}), .q (s20));
    logic signed [35:0] dxp, dyp, dzp;
    rt_mul #(18, 18) m12 (.clk, .a (signed'(s20[53:36])), .b (y1), .p (dxp));
    rt_mul #(18, 18) m13 (.clk, .a (signed'(s20[35:18])), .b (y1), .p (dyp));
    rt_mul #(18, 18) m14 (.clk, .a (signed'(s20[17:0])), .b (y1), .p (dzp));
    assign dx = 18'(dxp >>> 16);
    assign dy = 18'(dyp >>> 16);
    assign dz = 18'(dzp >>> 16);
endmodule
