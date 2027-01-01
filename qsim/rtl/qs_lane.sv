// What one lane works out from an amplitude it writes (qs_model.QSim._after_write, hue_level):
//   p     = re^2 + im^2                                (latency 3; two DSP48s)
//   d     = the display byte {hue, level}              (latency 3)
//   mag   = |re| | |im|  (for the pass's biggest component: OR over lanes and clocks; latency 1)
// hue: the phase in 16ths of a turn: (re, im) turned by quarter turns into x, y >= 0 (quadrant q),
// then the octant and two slope tests (tan 11.25 = 51/256, tan 33.75 = 171/256) pick 0..4;
// hue = 4q + that, mod 16. level: m = max + min/4 + min/8 ~ |a|; level = 2 log2(m) (half octaves:
// the leading one's position and the bit after it) - 15, 0..15 (0 when m = 0).
module qs_lane import qs_pkg::*; (
    input  logic                 clk,
    input  logic signed [W-1:0]  re, im,
    output logic [PW-1:0]        p,
    output logic [7:0]           d,
    output logic [W-1:0]         mag
);
    // ---- p ----
    logic signed [W-1:0] rr, ii;
    logic [PW-2:0]       m1, m2;
    always_ff @(posedge clk) begin
        rr <= re; ii <= im;
        m1 <= (PW-1)'(rr * rr);
        m2 <= (PW-1)'(ii * ii);
        p  <= PW'(m1) + PW'(m2);
    end
    // ---- magnitude bits ----
    always_ff @(posedge clk) mag <= W'(re[W-1] ? -19'(re) : 19'(re)) | W'(im[W-1] ? -19'(im) : 19'(im));

    // ---- hue and level ----
    logic [1:0]  q1;
    logic [18:0] x1, y1;
    always_ff @(posedge clk) begin
        automatic logic signed [18:0] r = 19'(re), i = 19'(im);
        if (!re[W-1] && !im[W-1])     begin q1 <= 2'd0; x1 <= r;  y1 <= i;  end
        else if (re[W-1] && !im[W-1]) begin q1 <= 2'd1; x1 <= i;  y1 <= -r; end
        else if (re[W-1])             begin q1 <= 2'd2; x1 <= -r; y1 <= -i; end
        else                          begin q1 <= 2'd3; x1 <= -i; y1 <= r;  end
    end
    // the slope products are registered here and compared in the next stage (a multiply and a
    // 28-bit compare in one clock missed 100 MHz in Vivado)
    logic [1:0]  q2;
    logic        yle;
    logic [18:0] lo2;
    logic [27:0] h51, h171;
    logic [19:0] m;
    always_ff @(posedge clk) begin
        automatic logic        le = y1 <= x1;
        automatic logic [18:0] hi = le ? x1 : y1;
        automatic logic [18:0] lo = le ? y1 : x1;
        q2   <= q1;
        yle  <= le;
        lo2  <= lo;
        h51  <= 28'(hi) * 28'd51;
        h171 <= 28'(hi) * 28'd171;
        m    <= 20'(hi) + 20'(lo >> 2) + 20'(lo >> 3);
    end
    always_ff @(posedge clk) begin
        automatic logic       k1 = {lo2, 8'd0} > h51;
        automatic logic       k2 = {lo2, 8'd0} > h171;
        automatic logic [2:0] sub = 3'(k1) + 3'(k2);
        automatic logic [2:0] idx = yle ? sub : 3'd4 - sub;
        automatic logic [4:0] L = '0;
        automatic logic       f;
        automatic int         v;
        for (int b = 1; b < 20; b++) if (m[b]) L = 5'(b);
        f = (L != 0) ? m[L - 1] : 1'b0;
        v = 2 * int'(L) + int'(f) - 15;
        d[7:4] <= 4'({q2, 2'b00} + 4'(idx));
        d[3:0] <= (m == '0 || v < 0) ? 4'd0 : (v > 15) ? 4'd15 : 4'(v);
    end
endmodule
