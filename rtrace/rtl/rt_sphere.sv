// Ray-sphere test: distance t to the nearest intersection beyond EPS_T, or TMAX for a miss.
// Latency LAT = 35. One test per clock, every clock. Bit for bit rt_model.sphere_t().
//
//   oc = o - c                      centre to origin
//   b  = oc . d                     (d is a unit vector) where the ray passes closest to c
//   h  = oc - b d                   centre to that closest point; |h| >= 16 m: miss
//   disc = r^2 - |h|^2              (half chord)^2; < 0: miss
//   s  = sqrt(disc)                 16-stage bit-serial square root, one bit per clock
//   t  = -b - s, or -b + s if the first is behind the origin (the origin is inside: `ins`
//        tells the shader to turn the normal towards the centre)
module rt_sphere import rt_pkg::*; (
    input  logic        clk,
    input  pos_t        ox, oy, oz,
    input  dir_t        dx, dy, dz,
    input  pos_t        cx, cy, cz,
    input  logic [20:0] r2,
    output logic [23:0] t,
    output logic        ins                // t is the far root: the ray starts inside the sphere
);
    localparam int LAT = 35;

    // c0 -> c1
    logic signed [24:0] ocx, ocy, ocz;
    logic [53:0] d1;
    logic [20:0] r2_1;
    always_ff @(posedge clk) begin
        ocx <= 25'(ox) - 25'(cx);
        ocy <= 25'(oy) - 25'(cy);
        ocz <= 25'(oz) - 25'(cz);
        d1  <= {dx, dy, dz};
        r2_1 <= r2;
    end
    wire signed [17:0] d1x = d1[53:36], d1y = d1[35:18], d1z = d1[17:0];

    // c1 -> c4: oc * d;  c4 -> c5 -> c6: b = sum >> 16
    logic signed [42:0] px, py, pz;
    rt_mul #(25, 18) m0 (.clk, .a (ocx), .b (d1x), .p (px));
    rt_mul #(25, 18) m1 (.clk, .a (ocy), .b (d1y), .p (py));
    rt_mul #(25, 18) m2 (.clk, .a (ocz), .b (d1z), .p (pz));
    logic signed [44:0] s01;
    logic signed [42:0] pz5;
    logic signed [22:0] b6;
    always_ff @(posedge clk) begin
        s01 <= 45'(px) + 45'(py);
        pz5 <= pz;
        b6  <= 23'((s01 + 45'(pz5)) >>> 16);
    end

    // c6 -> c9: b * d
    logic [53:0] d6;
    rt_dly #(54, 5) dd (.clk, .d (d1), .q (d6));
    logic signed [40:0] bx, by, bz;
    rt_mul #(23, 18) m3 (.clk, .a (b6), .b (signed'(d6[53:36])), .p (bx));
    rt_mul #(23, 18) m4 (.clk, .a (b6), .b (signed'(d6[35:18])), .p (by));
    rt_mul #(23, 18) m5 (.clk, .a (b6), .b (signed'(d6[17:0])), .p (bz));

    // c9 -> c10: h = oc - b d
    logic [74:0] oc9;
    rt_dly #(75, 8) doc (.clk, .d ({ocx, ocy, ocz}), .q (oc9));
    logic signed [25:0] hx, hy, hz;
    always_ff @(posedge clk) begin
        hx <= 26'(signed'(oc9[74:50])) - 26'(bx >>> 16);
        hy <= 26'(signed'(oc9[49:25])) - 26'(by >>> 16);
        hz <= 26'(signed'(oc9[24:0]))  - 26'(bz >>> 16);
    end

    // c10 -> c11: |h| >= 16 m in any axis is a miss; the others are squared as is
    function automatic logic big(input logic signed [25:0] v);
        return (v >= 26'sd65536) || (v <= -26'sd65536);
    endfunction
    logic far11;
    logic signed [16:0] hsx, hsy, hsz;
    always_ff @(posedge clk) begin
        far11 <= big(hx) || big(hy) || big(hz);
        hsx   <= big(hx) ? 17'sd0 : 17'(hx);
        hsy   <= big(hy) ? 17'sd0 : 17'(hy);
        hsz   <= big(hz) ? 17'sd0 : 17'(hz);
    end

    // c11 -> c14: h^2;  c14 -> c15 -> c16: |h|^2 >> 12;  c16 -> c17: disc
    logic signed [33:0] qx, qy, qz;
    rt_mul #(17, 17) m6 (.clk, .a (hsx), .b (hsx), .p (qx));
    rt_mul #(17, 17) m7 (.clk, .a (hsy), .b (hsy), .p (qy));
    rt_mul #(17, 17) m8 (.clk, .a (hsz), .b (hsz), .p (qz));
    logic [34:0] q01;
    logic [33:0] qz15;
    logic [23:0] hh16;
    always_ff @(posedge clk) begin
        q01  <= 35'(unsigned'(qx)) + 35'(unsigned'(qy));
        qz15 <= qz;
        hh16 <= 24'((q01 + 35'(qz15)) >> 12);
    end
    logic [20:0] r2_16;
    logic        far16;
    rt_dly #(21, 15) dr2 (.clk, .d (r2_1), .q (r2_16));
    rt_dly #(1, 5)   dfar (.clk, .d (far11), .q (far16));
    logic        miss17;
    logic [31:0] arg17;
    wire  signed [24:0] disc = 25'(r2_16) - 25'(hh16);
    always_ff @(posedge clk) begin
        miss17 <= (disc < 0) || far16;
        arg17  <= (disc < 0) ? 32'd0 : {disc[19:0], 12'd0};
    end

    // c17 -> c33: s = sqrt(disc << 12)
    logic [15:0] s33;
    rt_isqrt #(16) sq (.clk, .x (arg17), .r (s33));
    logic signed [22:0] b33;
    logic               miss33;
    rt_dly #(23, 27) db (.clk, .d (b6), .q (b33));
    rt_dly #(1, 16)  dm (.clk, .d (miss17), .q (miss33));

    // c33 -> c34: the two roots;  c34 -> c35: pick
    logic signed [24:0] t0, t1;
    logic               miss34;
    always_ff @(posedge clk) begin
        t0     <= -25'(b33) - 25'(s33);
        t1     <= -25'(b33) + 25'(s33);
        miss34 <= miss33;
    end
    always_ff @(posedge clk) begin
        ins <= 1'b0;
        if (miss34)                  t <= 24'(TMAX);
        else if (t0 > 25'(EPS_T))    t <= (t0 > 25'(TMAX)) ? 24'(TMAX) : 24'(t0);
        else if (t1 > 25'(EPS_T))    begin
            t      <= (t1 > 25'(TMAX)) ? 24'(TMAX) : 24'(t1);
            ins <= (t1 < 25'(TMAX));
        end
        else                         t <= 24'(TMAX);
    end
endmodule
