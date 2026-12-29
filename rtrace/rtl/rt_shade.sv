// SHADE unit: everything about the nearest hit, and the sky for a ray that hit nothing.
// Latency LAT = 40. Bit for bit rt_model.shade() and rt_model.sky().
//
//   p   = o + t d                     hit point
//   n   = (p - c) / r  or (0, 1, 0)   unit normal (sphere / floor); seen from inside the
//                                     sphere: (p - c) / -r, towards the centre
//   diff = max(n.L, 0)                how directly the sun shines on it
//   r   = d - 2 (d.n) n               mirror direction (then one Newton step back to unit length)
//   sp  = clamp(r.L, 0, 1)^32         highlight (5 squarings)
//   base colour: the sphere's, or the floor's 1 m checker fading to grey by 64 m
//   o2  = p + n / 64                  next rays start just off the surface
//   sky = horizon..zenith by d.y, or the sun disc; skyinc = w * sky (the pixel's share)
module rt_shade import rt_pkg::*; (
    input  logic        clk,
    input  frame_t      fr,
    input  pos_t        ox, oy, oz,
    input  dir_t        dx, dy, dz,
    input  logic [23:0] t,
    input  logic [3:0]  bid,
    input  logic        ins,               // the sphere is seen from inside: negate 1/r
    input  sph_t        s,                 // sphere bid - 2 (anything for the floor)
    input  logic [8:0]  w,
    output pos_t        o2x, o2y, o2z,
    output dir_t        rx, ry, rz,
    output logic [16:0] diff,
    output logic [16:0] sp,
    output logic [7:0]  br, bg, bb,
    output logic [7:0]  refl,
    output logic [7:0]  spec,
    output logic [8:0]  fog,
    output logic [13:0] kr, kg, kb         // sky share, Q.4
);
    localparam int LAT = 40;

    // ---- c0 -> c1
    pos_t        o1x, o1y, o1z;
    dir_t        d1x, d1y, d1z;
    logic [23:0] t1;
    logic        sph1, in1;
    sph_t        s1;
    logic [8:0]  w1;
    always_ff @(posedge clk) begin
        o1x <= ox; o1y <= oy; o1z <= oz;
        d1x <= dx; d1y <= dy; d1z <= dz;
        t1  <= t;
        sph1 <= bid >= 4'd2;
        in1  <= ins;
        s1  <= s;
        w1  <= w;
    end

    // ---- hit point: c1 -> c4 -> c5
    logic signed [42:0] tdx, tdy, tdz;
    wire  signed [24:0] ts1 = signed'({1'b0, t1});
    rt_mul #(25, 18) m0 (.clk, .a (ts1), .b (d1x), .p (tdx));
    rt_mul #(25, 18) m1 (.clk, .a (ts1), .b (d1y), .p (tdy));
    rt_mul #(25, 18) m2 (.clk, .a (ts1), .b (d1z), .p (tdz));
    logic [71:0] o4;
    rt_dly #(72, 3) do4 (.clk, .d ({o1x, o1y, o1z}), .q (o4));
    pos_t px, py, pz;
    always_ff @(posedge clk) begin
        px <= signed'(o4[71:48]) + 24'(tdx >>> 16);
        py <= signed'(o4[47:24]) + 24'(tdy >>> 16);
        pz <= signed'(o4[23:0])  + 24'(tdz >>> 16);
    end

    // ---- normal: c5 -> c6 (p - c), c6 -> c9 (x 1/r), c9 -> c10
    logic [71:0] c5;
    logic [17:0] ir5;
    logic        sph5, in5;
    rt_dly #(1, 4)  din5 (.clk, .d (in1), .q (in5));
    rt_dly #(72, 4) dc5 (.clk, .d ({s1.cx, s1.cy, s1.cz}), .q (c5));
    rt_dly #(18, 4) dir5 (.clk, .d (s1.ir), .q (ir5));
    rt_dly #(1, 4)  ds5 (.clk, .d (sph1), .q (sph5));
    logic signed [19:0] relx, rely, relz;
    logic signed [18:0] ir6;
    logic               sph6;
    always_ff @(posedge clk) begin
        relx <= 20'(px - signed'(c5[71:48]));
        rely <= 20'(py - signed'(c5[47:24]));
        relz <= 20'(pz - signed'(c5[23:0]));
        ir6  <= in5 ? -signed'({1'b0, ir5}) : signed'({1'b0, ir5});
        sph6 <= sph5;
    end
    logic signed [38:0] nxp, nyp, nzp;
    rt_mul #(20, 19) m3 (.clk, .a (relx), .b (ir6), .p (nxp));
    rt_mul #(20, 19) m4 (.clk, .a (rely), .b (ir6), .p (nyp));
    rt_mul #(20, 19) m5 (.clk, .a (relz), .b (ir6), .p (nzp));
    logic sph9;
    rt_dly #(1, 3) ds9 (.clk, .d (sph6), .q (sph9));
    dir_t nx, ny, nz;
    always_ff @(posedge clk) begin
        nx <= sph9 ? 18'(nxp >>> 12) : 18'sd0;
        ny <= sph9 ? 18'(nyp >>> 12) : 18'sd65536;
        nz <= sph9 ? 18'(nzp >>> 12) : 18'sd0;
    end

    // ---- n.L and d.n: c10 -> c13, c13 -> c14 -> c15
    logic [53:0] d10;
    rt_dly #(54, 9) dd10 (.clk, .d ({d1x, d1y, d1z}), .q (d10));
    logic signed [35:0] nlx, nly, nlz, dnx, dny, dnz;
    rt_mul #(18, 18) m6  (.clk, .a (nx), .b (fr.lx), .p (nlx));
    rt_mul #(18, 18) m7  (.clk, .a (ny), .b (fr.ly), .p (nly));
    rt_mul #(18, 18) m8  (.clk, .a (nz), .b (fr.lz), .p (nlz));
    rt_mul #(18, 18) m9  (.clk, .a (signed'(d10[53:36])), .b (nx), .p (dnx));
    rt_mul #(18, 18) m10 (.clk, .a (signed'(d10[35:18])), .b (ny), .p (dny));
    rt_mul #(18, 18) m11 (.clk, .a (signed'(d10[17:0])),  .b (nz), .p (dnz));
    logic signed [37:0] nl01, dn01;
    logic signed [35:0] nlz14, dnz14;
    logic [16:0]        diff15;
    logic signed [17:0] dn15;
    always_ff @(posedge clk) begin
        nl01  <= 38'(nlx) + 38'(nly);
        dn01  <= 38'(dnx) + 38'(dny);
        nlz14 <= nlz;
        dnz14 <= dnz;
    end
    wire signed [37:0] nls = (nl01 + 38'(nlz14)) >>> 16;
    always_ff @(posedge clk) begin
        diff15 <= (nls < 0) ? 17'd0 : 17'(nls);
        dn15   <= 18'((dn01 + 38'(dnz14)) >>> 16);
    end

    // ---- mirror direction: c15 -> c18, c18 -> c19
    logic [53:0] n15;
    rt_dly #(54, 5) dn15d (.clk, .d ({nx, ny, nz}), .q (n15));
    logic signed [35:0] qx, qy, qz;
    rt_mul #(18, 18) m12 (.clk, .a (dn15), .b (signed'(n15[53:36])), .p (qx));
    rt_mul #(18, 18) m13 (.clk, .a (dn15), .b (signed'(n15[35:18])), .p (qy));
    rt_mul #(18, 18) m14 (.clk, .a (dn15), .b (signed'(n15[17:0])),  .p (qz));
    logic [53:0] d18;
    rt_dly #(54, 8) dd18 (.clk, .d (d10), .q (d18));
    dir_t r19x, r19y, r19z;
    always_ff @(posedge clk) begin
        r19x <= signed'(d18[53:36]) - 18'(qx >>> 15);
        r19y <= signed'(d18[35:18]) - 18'(qy >>> 15);
        r19z <= signed'(d18[17:0])  - 18'(qz >>> 15);
    end

    // ---- mirror direction back to unit length: c19 -> c22 (r^2), c22 -> c23 -> c24 (|r|^2),
    //      c24 -> c25 (3 - |r|^2), c25 -> c28 (r (3 - |r|^2) / 2: one Newton step from 1)
    logic signed [35:0] rqx, rqy, rqz;
    rt_mul #(18, 18) m18 (.clk, .a (r19x), .b (r19x), .p (rqx));
    rt_mul #(18, 18) m19 (.clk, .a (r19y), .b (r19y), .p (rqy));
    rt_mul #(18, 18) m20 (.clk, .a (r19z), .b (r19z), .p (rqz));
    logic [36:0]        rq01;
    logic [35:0]        rqz23;
    logic [20:0]        rq24;
    logic signed [21:0] g25;
    always_ff @(posedge clk) begin
        rq01  <= 37'(unsigned'(rqx)) + 37'(unsigned'(rqy));
        rqz23 <= rqz;
        rq24  <= 21'((rq01 + 37'(rqz23)) >> 16);
        g25   <= 22'sd196608 - 22'(signed'({1'b0, rq24}));
    end
    logic [53:0] r25;
    rt_dly #(54, 6) dr25 (.clk, .d ({r19x, r19y, r19z}), .q (r25));
    logic signed [39:0] rnx, rny, rnz;
    rt_mul #(18, 22) m21 (.clk, .a (signed'(r25[53:36])), .b (g25), .p (rnx));
    rt_mul #(18, 22) m22 (.clk, .a (signed'(r25[35:18])), .b (g25), .p (rny));
    rt_mul #(18, 22) m23 (.clk, .a (signed'(r25[17:0])),  .b (g25), .p (rnz));
    wire dir_t r28x = 18'(rnx >>> 17), r28y = 18'(rny >>> 17), r28z = 18'(rnz >>> 17);

    // ---- highlight: c19 -> c22 (r.L), c22 -> c23 -> c24, then 5 squarings c24 -> c39, c39 -> c40
    logic signed [35:0] rlx, rly, rlz;
    rt_mul #(18, 18) m15 (.clk, .a (r19x), .b (fr.lx), .p (rlx));
    rt_mul #(18, 18) m16 (.clk, .a (r19y), .b (fr.ly), .p (rly));
    rt_mul #(18, 18) m17 (.clk, .a (r19z), .b (fr.lz), .p (rlz));
    logic signed [37:0] rl01;
    logic signed [35:0] rlz23;
    logic signed [17:0] sr24;
    always_ff @(posedge clk) begin
        rl01  <= 38'(rlx) + 38'(rly);
        rlz23 <= rlz;
    end
    wire signed [37:0] rls = (rl01 + 38'(rlz23)) >>> 16;
    always_ff @(posedge clk) sr24 <= (rls < 0) ? 18'sd0 : (rls > 38'sd65536) ? 18'sd65536 : 18'(rls);
    logic signed [17:0] sq [6];
    assign sq[0] = sr24;
    generate
        for (genvar i = 0; i < 5; i++) begin : g_sq
            logic signed [35:0] pp;
            rt_mul #(18, 18) m (.clk, .a (sq[i]), .b (sq[i]), .p (pp));
            assign sq[i+1] = 18'(pp >>> 16);
        end
    endgenerate
    always_ff @(posedge clk) sp <= 17'(sq[5]);

    // ---- next ray origin: c10 -> c11
    logic [71:0] p10;
    rt_dly #(72, 5) dp10 (.clk, .d ({px, py, pz}), .q (p10));
    pos_t o11x, o11y, o11z;
    always_ff @(posedge clk) begin
        o11x <= signed'(p10[71:48]) + 24'(signed'(nx) >>> 10);
        o11y <= signed'(p10[47:24]) + 24'(signed'(ny) >>> 10);
        o11z <= signed'(p10[23:0])  + 24'(signed'(nz) >>> 10);
    end

    // ---- base colour, reflectivity, specular, fog: c5 -> c6 -> c7 -> c8
    logic [23:0] t5;
    rt_dly #(24, 4) dt5 (.clk, .d (t1), .q (t5));
    logic       chk6;
    logic [8:0] fw6;
    always_ff @(posedge clk) begin
        chk6 <= px[12] ^ pz[12];
        fw6  <= (t5[23:10] >= 14'd256) ? 9'd0 : 9'(9'd256 - 9'(t5[23:10]));
    end
    function automatic logic signed [8:0] avg(input logic [7:0] a, input logic [7:0] b);
        return 9'((10'(a) + 10'(b)) >> 1);
    endfunction
    function automatic logic signed [8:0] hd(input logic [7:0] a, input logic [7:0] b);
        return 9'((10'(signed'({2'b00, b})) - 10'(signed'({2'b00, a}))) >>> 1);
    endfunction
    logic signed [17:0] off7 [3];
    logic signed [17:0] hdx [3];
    logic               chk7;
    wire  signed [17:0] fwx = signed'({9'd0, fw6});
    always_comb
        for (int c = 0; c < 3; c++) hdx[c] = 18'(hd(fr.pc0[23-8*c -: 8], fr.pc1[23-8*c -: 8]));
    always_ff @(posedge clk) begin
        for (int c = 0; c < 3; c++) off7[c] <= (hdx[c] * fwx) >>> 8;
        chk7 <= chk6;
    end
    logic [7:0] fl8 [3];
    always_ff @(posedge clk)
        for (int c = 0; c < 3; c++)
            fl8[c] <= 8'(chk7 ? (18'(avg(fr.pc0[23-8*c -: 8], fr.pc1[23-8*c -: 8])) + off7[c])
                              : (18'(avg(fr.pc0[23-8*c -: 8], fr.pc1[23-8*c -: 8])) - off7[c]));
    logic [23:0] col8;
    logic        sph8;
    rt_dly #(24, 7) dcol (.clk, .d (s1.col), .q (col8));
    rt_dly #(1, 7)  ds8 (.clk, .d (sph1), .q (sph8));
    logic [23:0] base9;
    always_ff @(posedge clk) base9 <= sph8 ? col8 : {fl8[0], fl8[1], fl8[2]};

    logic [7:0] refl2, spec2;
    logic [8:0] fog2;
    wire  signed [24:0] tf = signed'({1'b0, t1}) - 25'(FOG_T0);
    always_ff @(posedge clk) begin
        refl2 <= sph1 ? s1.refl : fr.prefl;
        spec2 <= sph1 ? s1.spec : 8'd0;
        fog2  <= (sph1 || tf < 0) ? 9'd0 : ((tf >>> 10) >= 25'sd256) ? 9'd256 : 9'(tf >>> 10);
    end

    // ---- sky: c1 -> c4 (gradient, d.L), c4 -> c5 -> c6 -> c7 (colour), c7 -> c10 (x w), c10 -> c11
    wire [16:0] up = (d1y < 0) ? 17'd0 : 17'(d1y);
    function automatic logic signed [8:0] zh(input int c);
        return 9'(signed'({1'b0, SKY_ZEN[23-8*c -: 8]}) - signed'({1'b0, SKY_HOR[23-8*c -: 8]}));
    endfunction
    logic signed [26:0] gz [3];
    rt_mul #(9, 18) mg0 (.clk, .a (zh(0)), .b (signed'({1'b0, up})), .p (gz[0]));
    rt_mul #(9, 18) mg1 (.clk, .a (zh(1)), .b (signed'({1'b0, up})), .p (gz[1]));
    rt_mul #(9, 18) mg2 (.clk, .a (zh(2)), .b (signed'({1'b0, up})), .p (gz[2]));
    logic signed [35:0] lx_, ly_, lz_;
    rt_mul #(18, 18) ml0 (.clk, .a (d1x), .b (fr.lx), .p (lx_));
    rt_mul #(18, 18) ml1 (.clk, .a (d1y), .b (fr.ly), .p (ly_));
    rt_mul #(18, 18) ml2 (.clk, .a (d1z), .b (fr.lz), .p (lz_));
    logic [7:0]         sky5 [3];
    logic signed [37:0] l01;
    logic signed [35:0] lz5;
    always_ff @(posedge clk) begin
        for (int c = 0; c < 3; c++) sky5[c] <= 8'(9'(SKY_HOR[23-8*c -: 8]) + 9'(gz[c] >>> 16));
        l01 <= 38'(lx_) + 38'(ly_);
        lz5 <= lz_;
    end
    logic [7:0] sky6 [3];
    logic       sun6;
    always_ff @(posedge clk) begin
        sky6 <= sky5;
        sun6 <= ((l01 + 38'(lz5)) >>> 16) >= 38'(SUN_COS);
    end
    logic [7:0] sky7 [3];
    always_ff @(posedge clk)
        for (int c = 0; c < 3; c++) sky7[c] <= sun6 ? SUN_C[23-8*c -: 8] : sky6[c];
    logic [8:0] w7;
    rt_dly #(9, 6) dw7 (.clk, .d (w1), .q (w7));
    logic signed [18:0] ks [3];
    rt_mul #(10, 9) mk0 (.clk, .a (signed'({1'b0, w7})), .b (signed'({1'b0, sky7[0]})), .p (ks[0]));
    rt_mul #(10, 9) mk1 (.clk, .a (signed'({1'b0, w7})), .b (signed'({1'b0, sky7[1]})), .p (ks[1]));
    rt_mul #(10, 9) mk2 (.clk, .a (signed'({1'b0, w7})), .b (signed'({1'b0, sky7[2]})), .p (ks[2]));
    logic [41:0] k11;
    always_ff @(posedge clk) k11 <= {14'(ks[0] >>> 4), 14'(ks[1] >>> 4), 14'(ks[2] >>> 4)};

    // ---- line everything up at c40
    rt_dly #(72, 29) a0 (.clk, .d ({o11x, o11y, o11z}), .q ({o2x, o2y, o2z}));
    rt_dly #(54, 12) a1 (.clk, .d ({r28x, r28y, r28z}), .q ({rx, ry, rz}));
    rt_dly #(17, 25) a2 (.clk, .d (diff15), .q (diff));
    rt_dly #(24, 31) a3 (.clk, .d (base9), .q ({br, bg, bb}));
    rt_dly #(25, 38) a4 (.clk, .d ({refl2, spec2, fog2}), .q ({refl, spec, fog}));
    rt_dly #(42, 29) a5 (.clk, .d (k11), .q ({kr, kg, kb}));
endmodule
