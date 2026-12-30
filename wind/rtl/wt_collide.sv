// Collision of one cell per enabled clock (latency 20): the 9 incoming populations relax towards
// the incompressible equilibrium of the cell's density and momentum, then mass and momentum are
// made exact. Bit for bit wt_model.collide (numbers: D_i = 2^17 (f_i - w_i), 16-bit):
//
//   C1-C2   rho' = sum D_i, jx, jy                        C3      edge overrides, j to 18 bits
//   C4-C5   jx^2, jy^2, jx jy (3 DSPs)                    C6-C8   the (9 (c.j)^2 - 3 |j|^2)/2 terms
//   C9      T_i = rho' + 3 c_i.j + term, i = 3..8         C10-C12 Deq_i = round(w_i T_i) (6 DSPs)
//   C13-C16 D_i + round(omega (Deq_i - D_i)) (6 DSPs)     C17-C18 D1, D2 from the momentum
//   C19-C20 D0 from the mass; a solid cell stores zeros
//
// inl: momentum := (jin, 0) (inlet column, or every cell when restarting); outl: density := 1
// (outlet column, or restart). Either one also makes omega 1 (the cell becomes equilibrium).
module wt_collide #(parameter int TW = 1) (
    input  logic               clk,
    input  logic               ce,
    input  logic signed [15:0] fin [9],
    input  logic               solid,
    input  logic               inl,
    input  logic               outl,
    input  logic [15:0]        om,        // omega, Q.14
    input  logic signed [17:0] jin,
    input  logic [TW-1:0]      ti,
    output logic signed [15:0] dn [9],
    output logic               solid_o,
    output logic signed [17:0] jx_o,      // momentum (0 in a solid cell), for the picture
    output logic signed [17:0] jy_o,
    output logic [35:0]        usq_o,     // jx^2 + jy^2
    output logic [TW-1:0]      to
);
    localparam int LAT = 20;
    localparam logic signed [15:0] W_AX = 16'sd7282, W_DG = 16'sd1820;

    function automatic logic signed [15:0] sat16(input logic signed [23:0] v);
        if (v > 24'sd32767) return 16'sh7fff;
        if (v < -24'sd32768) return -16'sh8000;
        return v[15:0];
    endfunction
    function automatic logic signed [17:0] sat18(input logic signed [19:0] v);
        if (v > 20'sd131071) return 18'sh1ffff;
        if (v < -20'sd131072) return -18'sh20000;
        return v[17:0];
    endfunction

    // ---------------- C1, C2: moments
    logic signed [17:0] sa, sb, sc, xa, xb, ya, yb;
    logic signed [19:0] rho2;
    logic signed [19:0] jx2, jy2;
    always_ff @(posedge clk) if (ce) begin
        sa <= 18'(fin[0]) + 18'(fin[1]) + 18'(fin[2]);
        sb <= 18'(fin[3]) + 18'(fin[4]) + 18'(fin[5]);
        sc <= 18'(fin[6]) + 18'(fin[7]) + 18'(fin[8]);
        xa <= (18'(fin[1]) - 18'(fin[3])) + (18'(fin[5]) - 18'(fin[6]));
        xb <= 18'(fin[8]) - 18'(fin[7]);
        ya <= (18'(fin[4]) - 18'(fin[2])) + (18'(fin[7]) - 18'(fin[5]));
        yb <= 18'(fin[8]) - 18'(fin[6]);
        rho2 <= 20'(sa) + 20'(sb) + 20'(sc);
        jx2  <= 20'(xa) + 20'(xb);
        jy2  <= 20'(ya) + 20'(yb);
    end
    logic inl2, outl2, solid2;
    logic signed [17:0] jin2;
    wt_dly #(.WD (21), .N (2)) d_c2 (.clk, .ce, .d ({inl, outl, solid, jin}), .q ({inl2, outl2, solid2, jin2}));

    // ---------------- C3: edge overrides, saturation
    logic signed [19:0] rho3;
    logic signed [17:0] jx3, jy3;
    always_ff @(posedge clk) if (ce) begin
        rho3 <= outl2 ? 20'sd0 : rho2;
        jx3  <= sat18(inl2 ? 20'(jin2) : jx2);
        jy3  <= inl2 ? 18'sd0 : sat18(jy2);
    end

    // ---------------- C4, C5: squares (DSP: jx3/jy3 as A/B registers, M, P)
    logic signed [35:0] mxx, myy, mxy, ux2, uy2, uxy;
    always_ff @(posedge clk) if (ce) begin
        mxx <= jx3 * jx3;
        myy <= jy3 * jy3;
        mxy <= jx3 * jy3;
        ux2 <= mxx;
        uy2 <= myy;
        uxy <= mxy;
    end

    // ---------------- C6, C7, C8: second-order terms, rounded / 2^18
    logic signed [41:0] x6, x3, y6, y3, xy18, tA, tB, tP, tM;
    logic signed [35:0] usq6;
    logic signed [23:0] qA, qB, qP, qM;
    always_ff @(posedge clk) if (ce) begin
        x6   <= 42'(ux2) * 6;
        x3   <= 42'(ux2) * 3;
        y6   <= 42'(uy2) * 6;
        y3   <= 42'(uy2) * 3;
        xy18 <= 42'(uxy) * 18;
        usq6 <= ux2 + uy2;
        tA <= x6 - y3;
        tB <= y6 - x3;
        tP <= x6 + y6 + xy18;
        tM <= x6 + y6 - xy18;
        qA <= 24'((tA + 42'sd131072) >>> 18);
        qB <= 24'((tB + 42'sd131072) >>> 18);
        qP <= 24'((tP + 42'sd131072) >>> 18);
        qM <= 24'((tM + 42'sd131072) >>> 18);
    end
    logic signed [17:0] jx7, jy7;
    logic signed [19:0] rho8;
    logic signed [21:0] j3x, j3y, j3p, j3m;
    wt_dly #(.WD (36), .N (4)) d_j7 (.clk, .ce, .d ({jx3, jy3}), .q ({jx7, jy7}));
    wt_dly #(.WD (20), .N (5)) d_r8 (.clk, .ce, .d (rho3), .q (rho8));
    always_ff @(posedge clk) if (ce) begin
        j3x <= 22'(jx7) * 3;
        j3y <= 22'(jy7) * 3;
        j3p <= (22'(jx7) + 22'(jy7)) * 3;
        j3m <= (22'(jx7) - 22'(jy7)) * 3;
    end

    // ---------------- C9: T_i (equilibrium / w_i), directions 3..8
    logic signed [23:0] T [3:8];
    always_ff @(posedge clk) if (ce) begin
        T[3] <= 24'(rho8) - 24'(j3x) + qA;
        T[4] <= 24'(rho8) + 24'(j3y) + qB;
        T[5] <= 24'(rho8) + 24'(j3m) + qM;
        T[6] <= 24'(rho8) - 24'(j3p) + qP;
        T[7] <= 24'(rho8) - 24'(j3m) + qM;
        T[8] <= 24'(rho8) + 24'(j3p) + qP;
    end

    // ---------------- C10..C16: Deq, relaxation
    logic signed [15:0] fin12 [9];
    logic signed [15:0] fin15 [9];
    logic [15:0]        om13;
    for (genvar i = 0; i < 9; i++) begin : g_fd
        wt_dly #(.WD (16), .N (12)) d_f12 (.clk, .ce, .d (fin[i]), .q (fin12[i]));
        wt_dly #(.WD (16), .N (3))  d_f15 (.clk, .ce, .d (fin12[i]), .q (fin15[i]));
    end
    wt_dly #(.WD (16), .N (13)) d_om (.clk, .ce, .d (om), .q (om13));
    logic signed [15:0] dn16 [3:8];
    for (genvar i = 3; i <= 8; i++) begin : g_rel
        logic signed [39:0] mw, pw;
        logic signed [23:0] deq;
        logic signed [24:0] diff;
        logic signed [41:0] mo, po;
        always_ff @(posedge clk) if (ce) begin
            mw   <= T[i] * ((i < 5) ? W_AX : W_DG);                      // C10
            pw   <= mw;                                                   // C11
            deq  <= 24'((pw + 40'sd32768) >>> 16);                        // C12
            diff <= 25'(deq) - 25'(fin12[i]);                             // C13
            mo   <= diff * $signed({1'b0, om13});                         // C14
            po   <= mo;                                                   // C15
            dn16[i] <= sat16(24'(fin15[i]) + 24'((po + 42'sd8192) >>> 14)); // C16
        end
    end

    // ---------------- C17..C20: exact momentum, then exact mass
    logic signed [17:0] jx16, jy16;
    logic signed [19:0] rho19;
    wt_dly #(.WD (36), .N (9))  d_j16 (.clk, .ce, .d ({jx7, jy7}), .q ({jx16, jy16}));
    wt_dly #(.WD (20), .N (11)) d_r19 (.clk, .ce, .d (rho8), .q (rho19));
    logic signed [19:0] p1, p2, q1, q2;
    logic signed [17:0] s34, s56, s78;
    logic signed [15:0] dn17 [3:8];
    logic signed [15:0] dn18 [3:8];
    logic signed [15:0] dn1, dn2;
    logic signed [19:0] s38;
    logic signed [21:0] tsum;
    logic signed [15:0] dn19 [1:8];
    always_ff @(posedge clk) if (ce) begin
        p1  <= 20'(jx16) + 20'(dn16[3]) - 20'(dn16[5]);                  // C17
        p2  <= 20'(dn16[6]) + 20'(dn16[7]) - 20'(dn16[8]);
        q1  <= -20'(jy16) + 20'(dn16[4]) - 20'(dn16[5]);
        q2  <= -20'(dn16[6]) + 20'(dn16[7]) + 20'(dn16[8]);
        s34 <= 18'(dn16[3]) + 18'(dn16[4]);
        s56 <= 18'(dn16[5]) + 18'(dn16[6]);
        s78 <= 18'(dn16[7]) + 18'(dn16[8]);
        for (int i = 3; i <= 8; i++) dn17[i] <= dn16[i];
        dn1 <= sat16(24'(p1) + 24'(p2));                                  // C18
        dn2 <= sat16(24'(q1) + 24'(q2));
        s38 <= 20'(s34) + 20'(s56) + 20'(s78);
        for (int i = 3; i <= 8; i++) dn18[i] <= dn17[i];
        tsum <= 22'(dn1) + 22'(dn2) + 22'(s38);                           // C19
        dn19[1] <= dn1;
        dn19[2] <= dn2;
        for (int i = 3; i <= 8; i++) dn19[i] <= dn18[i];
    end
    logic solid19;
    wt_dly #(.WD (1), .N (17)) d_s19 (.clk, .ce, .d (solid2), .q (solid19));
    always_ff @(posedge clk) if (ce) begin                                // C20
        dn[0] <= solid19 ? 16'sd0 : sat16(24'(rho19) - 24'(tsum));
        for (int i = 1; i <= 8; i++) dn[i] <= solid19 ? 16'sd0 : dn19[i];
    end

    // ---------------- picture data, tag
    logic signed [17:0] jxo, jyo;
    logic [35:0]        usqo;
    logic               solido;
    wt_dly #(.WD (36), .N (13)) d_jo (.clk, .ce, .d ({jx7, jy7}), .q ({jxo, jyo}));      // C7 -> C20
    wt_dly #(.WD (36), .N (14)) d_uo (.clk, .ce, .d (usq6), .q (usqo));                  // C6 -> C20
    wt_dly #(.WD (1),  .N (18)) d_so (.clk, .ce, .d (solid2), .q (solido));              // C2 -> C20
    assign solid_o = solido;
    assign jx_o    = solido ? 18'sd0 : jxo;
    assign jy_o    = solido ? 18'sd0 : jyo;
    assign usq_o   = solido ? 36'd0 : usqo;
    wt_dly #(.WD (TW), .N (LAT)) d_tag (.clk, .ce, .d (ti), .q (to));
endmodule
