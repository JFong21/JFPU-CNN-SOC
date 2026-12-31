// dn_pe (dna/rtl/dn_pe.sv, guide 83): a chain of R processing elements of the DNA engine's
// systolic array against a shadow chain that computes the textbook Gotoh recurrences in signed
// arithmetic with -infinity boundaries (no floors at 0) on the same input beats:
//     E = max(Hleft - goe, E - ge)   F = max(Hup - goe, Fup - ge)   H = max(0, Hdiag + s, E, F)
// The claim (dna/model/dn_model.py): the array's unsigned, floored values are the textbook ones
// floored at 0 (H itself exactly), forever, for every query, scoring, reference stream (bubbles
// and restarts included) and every row past the query's end. The direction bits are checked
// too: hdir always, eb and fb where they matter (E or F above 0, the only cells a traceback
// can walk through). k-induction: the equalities and the score bound H <= ma * (row + 1) are
// the invariant.
module dn_pe_formal #(
    parameter int R = 3
)(
    input logic        clk,
    input logic        v,
    input logic        first,
    input logic [1:0]  r,
    input logic        ld,
    input logic [2:0]  q_in,
    input logic        en_in,
    input dn_pkg::score_t sc
);
    import dn_pkg::*;
    localparam int SW = 16;
    localparam logic signed [SW-1:0] NEG = -16'sd8192;

    // the scoring holds still (the engine changes it only while loading, before a pass starts);
    // a restart (first) comes after loading
    logic [7:0] age = '0;
    always_ff @(posedge clk) if (age != 8'hFF) age <= age + 1'b1;
    always_comb begin
        assume (sc.ma <= 4'd15 && sc.mi <= 5'd31 && sc.ge <= 5'd31 && sc.mn <= 5'd31);
        assume (sc.goe <= 6'd62 && sc.goe >= 6'(sc.ge));
    end
    always_ff @(posedge clk) assume (sc == $past(sc));
    always_comb if (age >= 8'(R)) assume (!ld);
    always_comb if (age < 8'(R)) assume (ld && !v);

    // ---- the chain ------------------------------------------------------------------------------------
    logic [2:0]    q  [R+1];
    logic          en [R+1];
    logic          vv [R+1], ff [R+1];
    logic [1:0]    rr [R+1];
    logic [SB-1:0] hh [R+1], fv [R+1], mm [R+1];
    logic [IW-1:0] mi [R+1];
    logic [3:0]    dir [R];
    assign q[0] = q_in; assign en[0] = en_in; assign vv[0] = v; assign ff[0] = first; assign rr[0] = r;
    assign hh[0] = '0; assign fv[0] = '0; assign mm[0] = '0; assign mi[0] = '0;
    logic rst_n;
    assign rst_n = age != 8'd0;
    for (genvar k = 0; k < R; k++) begin : g_pe
        dn_pe #(.IDX (k)) u_pe (
            .clk, .rst_n, .ld, .q_i (q[k]), .en_i (en[k]), .q_o (q[k+1]), .en_o (en[k+1]), .sc_bus (sc),
            .v_i (vv[k]), .first_i (ff[k]), .r_i (rr[k]), .h_i (hh[k]), .f_i (fv[k]), .m_i (mm[k]), .mi_i (mi[k]),
            .v_o (vv[k+1]), .first_o (ff[k+1]), .r_o (rr[k+1]), .h_o (hh[k+1]), .f_o (fv[k+1]), .m_o (mm[k+1]),
            .mi_o (mi[k+1]), .dir_o (dir[k])
        );
    end

    // ---- the shadow chain: textbook values, signed ---------------------------------------------------
    function automatic logic signed [SW-1:0] sub(input logic signed [SW-1:0] a, input logic [5:0] b);
        automatic logic signed [SW-1:0] d = a - SW'(b);
        return (d < NEG) ? NEG : d;
    endfunction
    function automatic logic signed [SW-1:0] mx(input logic signed [SW-1:0] a, input logic signed [SW-1:0] b);
        return a > b ? a : b;
    endfunction
    function automatic logic [SB-1:0] fl(input logic signed [SW-1:0] a);     // floor at 0
        return a > 0 ? SB'(a) : '0;
    endfunction
    function automatic logic signed [SW-1:0] bnd(input int rows);     // ma * rows, signed
        return $signed(SW'(sc.ma) * SW'(rows));
    endfunction
    logic signed [SW-1:0] sH [R], sE [R], sHd [R], sF [R];
    logic                 started [R];
    logic [1:0]           sdir [R];
    logic                 seb [R], sfb [R], sEpos [R], sFpos [R];
    for (genvar k = 0; k < R; k++) begin : g_sh
        logic signed [SW-1:0] hup, fup;
        assign hup = (k == 0) ? '0 : sH[k == 0 ? 0 : k - 1];
        assign fup = (k == 0) ? NEG : sF[k == 0 ? 0 : k - 1];
        always_ff @(posedge clk) begin
            if (age == 8'd0) started[k] <= 1'b0;
            else if (vv[k]) begin
                automatic logic signed [SW-1:0] hl  = ff[k] ? '0  : sH[k];
                automatic logic signed [SW-1:0] el  = ff[k] ? NEG : sE[k];
                automatic logic signed [SW-1:0] hdg = ff[k] ? '0  : sHd[k];
                automatic logic signed [SW-1:0] d, eo, ex, e, fo, fx, f, h;
                if (q[k+1][2])                d = hdg - SW'(sc.mn);
                else if (q[k+1][1:0] == rr[k]) d = hdg + SW'(sc.ma);
                else                          d = hdg - SW'(sc.mi);
                eo = sub(hl, sc.goe); ex = sub(el, 6'(sc.ge)); e = mx(eo, ex);
                fo = sub(hup, sc.goe); fx = sub(fup, 6'(sc.ge)); f = mx(fo, fx);
                h = mx(mx('0, d), mx(e, f));
                sdir[k]  <= (h == 0) ? 2'd0 : (h == d) ? 2'd1 : (h == e) ? 2'd2 : 2'd3;
                seb[k]   <= ex > eo; sfb[k] <= fx > fo; sEpos[k] <= e > 0; sFpos[k] <= f > 0;
                if (!en[k+1]) begin h = '0; f = NEG; end
                sH[k] <= h; sE[k] <= e; sF[k] <= f; sHd[k] <= hup;
                started[k] <= started[k] || ff[k];
            end
        end
        // ---- the claim ----------------------------------------------------------------------------------
        always_comb if (age >= 8'(R)) assert (g_pe[k].u_pe.sc == sc);      // loaded
        always_comb if (age != 8'd0 && started[k]) begin
            assert (age > 8'(R));
            assert (hh[k+1] == fl(sH[k]));
            assert (fv[k+1] == fl(sF[k]));
            assert (sH[k] >= 0 && sH[k] <= bnd(k + 1));
            assert (sHd[k] >= 0 && sHd[k] <= bnd(k));
            assert (sF[k] <= bnd(k) && sF[k] >= NEG);
            assert (sE[k] <= bnd(k + 1) && sE[k] >= NEG);
            if (en[k+1]) begin
                assert (g_pe[k].u_pe.e_r == fl(sE[k]));
                assert (g_pe[k].u_pe.hd_r == fl(sHd[k]));
                assert (dir[k][1:0] == sdir[k]);
                if (sEpos[k]) assert (dir[k][2] == seb[k]);
                if (sFpos[k]) assert (dir[k][3] == sfb[k]);
            end else begin
                assert (hh[k+1] == '0 && fv[k+1] == '0);
            end
            if (k > 0) assert (started[k - 1]);
        end
    end

    // ---- covers: a long alignment, gaps opened and extended, an N, a restart -----------------------------
    always_comb begin
        cover (started[R-1] && hh[R] >= SB'(3 * 15) && sc.ma == 4'd15);
        cover (started[R-1] && dir[R-1][1:0] == 2'd3 && dir[R-1][3] && en[R]);
        cover (started[R-1] && dir[R-1][1:0] == 2'd2 && dir[R-1][2] && en[R]);
        cover (started[R-1] && q[2][2] && hh[2] != '0);
    end
endmodule
