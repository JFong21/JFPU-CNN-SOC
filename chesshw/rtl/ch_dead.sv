// Dead position (ch_model.dead_position): neither side can ever mate. No pawns, rooks or
// queens, and either at most one knight or bishop on the board, or only bishops, all on
// squares of one colour.
//
// Two pipeline stages, so dead is valid 2 clocks after bd last changed: per-square masks
// (one LUT level), then 64-input ORs and a "two or more" tree over the minor pieces. (The
// first version counted minors with a saturating counter across the 64-square loop: a
// 61-level chain that missed 75 MHz by 16.8 ns.)
module ch_dead (
    input  logic         clk,
    input  logic [255:0] bd,
    output logic         dead
);
    import ch_pkg::*;
    // squares where (rank + file) is odd: the light squares (a1 is dark)
    localparam logic [63:0] LIGHT = 64'h55AA_55AA_55AA_55AA;

    // two or more bits set: a tree of {any, many} pairs
    function automatic logic many64(input logic [63:0] v);
        logic [31:0] a1, m1;
        logic [15:0] a2, m2;
        logic [7:0]  a3, m3;
        logic [3:0]  a4, m4;
        logic [1:0]  a5, m5;
        for (int i = 0; i < 32; i++) begin a1[i] = v[2*i] | v[2*i+1]; m1[i] = v[2*i] & v[2*i+1]; end
        for (int i = 0; i < 16; i++) begin a2[i] = a1[2*i] | a1[2*i+1]; m2[i] = m1[2*i] | m1[2*i+1] | (a1[2*i] & a1[2*i+1]); end
        for (int i = 0; i < 8; i++)  begin a3[i] = a2[2*i] | a2[2*i+1]; m3[i] = m2[2*i] | m2[2*i+1] | (a2[2*i] & a2[2*i+1]); end
        for (int i = 0; i < 4; i++)  begin a4[i] = a3[2*i] | a3[2*i+1]; m4[i] = m3[2*i] | m3[2*i+1] | (a3[2*i] & a3[2*i+1]); end
        for (int i = 0; i < 2; i++)  begin a5[i] = a4[2*i] | a4[2*i+1]; m5[i] = m4[2*i] | m4[2*i+1] | (a4[2*i] & a4[2*i+1]); end
        return m5[0] | m5[1] | (a5[0] & a5[1]);
    endfunction

    // ---------------- D1: masks
    logic [63:0] heavy_m, kn_m, bi_m;
    always_ff @(posedge clk)
        for (int s = 0; s < 64; s++) begin
            logic [2:0] t;
            t = bd[4*s +: 3];
            heavy_m[s] <= t == T_P || t == T_R || t == T_Q;
            kn_m[s]    <= t == T_N;
            bi_m[s]    <= t == T_B;
        end

    // ---------------- D2: the rule
    always_ff @(posedge clk) begin
        logic two, light_b, dark_b;
        two     = many64(kn_m | bi_m);
        light_b = |(bi_m & LIGHT);
        dark_b  = |(bi_m & ~LIGHT);
        dead   <= !(|heavy_m) && (!two || (!(|kn_m) && !(light_b && dark_b)));
    end
endmodule
