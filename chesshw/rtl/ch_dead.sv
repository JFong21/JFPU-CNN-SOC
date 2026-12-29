// Dead position (ch_model.dead_position): neither side can ever mate. No pawns, rooks or
// queens, and either at most one knight or bishop on the board, or only bishops, all on
// squares of one colour. Pure logic.
module ch_dead (
    input  logic [255:0] bd,
    output logic         dead
);
    import ch_pkg::*;
    always_comb begin
        logic heavy, light_b, dark_b, kn, two;
        logic [1:0] nminor;               // 0, 1, 2 = two or more
        heavy = 1'b0; light_b = 1'b0; dark_b = 1'b0; kn = 1'b0; nminor = 2'd0;
        for (int s = 0; s < 64; s++) begin
            logic [2:0] t;
            t = bd[4*s +: 3];
            if (t == T_P || t == T_R || t == T_Q) heavy = 1'b1;
            if (t == T_N) kn = 1'b1;
            if (t == T_B && (((s >> 3) + s) & 1) == 1) light_b = 1'b1;
            if (t == T_B && (((s >> 3) + s) & 1) == 0) dark_b = 1'b1;
            if ((t == T_N || t == T_B) && nminor != 2'd2) nminor = nminor + 2'd1;
        end
        two  = nminor == 2'd2;
        dead = !heavy && (!two || (!kn && !(light_b && dark_b)));
    end
endmodule
