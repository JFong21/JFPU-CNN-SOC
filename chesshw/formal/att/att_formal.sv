// Formal harness for ch_att, the attack matrix. For ANY board (256 free bits), each of the
// 4096 outputs equals a second, geometric definition written differently from the RTL:
//   knight / king: the square difference is a knight jump / one step; pawn: one step forward
//   (white up, black down) and one file aside; rook / queen: same rank or file; bishop /
//   queen: same diagonal; for sliders every square strictly between the two is empty.
// The RTL walks rays outwards with a chain of "still open" gates; this spec instead uses,
// for each (from, to) pair, the constant set of squares between them. One combinational
// check per pair (p_att), proved for all boards.
module att_formal (
    input logic [255:0] bd
);
    import ch_pkg::*;
    logic [63:0] att [64];
    ch_att dut (.bd, .att);

    logic [63:0] occ;
    always_comb for (int s = 0; s < 64; s++) occ[s] = bd[4*s +: 3] != 3'd0;

    function automatic int iabs(input int v);
        return v < 0 ? -v : v;
    endfunction
    // squares strictly between f and t on a rank, file or diagonal (0 if not on a line)
    function automatic logic [63:0] between(input int f, input int t);
        logic [63:0] m;
        int dx, dy, sx, sy, n;
        m  = '0;
        dx = t % 8 - f % 8;
        dy = t / 8 - f / 8;
        if ((dx == 0) != (dy == 0) || (dx != 0 && iabs(dx) == iabs(dy))) begin
            sx = dx > 0 ? 1 : dx < 0 ? -1 : 0;
            sy = dy > 0 ? 1 : dy < 0 ? -1 : 0;
            n  = iabs(dx) > iabs(dy) ? iabs(dx) : iabs(dy);
            for (int k = 1; k < n; k++) m[(f / 8 + k * sy) * 8 + f % 8 + k * sx] = 1'b1;
        end
        return m;
    endfunction

    for (genvar f = 0; f < 64; f++) begin : g_f
        for (genvar t = 0; t < 64; t++) begin : g_t
            localparam int DX = t % 8 - f % 8, DY = t / 8 - f / 8;
            localparam int AX = DX < 0 ? -DX : DX, AY = DY < 0 ? -DY : DY;
            localparam bit KNIGHT = (AX == 1 && AY == 2) || (AX == 2 && AY == 1);
            localparam bit KING   = (AX <= 1 && AY <= 1) && (AX + AY != 0);
            localparam bit WPAWN  = DY == 1 && AX == 1;
            localparam bit BPAWN  = DY == -1 && AX == 1;
            localparam bit ORTHO  = (DX == 0) != (DY == 0);
            localparam bit DIAG   = AX == AY && AX != 0;
            localparam logic [63:0] BTW = between(f, t);
            wire [3:0] pc = bd[4*f +: 4];
            wire clear = (occ & BTW) == 64'd0;
            wire spec = (pc[2:0] == T_N && KNIGHT) || (pc[2:0] == T_K && KING) ||
                        (pc == {1'b0, T_P} && WPAWN) || (pc == {1'b1, T_P} && BPAWN) ||
                        ((pc[2:0] == T_R || pc[2:0] == T_Q) && ORTHO && clear) ||
                        ((pc[2:0] == T_B || pc[2:0] == T_Q) && DIAG && clear);
            always_comb p_att: assert (att[f][t] == spec);
        end
    end
endmodule
