// Attack matrix: att[f] bit t = the piece on square f attacks square t, for every piece of
// both colours at once. Pure logic, no clock: 64 "square cells", each with its piece's
// attack pattern. A knight, king or pawn cell is just wiring (the pattern depends only on
// the square). A slider cell looks out along each of its rays: the k-th square on a ray is
// attacked if the k-1 squares before it are empty, a chain of AND gates. This is the
// hardware version of what chess programs do with a loop per ray.
//
//   rays 0..3 = rook directions (E, N, W, S), 4..7 = bishop directions (NE, NW, SW, SE)
//   pawns attack their two forward diagonals (white up the board, black down)
module ch_att (
    input  logic [255:0] bd,
    output logic [63:0]  att [64]
);
    import ch_pkg::*;

    logic [63:0] empty;
    always_comb for (int s = 0; s < 64; s++) empty[s] = bd[4*s +: 3] == 3'd0;

    always_comb begin
        for (int f = 0; f < 64; f++) begin
            logic [3:0] pc;
            int fx, fy;
            pc = bd[4*f +: 4];
            fx = f % 8;
            fy = f / 8;
            att[f] = '0;
            case (pc[2:0])
                T_P: begin
                    if (!pc[3]) begin
                        if (fy < 7 && fx > 0) att[f][f + 7] = 1'b1;
                        if (fy < 7 && fx < 7) att[f][f + 9] = 1'b1;
                    end else begin
                        if (fy > 0 && fx > 0) att[f][f - 9] = 1'b1;
                        if (fy > 0 && fx < 7) att[f][f - 7] = 1'b1;
                    end
                end
                T_N: begin
                    for (int i = 0; i < 8; i++) begin
                        int dx, dy;
                        dx = (i == 0 || i == 3) ? 1 : (i == 1 || i == 2) ? 2 : (i == 4 || i == 7) ? -1 : -2;
                        dy = (i == 0 || i == 7) ? 2 : (i == 1 || i == 6) ? 1 : (i == 2 || i == 5) ? -1 : -2;
                        if (fx + dx >= 0 && fx + dx < 8 && fy + dy >= 0 && fy + dy < 8)
                            att[f][(fy + dy) * 8 + fx + dx] = 1'b1;
                    end
                end
                T_K: begin
                    for (int dy = -1; dy <= 1; dy++)
                        for (int dx = -1; dx <= 1; dx++)
                            if ((dx != 0 || dy != 0) && fx + dx >= 0 && fx + dx < 8 && fy + dy >= 0 && fy + dy < 8)
                                att[f][(fy + dy) * 8 + fx + dx] = 1'b1;
                end
                T_B, T_R, T_Q: begin
                    for (int d = 0; d < 8; d++) begin
                        int dx, dy, x, y;
                        logic open;
                        dx = (d == 0 || d == 4 || d == 7) ? 1 : (d == 2 || d == 5 || d == 6) ? -1 : 0;
                        dy = (d == 1 || d == 4 || d == 5) ? 1 : (d == 3 || d == 6 || d == 7) ? -1 : 0;
                        if ((d < 4 && pc[2:0] != T_B) || (d >= 4 && pc[2:0] != T_R)) begin
                            open = 1'b1;
                            x = fx + dx;
                            y = fy + dy;
                            for (int k = 1; k < 8; k++) begin
                                if (x >= 0 && x < 8 && y >= 0 && y < 8) begin
                                    if (open) att[f][y * 8 + x] = 1'b1;
                                    open = open && empty[y * 8 + x];
                                end
                                x = x + dx;
                                y = y + dy;
                            end
                        end
                    end
                end
                default: ;
            endcase
        end
    end
endmodule
