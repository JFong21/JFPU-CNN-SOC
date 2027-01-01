// Walks the cells of a line (sl_model.line: Bresenham, all octants: err = dx - dy; e2 = 2 err; step
// x if e2 > -dy, step y if e2 < dx), max(|dx|, |dy|) + 1 cells from (x0, y0) to (x1, y1).
// start loads a line (ignored while busy); busy is high while (x, y) is a cell of it, last when it
// is the final one; step moves to the next cell (after the last: busy drops). formal/sl_line proves
// it against the definition: the cell count, each step a king's move towards the end, the end.
module sl_line (
    input  logic       clk,
    input  logic       rst_n,
    input  logic       start,
    input  logic [8:0] x0, y0, x1, y1,
    input  logic       step,
    output logic       busy,
    output logic       last,
    output logic [8:0] x, y
);
    logic [8:0]  ex, ey, dx, dy;
    logic        sx, sy;                 // 1: down (negative direction)
    logic signed [10:0] err;             // -dy..dx
    assign last = busy && x == ex && y == ey;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy <= 1'b0; x <= '0; y <= '0; ex <= '0; ey <= '0; dx <= '0; dy <= '0; sx <= 1'b0; sy <= 1'b0;
            err <= '0;
        end else if (!busy) begin
            if (start) begin
                automatic logic [8:0] adx = (x1 >= x0) ? x1 - x0 : x0 - x1;
                automatic logic [8:0] ady = (y1 >= y0) ? y1 - y0 : y0 - y1;
                busy <= 1'b1; x <= x0; y <= y0; ex <= x1; ey <= y1; dx <= adx; dy <= ady;
                sx <= x1 < x0; sy <= y1 < y0;
                err <= 11'(adx) - 11'(ady);
            end
        end else if (step) begin
            if (last) busy <= 1'b0;
            else begin
                automatic logic signed [11:0] e2 = {err, 1'b0};
                automatic logic signed [11:0] ndy = -$signed({3'b000, dy});
                automatic logic signed [11:0] pdx = $signed({3'b000, dx});
                automatic logic               mx = e2 > ndy;
                automatic logic               my = e2 < pdx;
                err <= err - (mx ? 11'(dy) : 11'd0) + (my ? 11'(dx) : 11'd0);
                if (mx) x <= sx ? x - 1'b1 : x + 1'b1;
                if (my) y <= sy ? y - 1'b1 : y + 1'b1;
            end
        end
    end
endmodule
