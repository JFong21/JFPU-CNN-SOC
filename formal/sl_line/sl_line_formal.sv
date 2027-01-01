// sl_line (slam/rtl/sl_line.sv, guide 89): the line walker of the robot mapper, against the
// definition of a digital line, for every start and end cell in the 512 x 512 map and any pattern
// of start and step requests (k-induction, so for lines of any length):
//   - it starts at (x0, y0); every step is a king's move towards the end (each axis by 0 or 1 cell,
//     in the end's direction), the long axis by exactly 1; it is always the start plus its steps
//   - every cell is within half a cell of the true line: |2 P| <= D, P = i dy - j dx where i, j are
//     its steps along x and y (the harness keeps P as a tally: + dy for each step along x, - dx for
//     each step along y), with Bresenham's tie-breaking exactly (-dx < 2P <= dx when x is the long
//     axis, -dy <= 2P < dy when y is, P = 0 on a diagonal)
//   - its last cell is the end; start while busy changes nothing (the ends stay)
// Bresenham's error term is tied to the tally (err = dx - dy - P): the invariant that makes the
// step-by-step proof close.
// Not proven here: that it stops after exactly D = max(|dx|, |dy|) steps. That needs P = i dy - j dx
// as a product, and k-induction with the multiplications ran for over 30 minutes without an answer
// (yices, z3, abc pdr). The proof assumes it (n <= D), and slam/dv/test_line.py checks it by
// simulation for every line shape in the map: all dx, dy in 0..511, all four directions, 1,048,576
// lines, each exactly D + 1 cells ending on its end.
module sl_line_formal (
    input logic       clk,
    input logic       start,
    input logic [8:0] x0, y0, x1, y1,
    input logic       step
);
    logic rst_n = 1'b0;
    always_ff @(posedge clk) rst_n <= 1'b1;
    logic       busy, last;
    logic [8:0] x, y;
    sl_line dut (.clk, .rst_n, .start, .x0, .y0, .x1, .y1, .step, .busy, .last, .x, .y);

    logic       px_now;
    logic [8:0] x_next, y_next;
    // the line the walker took on (its ends), its steps so far: n in all, ci along x, cj along y
    logic [8:0]  ax, ay, bx, by;
    logic [9:0]  n, ci, cj;
    logic [8:0]  dx, dy, dd;
    logic        px;
    logic [8:0]  lx, ly;                  // the cell before this step
    logic signed [11:0] P;                // ci dy - cj dx, kept as a tally
    always_ff @(posedge clk) begin
        if (!rst_n) begin n <= '0; ci <= '0; cj <= '0; P <= '0; end
        else if (!busy && start) begin ax <= x0; ay <= y0; bx <= x1; by <= y1; n <= '0; ci <= '0; cj <= '0; P <= '0; end
        else if (px_now) begin
            n <= n + 1'b1;
            ci <= ci + ((x_next != x) ? 10'd1 : 10'd0);
            cj <= cj + ((y_next != y) ? 10'd1 : 10'd0);
            P <= P + ((x_next != x) ? $signed({3'b000, dy}) : 12'sd0) - ((y_next != y) ? $signed({3'b000, dx}) : 12'sd0);
        end
        lx <= x; ly <= y;
        px <= px_now;
    end
    assign dx = (bx >= ax) ? bx - ax : ax - bx;
    assign dy = (by >= ay) ? by - ay : ay - by;
    assign dd = (dx >= dy) ? dx : dy;
    assign px_now = busy && step && !last;
    // where the walker goes next (its own next-state logic, seen from outside: the cell a clock later)
    always_comb begin
        automatic logic signed [11:0] e2 = {dut.err, 1'b0};
        x_next = x; y_next = y;
        if (e2 > -$signed({3'b000, dy})) x_next = dut.sx ? x - 1'b1 : x + 1'b1;
        if (e2 < $signed({3'b000, dx}))  y_next = dut.sy ? y - 1'b1 : y + 1'b1;
    end
    wire signed [12:0] dev = 13'sd2 * 13'(P);
    wire signed [12:0] sdx = $signed({4'b0000, dx}), sdy = $signed({4'b0000, dy});

    // the walk's length: proving that it stops after exactly D steps needs i dy = j dx arithmetic
    // that the solvers can't do in reasonable time; slam/dv/test_line.py checks it for every line
    // shape in the map instead (all dx, dy in 0..511 and all four directions). Here: the steps
    // while that holds.
    always_comb if (rst_n && busy) assume (n <= 10'(dd));
    always_comb if (rst_n) begin
        if (busy) begin
            // its ends, its internal state
            assert (dut.ex == bx && dut.ey == by && dut.dx == dx && dut.dy == dy);
            assert (dut.sx == (bx < ax) && dut.sy == (by < ay));
            // Bresenham's error term is the tally: what makes the step-by-step proof close
            assert (12'(dut.err) == 12'($signed({3'b000, dx}) - $signed({3'b000, dy}) - P));
            // where it is: the start plus its steps along each axis; the long axis moves every step
            assert (x == (dut.sx ? ax - 9'(ci) : ax + 9'(ci)));
            assert (y == (dut.sy ? ay - 9'(cj) : ay + 9'(cj)));
            assert (ci <= n && cj <= n);
            assert ((dx >= dy) ? ci == n : cj == n);
            // within half a cell of the true line: |2P| <= D, exactly as Bresenham breaks ties (a
            // cell halfway between two goes along x: -dx < 2P <= dx when x is the long axis,
            // -dy <= 2P < dy when y is, P = 0 on a diagonal)
            assert ((dev >= 0 ? dev : -dev) <= $signed({4'b0000, dd}));
            if (dx > dy) assert (dev > -sdx && dev <= sdx);
            if (dy > dx) assert (dev >= -sdy && dev < sdy);
            if (dx == dy) assert (P == '0);
            // the last cell is the end
            if (last) assert (x == bx && y == by);
        end
    end
    // a step: a king's move towards the end, the long axis by exactly 1
    always_ff @(posedge clk) if (rst_n && px) begin
        assert (busy);
        assert (dut.sx ? (lx - x) <= 9'd1 : (x - lx) <= 9'd1);
        assert (dut.sy ? (ly - y) <= 9'd1 : (y - ly) <= 9'd1);
        if (dx >= dy) assert (x != lx); else assert (y != ly);
    end
    // the first cell is the start
    logic started = 1'b0;
    always_ff @(posedge clk) started <= rst_n && !busy && start;
    always_comb if (rst_n && started) assert (busy && x == ax && y == ay && n == '0);

`ifdef COVER
    always_comb if (rst_n) begin
        cover (busy && last && dx == 9'd5 && dy == 9'd3 && bx < ax);
        cover (busy && last && dx == 9'd0 && dy == 9'd0);
        cover (busy && last && n == 10'd12 && dy == 9'd12 && dx == 9'd7);
        cover (busy && last && n == 10'd16 && dx == 9'd16 && dy == 9'd7 && by < ay);
    end
`endif
endmodule
