// sl_line (slam/rtl/sl_line.sv, guide 89): the line walker of the robot mapper, against the
// definition of a digital line, for every start and end cell in the 512 x 512 map and any pattern
// of start and step requests (k-induction, so for lines of any length):
//   - a line from (x0, y0) to (x1, y1) has exactly D + 1 cells, D = max(|dx|, |dy|): it is busy for
//     D steps, last exactly on the (D+1)th cell, then free
//   - it starts at (x0, y0) and its last cell is (x1, y1)
//   - every step is a king's move towards the end: the long axis moves by exactly 1, the short one
//     by 0 or 1, never backwards, never outside the box the two ends span
//   - every cell is within half a cell of the true line: |2 P| <= D, P = i dy - j dx where (i, j)
//     is how far the cell is from the start along x and along y (the harness keeps P as a tally,
//     + dy for each step along x, - dx for each step along y, and proves it equals i dy - j dx)
//   - start while busy changes nothing
// The Bresenham error term is tied to the tally (err = dx - dy - P), which is what makes the
// step-by-step proof close (the invariant k-induction needs).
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
    // the line the walker took on (its ends), and the steps so far
    logic [8:0]  ax, ay, bx, by;
    logic [9:0]  n;
    logic [8:0]  dx, dy, dd;
    logic [8:0]  i, j;
    logic        px, py;
    logic [8:0]  lx, ly;                  // the cell before this step
    logic signed [11:0] P;
    always_ff @(posedge clk) begin
        if (!rst_n) begin n <= '0; P <= '0; end
        else if (!busy && start) begin ax <= x0; ay <= y0; bx <= x1; by <= y1; n <= '0; P <= '0; end
        else if (busy && step && !last) n <= n + 1'b1;
        if (rst_n && busy && px_now) P <= P + ((x_next != x) ? $signed({3'b000, dy}) : 12'sd0)
                                           - ((y_next != y) ? $signed({3'b000, dx}) : 12'sd0);
        lx <= x; ly <= y;
        px <= busy && step && !last;
    end
    assign dx = (bx >= ax) ? bx - ax : ax - bx;
    assign dy = (by >= ay) ? by - ay : ay - by;
    assign dd = (dx >= dy) ? dx : dy;
    assign i = (x >= ax) ? x - ax : ax - x;
    assign j = (y >= ay) ? y - ay : ay - y;
    assign px_now = busy && step && !last;
    // where the walker goes next (its own next-state logic, seen from outside: the cell a clock later)
    always_comb begin
        automatic logic signed [11:0] e2 = {dut.err, 1'b0};
        x_next = x; y_next = y;
        if (e2 > -$signed({3'b000, dy})) x_next = dut.sx ? x - 1'b1 : x + 1'b1;
        if (e2 < $signed({3'b000, dx}))  y_next = dut.sy ? y - 1'b1 : y + 1'b1;
    end
    wire signed [12:0] dev = 13'sd2 * 13'(P);

    logic busy_q = 1'b0;
    always_ff @(posedge clk) busy_q <= rst_n && busy;
    always_comb if (rst_n) begin
        if (busy) begin
            // its ends, its internal state
            assert (dut.ex == bx && dut.ey == by && dut.dx == dx && dut.dy == dy);
            assert (dut.sx == (bx < ax) && dut.sy == (by < ay));
            assert (12'(dut.err) == 12'($signed({3'b000, dx}) - $signed({3'b000, dy}) - P));
            // the tally is i dy - j dx (the one product in the proof)
            assert (22'(P) == 22'($signed({13'd0, i}) * $signed({13'd0, dy}) - $signed({13'd0, j}) * $signed({13'd0, dx})));
            // the box, never backwards
            assert (i <= dx && j <= dy);
            assert ((bx >= ax) ? x >= ax : x <= ax);
            assert ((by >= ay) ? y >= ay : y <= ay);
            // the count, the last cell
            assert (n <= 10'(dd));
            assert (last == (n == 10'(dd)));
            assert ((dx >= dy) ? 10'(i) == n : 10'(j) == n);
            if (last) assert (x == bx && y == by);
            // within half a cell of the line
            assert ((dev >= 0 ? dev : -dev) <= 13'(dd));
        end
    end
    // a step: a king's move, the long axis by exactly 1
    always_ff @(posedge clk) if (rst_n && px) begin
        assert (busy);
        assert (dut.sx ? (lx - x) <= 9'd1 : (x - lx) <= 9'd1);        // 0 or 1 cell, towards the end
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
    end
`endif
endmodule
