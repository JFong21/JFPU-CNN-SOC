// Every line shape the map can hold through sl_line: dx, dy in 0..511 (or a stride of them,
// +stride=N), all four directions, the start moved around the map. For each line: exactly
// max(dx, dy) + 1 cells, the first the start, the last the end with last high only there, every
// step a king's move towards the end inside the box, every cell within half a cell of the true line
// (|2 (i dy - j dx)| <= D). formal/sl_line proves the steps; this checks the count and the end,
// which the proof assumes. Prints "lines N errors E".
module sl_line_tb;
    logic clk = 1'b0, rst_n = 1'b0, start = 1'b0, step = 1'b0;
    logic [8:0] x0, y0, x1, y1, x, y;
    logic busy, last;
    sl_line dut (.*);
    always #1 clk = ~clk;

    int stride, lines = 0, errors = 0;
    task automatic bad(string what, int dx, int dy, int dir);
        if (errors < 20) $display("line dx %0d dy %0d dir %0d: %s", dx, dy, dir, what);
        errors++;
    endtask

    initial begin
        if (!$value$plusargs("stride=%d", stride)) stride = 1;
        repeat (2) @(negedge clk);
        rst_n = 1'b1;
        @(negedge clk);
        for (int dx = 0; dx < 512; dx += stride)
            for (int dy = 0; dy < 512; dy += stride)
                for (int dir = 0; dir < 4; dir++) begin
                    automatic int ox = (dx * 7 + dy * 13 + dir * 5) % (512 - dx);
                    automatic int oy = (dx * 11 + dy * 3 + dir * 17) % (512 - dy);
                    automatic int sx = dir & 1, sy = dir >> 1;
                    automatic int ax = sx ? ox + dx : ox, ay = sy ? oy + dy : oy;
                    automatic int bx = sx ? ox : ox + dx, by = sy ? oy : oy + dy;
                    automatic int d = (dx > dy) ? dx : dy;
                    automatic int cells = 0, lx = 0, ly = 0;
                    automatic bit done = 0;
                    // inputs change on the falling edge only
                    x0 = 9'(ax); y0 = 9'(ay); x1 = 9'(bx); y1 = 9'(by);
                    start = 1'b1; step = 1'b1;
                    while (!done) begin
                        @(negedge clk);
                        start = 1'b0;
                        if (!busy) begin bad($sformatf("not busy (start %0d rst %0d x %0d)", start, rst_n, x), dx, dy, dir); done = 1; end
                        else begin
                            automatic int i = sx ? ax - int'(x) : int'(x) - ax;
                            automatic int j = sy ? ay - int'(y) : int'(y) - ay;
                            automatic int p = 2 * (i * dy - j * dx);
                            if (cells == 0 && (int'(x) != ax || int'(y) != ay)) bad("first cell", dx, dy, dir);
                            if (i < 0 || i > dx || j < 0 || j > dy) bad("outside the box", dx, dy, dir);
                            if (p > d || p < -d) bad("more than half a cell off the line", dx, dy, dir);
                            if (cells > 0) begin
                                automatic int mi = i - lx, mj = j - ly;
                                if (mi < 0 || mi > 1 || mj < 0 || mj > 1 || (mi == 0 && mj == 0))
                                    bad("not a king's move towards the end", dx, dy, dir);
                            end
                            lx = i; ly = j;
                            cells++;
                            if (last) begin
                                if (int'(x) != bx || int'(y) != by) bad("last away from the end", dx, dy, dir);
                                if (cells != d + 1) bad($sformatf("%0d cells, not %0d", cells, d + 1), dx, dy, dir);
                                done = 1;
                            end else if (cells > d + 1) begin
                                bad("past D + 1 cells", dx, dy, dir); done = 1;
                            end
                        end
                    end
                    @(negedge clk);                         // the step after the last: busy drops
                    if (busy) bad("busy after the last cell", dx, dy, dir);
                    step = 1'b0;
                    lines++;
                end
        $display("lines %0d errors %0d", lines, errors);
        $finish;
    end
endmodule
