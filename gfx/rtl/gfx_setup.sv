// Triangle setup: 9 words from the push FIFO -> one 712-bit record in the triangle RAM
// (gfx_pkg::tri_t), or nothing if the triangle can't draw a pixel. The arithmetic is
// gfxmodel.setup() step for step.
//
// One shared multiplier (41 x 18 bits, two DSP48s) does every product in sequence, three clocks
// each (operands registered, product registered, accumulate), 32 products in all: the doubled
// area, the three edge functions at pixel (0, 0), the eight gradient numerators, and the four
// planes' values at pixel (0, 0). The eight gradient divisions run side by side on gfx_div, one
// quotient bit per clock. About 9 + 24*3 + 55 + 8*3 + 4 = 165 clocks per triangle.
//
// hold (a render is running) keeps setup from starting a new triangle: the raster reads the
// triangle RAM it would write.
module gfx_setup
    import gfx_pkg::*;
#(
    parameter int MAX_TRIS = 512,
    localparam int TA = $clog2(MAX_TRIS)
)(
    input  logic          clk,
    input  logic          rst_n,
    input  logic          hold,
    input  logic          cull,          // drop back faces (else draw both sides)
    input  logic          clear,         // empty the list (the raster must be idle)
    // push FIFO
    input  logic [6:0]    fifo_cnt,
    input  logic [31:0]   fifo_data,
    output logic          fifo_pop,
    // triangle RAM write port
    output logic          t_we,
    output logic [TA-1:0] t_addr,
    output tri_t          t_data,
    // status
    output logic          busy,
    output logic [TA:0]   count,         // records in the list
    output logic [31:0]   dropped,       // triangles that drew nothing (guard, area, back face, bbox)
    output logic          overflow,      // a triangle didn't fit in the list
    output logic [31:0]   cycles         // clocks spent in setup since clear
);
    typedef enum logic [2:0] {S_IDLE, S_LOAD, S_CHECK, S_MUL, S_DIV, S_DIVW, S_WRITE} st_t;
    st_t st;

    logic [31:0] w [9];
    logic [3:0]  n;
    logic [4:0]  step;
    logic [1:0]  ph;

    // ---- the vertices -------------------------------------------------------------------------
    logic signed [15:0] X [3], Y [3];
    logic [15:0]        A [4][3];          // Z, R, G, B per vertex
    always_comb begin
        for (int i = 0; i < 3; i++) begin
            X[i]    = w[3*i][15:0];
            Y[i]    = w[3*i][31:16];
            A[0][i] = w[3*i+1][15:0];
            A[1][i] = {8'd0, w[3*i+2][23:16]};
            A[2][i] = {8'd0, w[3*i+2][15:8]};
            A[3][i] = {8'd0, w[3*i+2][7:0]};
        end
    end

    logic signed [16:0] dx1, dy1, dx2, dy2;
    logic signed [16:0] d1 [4], d2 [4];     // attribute differences: vertex 1, 2 minus vertex 0
    always_comb begin
        for (int j = 0; j < 4; j++) begin
            d1[j] = $signed({1'b0, A[j][1]}) - $signed({1'b0, A[j][0]});
            d2[j] = $signed({1'b0, A[j][2]}) - $signed({1'b0, A[j][0]});
        end
    end
    assign dx1 = 17'(X[1]) - 17'(X[0]);
    assign dy1 = 17'(Y[1]) - 17'(Y[0]);
    assign dx2 = 17'(X[2]) - 17'(X[0]);
    assign dy2 = 17'(Y[2]) - 17'(Y[0]);

    // edge k runs from vertex EA[k] to EB[k]
    localparam int EA [3] = '{1, 2, 0};
    localparam int EB [3] = '{2, 0, 1};
    logic signed [16:0] ex [3], ey [3];
    logic               tl [3];
    always_comb begin
        for (int k = 0; k < 3; k++) begin
            ex[k] = 17'(Y[EA[k]]) - 17'(Y[EB[k]]);
            ey[k] = 17'(X[EB[k]]) - 17'(X[EA[k]]);
            tl[k] = ex[k] > 0 || (ex[k] == 0 && ey[k] > 0);    // a top or a left edge
        end
    end

    logic guard_ok;
    always_comb begin
        guard_ok = 1'b1;
        for (int i = 0; i < 3; i++)
            if (X[i] < -16'sd16384 || X[i] > 16'sd16383 || Y[i] < -16'sd16384 || Y[i] > 16'sd16383)
                guard_ok = 1'b0;
    end

    // bounding box: pixels whose centres (16 p + 8) lie within the vertices' extent, on screen
    function automatic logic signed [15:0] min3(input logic signed [15:0] a, b, c);
        logic signed [15:0] m;
        m = a < b ? a : b;
        return m < c ? m : c;
    endfunction
    function automatic logic signed [15:0] max3(input logic signed [15:0] a, b, c);
        logic signed [15:0] m;
        m = a > b ? a : b;
        return m > c ? m : c;
    endfunction
    // two register stages (timing): the vertices settle in S_LOAD; the box is first used at
    // step 1 (8+ clocks later) and in S_WRITE. Swapping v1 and v2 leaves it unchanged.
    logic signed [15:0] xmin, xmax, ymin, ymax;
    logic signed [12:0] lx, hx, ly, hy;      // before clipping to the screen
    logic [8:0]         cx0, cx1, bx0, bx1;
    logic [7:0]         cy0, cy1, by0, by1;
    logic               c_empty, bbox_empty;
    always_ff @(posedge clk) begin
        xmin <= min3(X[0], X[1], X[2]);
        xmax <= max3(X[0], X[1], X[2]);
        ymin <= min3(Y[0], Y[1], Y[2]);
        ymax <= max3(Y[0], Y[1], Y[2]);
    end
    assign lx = 13'((17'(xmin) + 17'sd7) >>> 4);
    assign hx = 13'((17'(xmax) - 17'sd8) >>> 4);
    assign ly = 13'((17'(ymin) + 17'sd7) >>> 4);
    assign hy = 13'((17'(ymax) - 17'sd8) >>> 4);
    assign cx0 = lx < 0 ? 9'd0 : lx[8:0];
    assign cy0 = ly < 0 ? 8'd0 : ly[7:0];
    assign cx1 = hx > 13'(FB_W - 1) ? 9'(FB_W - 1) : hx[8:0];
    assign cy1 = hy > 13'(FB_H - 1) ? 8'(FB_H - 1) : hy[7:0];
    assign c_empty = lx > 13'(FB_W - 1) || ly > 13'(FB_H - 1) || hx < 0 || hy < 0 || lx > hx || ly > hy;
    always_ff @(posedge clk) begin
        {bx0, bx1, by0, by1, bbox_empty} <= {cx0, cx1, cy0, cy1, c_empty};
    end

    // ---- the multiplier and its schedule --------------------------------------------------------
    logic signed [40:0] ma, op_a;
    logic signed [17:0] mb, op_b;
    logic signed [58:0] prod;
    logic signed [47:0] acc, acc_new;
    logic [1:0]         op_mode;            // 0: acc = p, 1: acc += p, 2: acc -= p
    logic signed [34:0] num [8];            // gradient numerators: x then y, per attribute
    logic [VW-1:0]      gq  [8];            // the dividers' quotients
    logic [8-1:0]       dbusy;
    logic               dstart;
    logic signed [47:0] area;
    logic [31:0]        e0 [3];
    logic [VW-1:0]      pv [4];

    always_comb begin
        op_a    = '0;
        op_b    = '0;
        op_mode = 2'd0;
        if (step == 5'd0) begin
            op_a = 41'(dx1); op_b = 18'(dy2);
        end else if (step == 5'd1) begin
            op_a = 41'(dx2); op_b = 18'(dy1); op_mode = 2'd2;
        end else if (step < 5'd8) begin                     // edges: ey (8 - Ya) + ex (8 - Xa)
            for (int k = 0; k < 3; k++) begin
                if (step == 5'(2 + 2*k)) begin
                    op_a = 41'(ey[k]); op_b = 18'(17'sd8 - 17'(Y[EA[k]]));
                end
                if (step == 5'(3 + 2*k)) begin
                    op_a = 41'(ex[k]); op_b = 18'(17'sd8 - 17'(X[EA[k]])); op_mode = 2'd1;
                end
            end
        end else if (step < 5'd24) begin                    // numerators
            for (int j = 0; j < 4; j++) begin
                if (step == 5'(8 + 4*j))  begin op_a = 41'(d1[j]); op_b = 18'(dy2); end
                if (step == 5'(9 + 4*j))  begin op_a = 41'(d2[j]); op_b = 18'(dy1); op_mode = 2'd2; end
                if (step == 5'(10 + 4*j)) begin op_a = 41'(d2[j]); op_b = 18'(dx1); end
                if (step == 5'(11 + 4*j)) begin op_a = 41'(d1[j]); op_b = 18'(dx2); op_mode = 2'd2; end
            end
        end else begin                                      // planes at pixel (0, 0)
            for (int j = 0; j < 4; j++) begin
                if (step == 5'(24 + 2*j)) begin
                    op_a = 41'($signed(gq[2*j])); op_b = 18'(17'sd8 - 17'(X[0]));
                end
                if (step == 5'(25 + 2*j)) begin
                    op_a = 41'($signed(gq[2*j+1])); op_b = 18'(17'sd8 - 17'(Y[0])); op_mode = 2'd1;
                end
            end
        end
    end

    logic [1:0] mode_q;
    always_ff @(posedge clk) begin
        if (st == S_MUL && ph == 2'd0) begin
            ma     <= op_a;
            mb     <= op_b;
            mode_q <= op_mode;
        end
        if (st == S_MUL && ph == 2'd1) prod <= ma * mb;
    end

    always_comb begin
        case (mode_q)
            2'd1:    acc_new = acc + 48'(prod);
            2'd2:    acc_new = acc - 48'(prod);
            default: acc_new = 48'(prod);
        endcase
    end

    for (genvar g = 0; g < 8; g++) begin : g_div
        gfx_div #(.NW (35), .DW (31), .F (F), .QW (VW)) u_div (
            .clk (clk), .rst_n (rst_n), .start (dstart),
            .num (num[g]), .den (area[30:0]), .busy (dbusy[g]), .q (gq[g])
        );
    end

    // ---- the sequence ---------------------------------------------------------------------------
    logic [TA:0] cnt;
    assign count    = cnt;
    assign fifo_pop = st == S_LOAD;
    assign busy     = st != S_IDLE;
    assign dstart   = st == S_DIV;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st       <= S_IDLE;
            n        <= '0;
            step     <= '0;
            ph       <= '0;
            acc      <= '0;
            area     <= '0;
            cnt      <= '0;
            dropped  <= '0;
            overflow <= 1'b0;
            cycles   <= '0;
            for (int i = 0; i < 9; i++) w[i] <= '0;
            for (int i = 0; i < 8; i++) num[i] <= '0;
            for (int k = 0; k < 3; k++) e0[k] <= '0;
            for (int j = 0; j < 4; j++) pv[j] <= '0;
        end else begin
            if (st != S_IDLE) cycles <= cycles + 1'b1;
            case (st)
                S_IDLE: begin
                    if (!clear && !hold && fifo_cnt >= 7'd9) begin
                        st <= S_LOAD;
                        n  <= '0;
                    end
                end
                S_LOAD: begin
                    w[n] <= fifo_data;
                    n    <= n + 1'b1;
                    if (n == 4'd8) st <= S_CHECK;
                end
                S_CHECK: begin
                    if (!guard_ok) begin
                        dropped <= dropped + 1'b1;
                        st      <= S_IDLE;
                    end else begin
                        st   <= S_MUL;
                        step <= '0;
                        ph   <= '0;
                    end
                end
                S_MUL: begin
                    // ph 0: operands -> ma, mb; 1: product; 2: accumulate; 3: use the sum
                    ph <= ph + 1'b1;
                    if (ph == 2'd2) acc <= acc_new;
                    if (ph == 2'd3) begin
                        step <= step + 1'b1;
                        if (step == 5'd1) begin
                            area <= acc;
                            if (acc == 0 || (acc < 0 && cull) || (acc > 0 && bbox_empty)) begin
                                dropped <= dropped + 1'b1;
                                st      <= S_IDLE;
                            end else if (acc < 0) begin
                                // a back face drawn anyway: swap v1 and v2, and start again
                                for (int i = 0; i < 3; i++) begin
                                    w[3+i] <= w[6+i];
                                    w[6+i] <= w[3+i];
                                end
                                step <= '0;
                            end
                        end
                        for (int k = 0; k < 3; k++)
                            if (step == 5'(3 + 2*k)) e0[k] <= 32'(acc) - (tl[k] ? 32'd0 : 32'd1);
                        for (int j = 0; j < 4; j++) begin
                            if (step == 5'(9 + 4*j))  num[2*j]   <= 35'(acc);
                            if (step == 5'(11 + 4*j)) num[2*j+1] <= 35'(acc);
                            if (step == 5'(25 + 2*j))
                                pv[j] <= VW'(acc) + (VW'(A[j][0]) << F) + (VW'(1) << (F - 1));
                        end
                        if (step == 5'd23) st <= S_DIV;
                        if (step == 5'd31) st <= S_WRITE;
                    end
                end
                S_DIV:  st <= S_DIVW;
                S_DIVW: if (dbusy == '0) st <= S_MUL;
                S_WRITE: begin
                    if (cnt < (TA+1)'(MAX_TRIS)) cnt <= cnt + 1'b1;
                    else                         overflow <= 1'b1;
                    st <= S_IDLE;
                end
                default: st <= S_IDLE;
            endcase
            if (clear) begin                 // also abandons a triangle in flight
                st       <= S_IDLE;
                cnt      <= '0;
                dropped  <= '0;
                overflow <= 1'b0;
                cycles   <= '0;
            end
        end
    end

    // ---- the record ---------------------------------------------------------------------------
    assign t_we   = st == S_WRITE && cnt < (TA+1)'(MAX_TRIS);
    assign t_addr = cnt[TA-1:0];
    always_comb begin
        t_data.bx0 = bx0;
        t_data.bx1 = bx1;
        t_data.by0 = by0;
        t_data.by1 = by1;
        for (int k = 0; k < 3; k++) begin
            t_data.e0[k] = e0[k];
            t_data.ex[k] = ex[k];
            t_data.ey[k] = ey[k];
        end
        for (int j = 0; j < 4; j++) begin
            t_data.p[j]  = pv[j];
            t_data.gx[j] = gq[2*j];
            t_data.gy[j] = gq[2*j+1];
        end
    end
endmodule
