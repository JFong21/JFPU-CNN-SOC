// DETECT: Harris corners in the half-size picture, one pixel a clock in raster order (160x120),
// and the strongest corner of each 20x20 cell (vs_model.harris / detect).
//
//   gx, gy  Sobel 3x3, divided by 4 (rounded down)
//   S       5x5 box sums of gx*gx, gy*gy, gx*gy, divided by 16 (a, b, c)
//   R       a*b - c*c - (a+b)^2/16
//
// A free-running pipeline: every stage carries a valid bit and the pixel's place. Two line
// buffers, each read one clock and written back the next at the same column (the column comes
// round again only 160 clocks later): pixels (the two rows above, 16 bits) and gradient products
// (the four rows above, 196 bits). The cell bests are kept for the 8 cells of the current band
// of cells and handed out (fl_we) after the band's last row, all 8 at once.
module vs_harris import vs_pkg::*; (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        start,        // a new picture follows
    input  logic        pv,
    input  logic [7:0]  pd,
    output logic        fl_we,        // a band of cells is done
    output logic [2:0]  fl_band,
    output logic [7:0]  fl_v,
    output logic [7:0]  fl_x [8],
    output logic [6:0]  fl_y [8],
    output logic        done          // the last band has been handed out
);
    // ---- stage 0: place, pixel line buffer read -----------------------------------------------
    logic [7:0] x;
    logic [6:0] y;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin x <= '0; y <= '0; end
        else if (start) begin x <= '0; y <= '0; end
        else if (pv) begin
            if (x == 8'(HW - 1)) begin x <= '0; y <= y + 1'b1; end
            else x <= x + 1'b1;
        end
    end
    logic        v1;
    logic [7:0]  x1, p1;
    logic [6:0]  y1;
    logic [15:0] lb_rd;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin v1 <= 1'b0; x1 <= '0; y1 <= '0; p1 <= '0; end
        else begin v1 <= pv && !start; x1 <= x; y1 <= y; p1 <= pd; end
    end
    /* verilator lint_off UNUSEDSIGNAL */
    logic [15:0] lb_rd_a;
    /* verilator lint_on UNUSEDSIGNAL */
    // {row y-2, row y-1} at each column; written back shifted with the new pixel
    vs_ram #(.W (16), .D (HW)) u_lbp (.clk, .a_we (v1), .a_addr (x1), .a_wd ({lb_rd[7:0], p1}), .a_rd (lb_rd_a),
                                      .b_addr (x), .b_rd (lb_rd));

    // ---- stage 1 -> 2: columns, Sobel ------------------------------------------------------------
    logic [7:0] c0t, c0m, c0b, c1t, c1b, c2t, c2m, c2b;     // columns x (newest), x-1, x-2
    logic        v2;
    logic [7:0]  gc2;                 // gradient's column, row
    logic [6:0]  gr2;
    logic signed [8:0] gx2, gy2;
    always_comb begin
        c0t = lb_rd[15:8]; c0m = lb_rd[7:0]; c0b = p1;
    end
    logic [7:0] q1t, q1m, q1b, q2t, q2m, q2b;
    always_ff @(posedge clk) begin
        if (v1) begin
            q1t <= c0t; q1m <= c0m; q1b <= c0b;
            q2t <= q1t; q2m <= q1m; q2b <= q1b;
        end
    end
    assign c1t = q1t; assign c1b = q1b;
    assign c2t = q2t; assign c2m = q2m; assign c2b = q2b;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [7:0] c1m_unused;
    assign c1m_unused = q1m;
    /* verilator lint_on UNUSEDSIGNAL */
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin v2 <= 1'b0; gc2 <= '0; gr2 <= '0; gx2 <= '0; gy2 <= '0; end
        else begin
            automatic logic signed [11:0] sx, sy;
            sx = (12'(c0t) + 12'({c0m, 1'b0}) + 12'(c0b)) - (12'(c2t) + 12'({c2m, 1'b0}) + 12'(c2b));
            sy = (12'(c2b) + 12'({c1b, 1'b0}) + 12'(c0b)) - (12'(c2t) + 12'({c1t, 1'b0}) + 12'(c0t));
            v2  <= v1 && x1 >= 8'd2 && y1 >= 7'd2;
            gc2 <= x1 - 8'd1;
            gr2 <= y1 - 7'd1;
            gx2 <= 9'(sx >>> 2);
            gy2 <= 9'(sy >>> 2);
        end
    end

    // ---- stage 3: products; product line buffer read --------------------------------------------
    logic        v3;
    logic [7:0]  gc3;
    logic [6:0]  gr3;
    logic [15:0] xx3, yy3;
    logic signed [16:0] xy3;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin v3 <= 1'b0; gc3 <= '0; gr3 <= '0; xx3 <= '0; yy3 <= '0; xy3 <= '0; end
        else begin
            v3  <= v2; gc3 <= gc2; gr3 <= gr2;
            xx3 <= 16'(gx2 * gx2);
            yy3 <= 16'(gy2 * gy2);
            xy3 <= 17'(gx2 * gy2);
        end
    end
    localparam int PW = 16 + 16 + 17;             // one row of products
    logic [4*PW-1:0] pl_rd;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [4*PW-1:0] pl_rd_a;
    /* verilator lint_on UNUSEDSIGNAL */
    logic [PW-1:0] cur3;
    assign cur3 = {xx3, yy3, xy3};
    // rows gr-1 .. gr-4 (newest in the low bits)
    vs_ram #(.W (4 * PW), .D (HW)) u_lbg (.clk, .a_we (v3), .a_addr (gc3), .a_wd ({pl_rd[3*PW-1:0], cur3}),
                                         .a_rd (pl_rd_a), .b_addr (gc2), .b_rd (pl_rd));

    // ---- stage 4: vertical 5-sums -------------------------------------------------------------------
    logic        v4;
    logic [7:0]  gc4;
    logic [6:0]  gr4;
    logic [18:0] vxx4, vyy4;
    logic signed [19:0] vxy4;
    function automatic logic [PW-1:0] row(input logic [4*PW-1:0] r, input int k);
        return r[k*PW +: PW];
    endfunction
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin v4 <= 1'b0; gc4 <= '0; gr4 <= '0; vxx4 <= '0; vyy4 <= '0; vxy4 <= '0; end
        else begin
            automatic logic [18:0] sxx = 19'(xx3);
            automatic logic [18:0] syy = 19'(yy3);
            automatic logic signed [19:0] sxy = 20'(xy3);
            for (int k = 0; k < 4; k++) begin
                automatic logic [PW-1:0] rr = row(pl_rd, k);
                sxx = sxx + 19'(rr[PW-1 -: 16]);
                syy = syy + 19'(rr[PW-17 -: 16]);
                sxy = sxy + 20'($signed(rr[16:0]));
            end
            v4 <= v3; gc4 <= gc3; gr4 <= gr3;
            vxx4 <= sxx; vyy4 <= syy; vxy4 <= sxy;
        end
    end

    // ---- stage 5: horizontal 5-sums (box centre: column gc-2, row gr-2) ----------------------------
    logic [18:0] hxx [4];
    logic [18:0] hyy [4];
    logic signed [19:0] hxy [4];
    logic        v5;
    logic [7:0]  bc5;
    logic [6:0]  br5;
    logic [20:0] sxx5, syy5;
    logic signed [21:0] sxy5;
    always_ff @(posedge clk) begin
        if (v4) begin
            hxx[0] <= vxx4; hyy[0] <= vyy4; hxy[0] <= vxy4;
            for (int k = 1; k < 4; k++) begin hxx[k] <= hxx[k-1]; hyy[k] <= hyy[k-1]; hxy[k] <= hxy[k-1]; end
        end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin v5 <= 1'b0; bc5 <= '0; br5 <= '0; sxx5 <= '0; syy5 <= '0; sxy5 <= '0; end
        else begin
            v5  <= v4 && gc4 >= 8'(HMIN_X + 2) && gc4 <= 8'(HMAX_X + 2) && gr4 >= 7'(HMIN_Y + 2) && gr4 <= 7'(HMAX_Y + 2);
            bc5 <= gc4 - 8'd2;
            br5 <= gr4 - 7'd2;
            sxx5 <= 21'(vxx4) + 21'(hxx[0]) + 21'(hxx[1]) + 21'(hxx[2]) + 21'(hxx[3]);
            syy5 <= 21'(vyy4) + 21'(hyy[0]) + 21'(hyy[1]) + 21'(hyy[2]) + 21'(hyy[3]);
            sxy5 <= 22'(vxy4) + 22'(hxy[0]) + 22'(hxy[1]) + 22'(hxy[2]) + 22'(hxy[3]);
        end
    end

    // ---- stages 6, 7: the response ----------------------------------------------------------------
    logic        v6, v7;
    logic [7:0]  bc6, bc7;
    logic [6:0]  br6, br7;
    logic [33:0] ab6;
    logic [35:0] cc6;
    logic [35:0] tt6;
    logic signed [39:0] r7;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin v6 <= 1'b0; bc6 <= '0; br6 <= '0; ab6 <= '0; cc6 <= '0; tt6 <= '0; end
        else begin
            automatic logic [16:0] a = sxx5[20:4];
            automatic logic [16:0] b = syy5[20:4];
            automatic logic signed [17:0] c = 18'(sxy5 >>> 4);
            automatic logic [17:0] t = 18'(a) + 18'(b);
            v6 <= v5; bc6 <= bc5; br6 <= br5;
            ab6 <= 34'(a) * 34'(b);
            cc6 <= 36'(c * c);
            tt6 <= 36'(t) * 36'(t);
        end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin v7 <= 1'b0; bc7 <= '0; br7 <= '0; r7 <= '0; end
        else begin
            v7 <= v6; bc7 <= bc6; br7 <= br6;
            r7 <= 40'(ab6) - 40'(cc6) - 40'(tt6 >> 4);
        end
    end

    // ---- stage 8: cell bests ------------------------------------------------------------------------
    logic signed [39:0] best [8];
    logic [7:0]  bx [8];
    logic [6:0]  by [8];
    logic [7:0]  bv;
    logic [2:0]  cx7;
    logic        last7;
    always_comb begin
        cx7 = 3'((bc7 >= 8'd20) + (bc7 >= 8'd40) + (bc7 >= 8'd60) + (bc7 >= 8'd80) +
                 (bc7 >= 8'd100) + (bc7 >= 8'd120) + (bc7 >= 8'd140));
        last7 = bc7 == 8'(HMAX_X) && (br7 == 7'd19 || br7 == 7'd39 || br7 == 7'd59 || br7 == 7'd79 ||
                                      br7 == 7'd99 || br7 == 7'(HMAX_Y));
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int k = 0; k < 8; k++) begin best[k] <= RTHR; bx[k] <= '0; by[k] <= '0; end
            bv <= '0; fl_we <= 1'b0; fl_band <= '0; fl_v <= '0; done <= 1'b0;
            for (int k = 0; k < 8; k++) begin fl_x[k] <= '0; fl_y[k] <= '0; end
        end else begin
            automatic logic signed [39:0] nb [8];
            automatic logic [7:0] nx [8];
            automatic logic [6:0] ny [8];
            automatic logic [7:0] nv;
            for (int k = 0; k < 8; k++) begin nb[k] = best[k]; nx[k] = bx[k]; ny[k] = by[k]; end
            nv = bv;
            fl_we <= 1'b0;
            if (start) done <= 1'b0;
            if (v7 && r7 > best[cx7]) begin
                nb[cx7] = r7; nx[cx7] = bc7; ny[cx7] = br7; nv[cx7] = 1'b1;
            end
            if (v7 && last7) begin
                fl_we <= 1'b1;
                fl_band <= 3'(br7 / 7'd20);
                fl_v <= nv;
                for (int k = 0; k < 8; k++) begin fl_x[k] <= nx[k]; fl_y[k] <= ny[k]; end
                for (int k = 0; k < 8; k++) begin nb[k] = RTHR; nv[k] = 1'b0; end
                if (br7 == 7'(HMAX_Y)) done <= 1'b1;
            end
            if (start) begin
                for (int k = 0; k < 8; k++) nb[k] = RTHR;
                nv = '0;
            end
            for (int k = 0; k < 8; k++) begin best[k] <= nb[k]; bx[k] <= nx[k]; by[k] <= ny[k]; end
            bv <= nv;
        end
    end
endmodule
