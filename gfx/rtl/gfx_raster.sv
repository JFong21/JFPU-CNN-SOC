// Tile rasterizer. For each 32x32 tile of the 320x240 screen, in raster order: every triangle
// in the list, in list order, whose bounding box touches the tile is drawn into the tile's
// block RAM buffer ({RGB565, Z16} per pixel), one pixel per clock with a depth test. Then the
// tile goes to gfx_drain, which writes it to the framebuffer in DDR2 and clears it, while this
// block draws the next tile into the other buffer (ping-pong).
//
// Per triangle and tile:
//   check     one clock per triangle whose box misses the tile (the triangle RAM's address runs
//             one ahead while boxes miss)
//   prologue  the seven linear functions (three edges, Z, R, G, B) at the first pixel of the
//             box-tile overlap: base + 16 gX x + 16 gY y, two multipliers, 8 clocks
//   scan      every pixel of the overlap, row by row, stepping each function by one addition
// Pixel pipeline, one pixel per clock:
//   P0  inside = all three edges >= 0; Z, R, G, B = clamp(V >>> F); RGB888 -> RGB565
//   P1  read the tile buffer at the pixel (block RAM, registered output)
//   P2  write {colour, z} if inside and z < the stored z
// Two pixels of one triangle are never the same address, and the next triangle's first read
// is at least the prologue's 8 clocks after the last write, so the read-modify-write needs no
// forwarding.
module gfx_raster
    import gfx_pkg::*;
#(
    parameter int MAX_TRIS = 512,
    localparam int TA = $clog2(MAX_TRIS)
)(
    input  logic          clk,
    input  logic          rst_n,
    input  logic          start,            // render the list (count records)
    input  logic [TA:0]   count,
    output logic          busy,
    // triangle RAM read port (one clock latency)
    output logic [TA-1:0] t_addr,
    input  tri_t          t_q,
    // the tile buffer being drawn (b_sel)
    output logic          b_sel,
    output logic [9:0]    b_raddr,
    input  logic [31:0]   b_q,
    output logic          b_we,
    output logic [9:0]    b_waddr,
    output logic [31:0]   b_wdata,
    // gfx_drain
    output logic          d_start,
    output logic          d_clear,          // with d_start: clear both buffers (no DDR2 writes)
    output logic          d_buf,
    output logic [3:0]    d_tx,
    output logic [2:0]    d_ty,
    input  logic          d_busy,
    input  logic          wr_idle,          // every tile word has gone to the DDR2 bridge
    // statistics of the last render
    output logic [31:0]   pix_in,           // pixels inside a triangle (depth-tested)
    output logic [31:0]   pix_wr,           // pixels that passed and were written
    output logic [31:0]   cycles
);
    typedef enum logic [3:0] {R_IDLE, R_CLR, R_CLRW, R_TILE, R_RD, R_CHK, R_PRO, R_SCAN, R_TEND,
                              R_TDONE, R_FIN} st_t;
    st_t st;

    logic [3:0]    tx;
    logic [2:0]    ty;
    logic          buf_q;
    logic [TA-1:0] i;
    logic [3:0]    pc;                     // prologue clock
    logic [8:0]    xs, xe, x;
    logic [7:0]    ys, ye, y;
    logic [VW-1:0] rw [7], pv [7];         // the 7 functions at (xs, y) and at (x, y)

    // ---- the tile and the triangle in hand ----------------------------------------------------
    logic [8:0] tx0, tx1;
    logic [7:0] ty0, ty1;
    assign tx0 = {tx, 5'd0};
    assign tx1 = {tx, 5'd31};
    assign ty0 = {ty, 5'd0};
    assign ty1 = {ty, 5'd31};
    logic ovl;
    assign ovl = t_q.bx0 <= tx1 && t_q.bx1 >= tx0 && t_q.by0 <= ty1 && t_q.by1 >= ty0;

    logic last_tri;
    assign last_tri = (TA+1)'(i) + 1'b1 == count;

    // the RAM address runs one ahead while boxes miss
    assign t_addr = (st == R_CHK && !ovl && !last_tri) || st == R_TEND ? i + 1'b1 : i;

    // the 7 functions: base at pixel (0, 0) and steps per pixel (16 x the per-1/16-pixel slope)
    logic [VW-1:0] base [7], sx [7], sy [7];
    always_comb begin
        for (int k = 0; k < 3; k++) begin
            base[k] = VW'($signed(t_q.e0[k]));
            sx[k]   = VW'($signed(t_q.ex[k])) << 4;
            sy[k]   = VW'($signed(t_q.ey[k])) << 4;
        end
        for (int j = 0; j < 4; j++) begin
            base[3+j] = t_q.p[j];
            sx[3+j]   = t_q.gx[j] << 4;
            sy[3+j]   = t_q.gy[j] << 4;
        end
    end

    // prologue: f(xs, ys) = base + sx xs + sy ys, one function per clock, three clocks deep
    // (the function is picked a clock before its multiply: RAM -> 7:1 mux -> DSP missed 100 MHz)
    logic [VW-1:0] a_x, a_y, a_b, m_x, m_y, m_b;
    logic [2:0]    a_k, m_k;
    logic          a_v, m_v;
    always_ff @(posedge clk) begin
        a_v <= 1'b0;
        if (st == R_PRO && pc < 4'd7) begin
            a_x <= sx[pc[2:0]];
            a_y <= sy[pc[2:0]];
            a_b <= base[pc[2:0]];
            a_k <= pc[2:0];
            a_v <= 1'b1;
        end
        m_v <= a_v;
        if (a_v) begin
            m_x <= VW'(a_x * VW'(xs));
            m_y <= VW'(a_y * VW'(ys));
            m_b <= a_b;
            m_k <= a_k;
        end
    end

    // ---- pixel pipeline ---------------------------------------------------------------------------
    function automatic logic [15:0] clamp16(input logic [VW-1:0] v);
        return v[VW-1] ? 16'd0 : v[VW-2:F+16] != '0 ? 16'hFFFF : v[F+15:F];
    endfunction
    function automatic logic [7:0] clamp8(input logic [VW-1:0] v);
        return v[VW-1] ? 8'd0 : v[VW-2:F+8] != '0 ? 8'hFF : v[F+7:F];
    endfunction

    logic        p_v;                      // P0: a pixel this clock
    assign p_v = st == R_SCAN;

    logic        s1_v, s1_in, s2_v, s2_in;
    logic [9:0]  s1_a, s2_a;
    logic [15:0] s1_z, s2_z, s1_c, s2_c;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s1_v <= 1'b0;
            s2_v <= 1'b0;
        end else begin
            s1_v <= p_v;
            s2_v <= s1_v;
        end
    end
    always_ff @(posedge clk) begin
        logic [7:0] r, g, b;
        r     = clamp8(pv[4]);
        g     = clamp8(pv[5]);
        b     = clamp8(pv[6]);
        s1_in <= !pv[0][VW-1] && !pv[1][VW-1] && !pv[2][VW-1];
        s1_a  <= {y[4:0], x[4:0]};
        s1_z  <= clamp16(pv[3]);
        s1_c  <= {r[7:3], g[7:2], b[7:3]};
        s2_in <= s1_in;
        s2_a  <= s1_a;
        s2_z  <= s1_z;
        s2_c  <= s1_c;
    end
    assign b_raddr = s1_a;
    logic pass;
    assign pass    = s2_v && s2_in && s2_z < b_q[15:0];
    assign b_we    = pass;
    assign b_waddr = s2_a;
    assign b_wdata = {s2_c, s2_z};
    assign b_sel   = buf_q;

    // ---- control ------------------------------------------------------------------------------
    assign busy    = st != R_IDLE;
    assign d_start = st == R_CLR || (st == R_TDONE && !s1_v && !s2_v && !d_busy);
    assign d_clear = st == R_CLR;
    assign d_buf   = buf_q;
    assign d_tx    = tx;
    assign d_ty    = ty;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st     <= R_IDLE;
            tx     <= '0;
            ty     <= '0;
            buf_q  <= 1'b0;
            i      <= '0;
            pc     <= '0;
            xs     <= '0; xe <= '0; x <= '0;
            ys     <= '0; ye <= '0; y <= '0;
            pix_in <= '0;
            pix_wr <= '0;
            cycles <= '0;
            for (int k = 0; k < 7; k++) begin
                rw[k] <= '0;
                pv[k] <= '0;
            end
        end else begin
            if (st != R_IDLE) cycles <= cycles + 1'b1;
            if (s2_v && s2_in) pix_in <= pix_in + 1'b1;
            if (pass)          pix_wr <= pix_wr + 1'b1;
            if (m_v) begin
                rw[m_k] <= m_b + m_x + m_y;
                pv[m_k] <= m_b + m_x + m_y;
            end
            case (st)
                R_IDLE: if (start) begin
                    st     <= R_CLR;
                    pix_in <= '0;
                    pix_wr <= '0;
                    cycles <= '0;
                end
                R_CLR:  st <= R_CLRW;                 // d_start, d_clear
                R_CLRW: if (!d_busy) begin
                    st    <= R_TILE;
                    tx    <= '0;
                    ty    <= '0;
                    buf_q <= 1'b0;
                end
                R_TILE: begin
                    i  <= '0;
                    st <= count == '0 ? R_TDONE : R_RD;
                end
                R_RD:   st <= R_CHK;                  // t_q = record i next clock
                R_CHK: begin
                    if (ovl) begin
                        xs <= t_q.bx0 > tx0 ? t_q.bx0 : tx0;
                        xe <= t_q.bx1 < tx1 ? t_q.bx1 : tx1;
                        ys <= t_q.by0 > ty0 ? t_q.by0 : ty0;
                        ye <= t_q.by1 < ty1 ? t_q.by1 : ty1;
                        pc <= '0;
                        st <= R_PRO;
                    end else if (last_tri) begin
                        st <= R_TDONE;
                    end else begin
                        i  <= i + 1'b1;               // t_addr already asked for i + 1
                    end
                end
                R_PRO: begin
                    x  <= xs;
                    y  <= ys;
                    pc <= pc + 1'b1;
                    if (pc == 4'd8) st <= R_SCAN;     // the last function lands at the end of pc 8
                end
                R_SCAN: begin
                    if (x == xe) begin
                        if (y == ye) begin
                            st <= R_TEND;
                        end else begin
                            y <= y + 1'b1;
                            x <= xs;
                            for (int k = 0; k < 7; k++) begin
                                rw[k] <= rw[k] + sy[k];
                                pv[k] <= rw[k] + sy[k];
                            end
                        end
                    end else begin
                        x <= x + 1'b1;
                        for (int k = 0; k < 7; k++) pv[k] <= pv[k] + sx[k];
                    end
                end
                R_TEND: begin
                    if (last_tri) begin
                        st <= R_TDONE;
                    end else begin
                        i  <= i + 1'b1;               // t_addr asked for i + 1 this clock
                        st <= R_CHK;
                    end
                end
                R_TDONE: begin
                    // the last write has landed and the drain took the other buffer: hand this
                    // one over (d_start) and go on to the next tile in the other buffer
                    if (!s1_v && !s2_v && !d_busy) begin
                        buf_q <= !buf_q;
                        if (tx == 4'(TILES_X - 1)) begin
                            tx <= '0;
                            if (ty == 3'(TILES_Y - 1)) st <= R_FIN;
                            else begin
                                ty <= ty + 1'b1;
                                st <= R_TILE;
                            end
                        end else begin
                            tx <= tx + 1'b1;
                            st <= R_TILE;
                        end
                    end
                end
                R_FIN: if (!d_busy && !d_start && wr_idle) st <= R_IDLE;
                default: st <= R_IDLE;
            endcase
        end
    end
endmodule
