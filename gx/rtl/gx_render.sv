// The renderer: once armed (each frame, when the projection is in), it takes the next whole pass of
// the engine's star stream and draws every star the projection puts on the screen into the
// framebuffer as {colour, 15} (gx_model.project and render), a star a clock:
//   1 operands   2 products (five DSPs)   3 u = r00 x + r01 y, v = r10 x + r11 y
//   4 u -= ou, v += r12 z   5 v -= ov   6 sx = 160 + u >> 26, sy = 119 - v >> 26, on screen?
//   7 the address sy 320 + sx and the write
// A pass started over (the star count set mid-pass) just draws again from its first star.
module gx_render import gx_pkg::*; (
    input  logic        clk,
    input  logic        rst_n,
    input  jb_t         rs,
    input  logic signed [24:0] r00, r01, r10, r11, r12,
    input  logic signed [42:0] ou, ov,
    input  logic        arm,
    output logic        busy,              // armed or drawing
    output logic [31:0] frames,            // passes drawn
    output logic        fb_we,
    output logic [16:0] fb_addr,
    output logic [5:0]  fb_d
);
    typedef enum logic [1:0] {D_IDLE, D_ARMED, D_CAP} dst_t;
    dst_t st;
    wire  take = rs.r && (st == D_CAP || (st == D_ARMED && rs.first));
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= D_IDLE; frames <= '0;
        end else begin
            if (arm && st == D_IDLE) st <= D_ARMED;
            if (take) begin
                st <= D_CAP;
                if (rs.last) begin st <= D_IDLE; frames <= frames + 1'b1; end
            end
        end
    end
    assign busy = st != D_IDLE;

    logic [6:0] v;                         // valid beside the stages
    logic [1:0] c [7];
    logic signed [PB-1:0] x1, y1, z1;
    logic signed [42:0] m00, m01, m10, m11, m12, m12b;
    logic signed [44:0] u3, v3, u4, v4, u5, v5;
    logic signed [19:0] sx, sy;
    logic on;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) v <= '0;
        else        v <= {v[5:0], take};
    always_ff @(posedge clk) begin
        c[0] <= rs.c;
        for (int s = 1; s < 7; s++) c[s] <= c[s-1];
        x1 <= signed'(rs.x); y1 <= signed'(rs.y); z1 <= signed'(rs.z);         // 1
        m00 <= r00 * x1; m01 <= r01 * y1;                                      // 2
        m10 <= r10 * x1; m11 <= r11 * y1; m12 <= r12 * z1;
        u3 <= 45'(m00) + 45'(m01); v3 <= 45'(m10) + 45'(m11); m12b <= m12;     // 3
        u4 <= u3 - 45'(ou); v4 <= v3 + 45'(m12b);                              // 4
        u5 <= u4; v5 <= v4 - 45'(ov);                                          // 5
        sx <= 20'sd160 + 20'(u5 >>> 26);                                       // 6
        sy <= 20'sd119 - 20'(v5 >>> 26);
        fb_addr <= 17'(sy) * 17'd320 + 17'(sx);                                // 7
        fb_d <= {c[5], 4'hF};
        fb_we <= v[5] && sx >= 0 && sx < 20'sd320 && sy >= 0 && sy < 20'sd240;
    end
endmodule
