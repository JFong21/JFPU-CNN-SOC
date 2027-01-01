// The paddle game (rl/model/rl_game.py, the spec): one game step a clock when step is high.
//   load   start a game: rng = seed (0 -> 1), paddle centred, a ball served
//   step   move: the paddle by action a (0 left, 1 stay, 2 right), the ball by (vx, vy), walls,
//          then at the paddle row a hit (rew +1, back up, vx by where it landed) or a miss (rew -1,
//          done, a new ball served from the top at a random x and vx)
// st is the packed state (rl_pkg::st_t); rew/done are the last step's, valid the clock after.
module rl_game import rl_pkg::*; (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        load,
    input  logic [31:0] seed,
    input  logic        step,
    input  logic [1:0]  a,
    output st_t         st,
    output logic signed [1:0] rew,
    output logic        done
);
    logic [7:0]        bx, cx;
    logic [6:0]        by;
    logic signed [3:0] vx;
    logic              vdown;
    logic [31:0]       rng;
    assign st = {cx, vdown, vx, by, bx};

    // a serve from the next random number r
    function automatic logic [7:0] serve_x(input logic [31:0] r);
        return 8'(8 + ((32'(r[15:0]) * 32'd144) >> 16));
    endfunction
    function automatic logic signed [3:0] serve_vx(input logic [31:0] r);
        logic [3:0] i;
        i = 4'((32'(r[31:16]) * 32'd12) >> 16);
        return (i < 4'd6) ? 4'($signed({1'b0, i}) - 5'sd6) : 4'($signed({1'b0, i}) - 5'sd5);
    endfunction
    function automatic logic [2:0] mag(input logic [3:0] o);
        case (o)
            4'd0, 4'd1: return 3'd1;
            4'd2, 4'd3: return 3'd2;
            4'd4:       return 3'd3;
            4'd5, 4'd6: return 3'd4;
            4'd7, 4'd8: return 3'd5;
            default:    return 3'd6;
        endcase
    endfunction

    // ---- one step, combinational ---------------------------------------------------------------
    logic [31:0]       rng_n;
    logic [7:0]        cx_n, bx_n;
    logic [6:0]        by_n;
    logic signed [3:0] vx_n;
    logic              vdown_n;
    logic signed [1:0] rew_n;
    always_comb begin
        automatic logic signed [9:0] c, x, y, off, ao;
        automatic logic [2:0]        m = 3'd0;
        c = $signed({2'b0, cx}) + ((a == 2'd0) ? -10'sd2 : (a == 2'd2) ? 10'sd2 : 10'sd0);
        if (c < 10'sd8)   c = 10'sd8;
        if (c > 10'sd152) c = 10'sd152;
        cx_n = c[7:0];
        vx_n = vx; vdown_n = vdown;
        x = $signed({2'b0, bx}) + 10'(vx);
        y = $signed({3'b0, by}) + (vdown ? 10'sd4 : -10'sd4);
        if (x < 10'sd0) begin
            x = -x; vx_n = -vx;
        end else if (x > 10'sd159) begin
            x = 10'sd318 - x; vx_n = -vx;
        end
        if (y <= 10'sd0) begin
            y = -y; vdown_n = 1'b1;
        end
        bx_n = x[7:0]; by_n = y[6:0];
        rew_n = 2'sd0; rng_n = rng;
        off = x - c;
        ao = (off < 0) ? -off : off;
        if (y >= 10'sd112) begin
            if (ao <= 10'sd9) begin
                rew_n = 2'sd1;
                m = mag(ao[3:0]);
                if (off > 10'sd0)      vx_n = $signed({1'b0, m});
                else if (off < 10'sd0) vx_n = -$signed({1'b0, m});
                by_n = 7'(10'sd224 - y);
                vdown_n = 1'b0;
            end else begin
                rew_n = -2'sd1;
                rng_n = xorshift32(rng);
                bx_n = serve_x(rng_n);
                vx_n = serve_vx(rng_n);
                by_n = 7'd0;
                vdown_n = 1'b1;
            end
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bx <= 8'd80; by <= '0; vx <= 4'sd1; vdown <= 1'b1; cx <= 8'd80; rng <= 32'd1;
            rew <= '0; done <= 1'b0;
        end else if (load) begin
            automatic logic [31:0] r = xorshift32((seed == 32'd0) ? 32'd1 : seed);
            rng <= r; cx <= 8'd80; bx <= serve_x(r); vx <= serve_vx(r); by <= '0; vdown <= 1'b1;
            rew <= '0; done <= 1'b0;
        end else if (step) begin
            rng <= rng_n; cx <= cx_n; bx <= bx_n; by <= by_n; vx <= vx_n; vdown <= vdown_n;
            rew <= rew_n; done <= rew_n == -2'sd1;
        end
    end
endmodule
