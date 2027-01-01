// Formal harness for rl_game, the paddle game of the self-teaching game player (rl/, guide 92).
// For any sequence of loads, seeds, steps and actions (all free inputs), from reset:
//   p_field   the ball stays on the field (x 0..159, y 0..112 in steps of 4, and never on the paddle
//             row going down: that step is already a hit or a miss), vx is never 0 and
//             at most 6, the paddle's centre stays in 8..152 and even
//   p_reward  a step's reward is -1, 0 or +1 and done is exactly the -1; a hit leaves the ball on
//             the paddle row going up, a miss serves a new ball from the top going down, x 8..151
//   p_rule    a hit exactly when the ball reaches the paddle row within 9 pixels of the paddle's
//             centre, a miss exactly when it reaches the row outside that
//   p_clock   steps since the last reward: (112 - y) / 4 going up, y / 4 or 28 + y / 4 going down,
//             so there is a reward at least every 56 steps (the learner's horizon never runs away)
// The RTL is the same module the learner and the screen use; rl/model/rl_game.py is its spec and
// rl/dv tests compare them step for step. Here the claims hold for every reachable state (k-induction).
module rl_game_formal (
    input logic        clk,
    input logic        load,
    input logic [31:0] seed,
    input logic        step,
    input logic [1:0]  a
);
    import rl_pkg::*;
    logic rst_n = 1'b0;
    always_ff @(posedge clk) rst_n <= 1'b1;
    st_t st;
    logic signed [1:0] rew;
    logic done;
    rl_game dut (.clk, .rst_n, .load (load && rst_n), .seed, .step (step && rst_n && !load), .a, .st, .rew, .done);

    wire [7:0]        bx = st[7:0];
    wire [6:0]        by = st[14:8];
    wire signed [3:0] vx = st[18:15];
    wire              vdown = st[19];
    wire [7:0]        cx = st[27:20];
    logic [6:0] cnt;                        // steps since a load or the last reward
    logic       stepped;
    always_ff @(posedge clk) begin
        if (!rst_n || load) cnt <= '0;
        else if (step) cnt <= (dut.rew_n != 2'sd0) ? 7'd0 : cnt + 7'd1;
        stepped <= rst_n && step && !load;
    end
    initial assume (!rst_n);
    // where the step lands, worked out here from the state before it (independently of the RTL):
    // on the paddle row, and within 9 pixels of the paddle's new centre
    logic on_row, in_reach;
    always_ff @(posedge clk) if (step) begin
        automatic int c = int'(cx) + ((a == 2'd0) ? -2 : (a == 2'd2) ? 2 : 0);
        automatic int x = int'(bx) + int'(vx);
        automatic int y = int'(by) + (vdown ? 4 : -4);
        if (c < 8) c = 8;
        if (c > 152) c = 152;
        if (x < 0) x = -x; else if (x > 159) x = 318 - x;
        if (y <= 0) y = -y;
        on_row   <= y >= 112;
        in_reach <= (x - c <= 9) && (c - x <= 9);
    end

    always_comb if (rst_n) begin
        p_field_x:  assert (bx <= 8'd159);
        p_field_y:  assert (by <= 7'd112 && by[1:0] == 2'd0 && (!vdown || by <= 7'd108));
        p_field_vx: assert (vx != 4'sd0 && vx <= 4'sd6 && vx >= -4'sd6);
        p_field_cx: assert (cx >= 8'd8 && cx <= 8'd152 && !cx[0]);
        p_clock:    assert (vdown ? (cnt == 7'(by >> 2) || cnt == 7'd28 + 7'(by >> 2)) : cnt == 7'((7'd112 - by) >> 2));
        p_clock56:  assert (cnt <= 7'd56);
        if (stepped) begin
            p_reward:   assert (rew != -2'sd2 && done == (rew == -2'sd1));
            p_hit:      assert (rew != 2'sd1 || (by == 7'd112 && !vdown));
            p_rule:     assert ((rew == 2'sd1) == (on_row && in_reach) && (rew == -2'sd1) == (on_row && !in_reach));
            p_serve:    assert (rew != -2'sd1 || (by == 7'd0 && vdown && bx >= 8'd8 && bx <= 8'd151));
        end
`ifdef COVER
        c_hit:   cover (stepped && rew == 2'sd1 && vx == 4'sd6);
        c_miss:  cover (stepped && rew == -2'sd1 && cx == 8'd8);
        c_long:  cover (cnt == 7'd40 && vdown);      // a hit, up to the top and 12 steps down
`endif
    end
endmodule
