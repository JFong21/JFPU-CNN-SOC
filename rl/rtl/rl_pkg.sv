// Shared constants and functions of the self-teaching game player (rl/). The spec is
// rl/model/rl_game.py (the game) and rl/model/rl_model.py (the learner); the names match.
package rl_pkg;
    // ---- the game ----------------------------------------------------------------------------
    localparam int W = 160, H = 120, PY = 112, PW = 16, PS = 2, VY = 4;
    localparam int HALF = PW / 2;
    localparam int CX_MIN = HALF, CX_MAX = W - HALF;

    // ---- the learner -------------------------------------------------------------------------
    localparam int NH       = 64;            // hidden units = lanes
    localparam int NB       = 32;            // minibatch
    localparam int NP       = 10;            // parameters a lane holds: W1[0..5], b1, W2[0..2]
    localparam int REPLAY_L = 14;            // replay memory 2^14 entries
    localparam int LR0      = 4;             // learning rate 2^-LR0 at first ...
    localparam int LR_STEP  = 17;            // ... halving every 2^17 decisions ...
    localparam int LR_END   = 7;             // ... down to 2^-7
    localparam int GSH      = 5;             // gamma = 1 - 2^-5
    localparam int TARGET_L = 10;            // target network copy every 2^10 decisions
    localparam int WARMUP   = 1024;
    localparam int EPS_MIN  = 2048;          // /65536
    localparam int SKIP     = 4;
    localparam int EXAM_L   = 11;            // an exam every 2^11 decisions ...
    localparam int EXAM_LEN = 1024;          // ... of 1024 greedy decisions ...
    localparam logic [31:0] EXAM_SEED = 32'h5EED;   // ... on the same game

    // ---- the lanes' operations (rl_lane.sv) ------------------------------------------------------
    typedef enum logic [3:0] {
        OP_NOP  = 4'd0,
        OP_L1   = 4'd1,    // z (+)= W[idx] * x           (idx 0..6; 6 = bias, x = 4096); last: h -> hb[k]
        OP_L2   = 4'd2,    // tree <- W[idx] * hb[k]      (idx 7..9)
        OP_DH   = 4'd3,    // dh[k&1] = hb[k] > 0 ? round(W[idx] * e >> 12) : 0
        OP_G2   = 4'd4,    // g[idx] += e * hb[k]
        OP_G1   = 4'd5,    // g[idx] += dh[k&1] * x       (idx 0..6)
        OP_UPD  = 4'd6,    // w[idx] = sat24(w[idx] - round(g[idx] >> (13 + sh))); g[idx] = 0
        OP_SYNC = 4'd7,    // wt[idx] = w[idx] >> 8
        OP_INIT = 4'd8     // w[idx] = data in lane `lane`; g[idx] = 0 in every lane
    } op_e;
    typedef struct packed {
        op_e                kind;
        logic [3:0]         idx;
        logic [5:0]         k;         // sample slot 0..31, 32 = a single forward pass
        logic               tgt;       // L1/L2: the target network's weights
        logic               last;      // L1: the last term (the bias): make h
        logic signed [17:0] x;         // L1/G1: the input
        logic signed [13:0] e;         // DH/G2: the error
        logic [1:0]         sh;        // UPD: shift 13 + sh
        logic [23:0]        data;      // INIT
        logic [5:0]         lane;      // INIT
    } op_t;
    // issue (cycle c) -> the bus register -> S1 .. S4: a lane's S4 result is seen from c + 5
    localparam int LANE_LAT = 5;       // issue to the tree input register
    localparam int TREE_LAT = 6;       // tree input register to the sum

    // a packed game state: bx 8 | by 7 | vx 4 (signed) | vy 1 (1 = down) | cx 8
    typedef logic [27:0] st_t;

    function automatic logic [31:0] xorshift32(input logic [31:0] s);
        logic [31:0] a;
        a = s ^ (s << 13);
        a = a ^ (a >> 17);
        return a ^ (a << 5);
    endfunction

    // the four xorshift32 seeds (init, act, replay, game) from a 16-bit seed (rl_model.seeds)
    function automatic logic [31:0] seed_of(input logic [15:0] s, input logic [1:0] k);
        logic [31:0] v;
        v = {s, 16'(16'h1D2B + 16'h3C6F * 16'(k))};
        return (v == 32'd0) ? 32'd1 : v;
    endfunction

    // the network's input i (0..5; 6 = the bias input, 1.0) of a packed state, Q.12
    function automatic logic signed [17:0] feat(input st_t s, input logic [2:0] i);
        logic signed [17:0] bx, by, vx, vy, cx;
        bx = 18'(s[7:0]);
        by = 18'(s[14:8]);
        vx = 18'($signed(s[18:15]));
        vy = s[19] ? 18'sd4 : -18'sd4;
        cx = 18'(s[27:20]);
        case (i)
            3'd0:    return (bx - 18'sd80) <<< 5;
            3'd1:    return (by - 18'sd56) <<< 6;
            3'd2:    return vx <<< 9;
            3'd3:    return vy <<< 9;
            3'd4:    return (cx - 18'sd80) <<< 5;
            3'd5:    return (bx - cx) <<< 5;
            default: return 18'sd4096;
        endcase
    endfunction
endpackage
