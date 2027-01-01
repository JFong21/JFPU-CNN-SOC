// Formal harness for rl_lane, one of the self-teaching game player's 64 lanes (rl/, guide 92).
// The lane is a 5-stage pipeline (read, multiply, product, write, activation) with its
// parameters in LUT RAM. The reference here is the same lane without a pipeline: each operation
// takes effect all at once, in the clock the lane writes it back (3 clocks after it arrives). For
// any operation stream (free inputs) that keeps the core's spacing rules (assumed below;
// rl_core's schedule keeps them and rl/dv checks the whole core bit for bit against the model),
// the pipelined lane is the reference, every clock:
//   p_tree   every output-layer product reaches the tree as the reference computes it
//   p_w ..   w, wt, g, dh and the activations equal the reference's (one parameter and one
//            activation slot, chosen and held by the solver, so any of them)
// Reading early (stage 1) and writing late (stage 4) only differs from the reference when an op
// reads what one of the 3 ops before it writes (4 for activations): the spacing rules.
// Products are XOR under RL_ALTOPS (routing, not arithmetic: the arithmetic is the model's).
module rl_lane_formal (
    input logic           clk,
    input logic           op_v,
    input rl_pkg::op_t    op,
    input logic [3:0]     ci,               // the parameter and activation slot compared (held)
    input logic [5:0]     ck
);
    import rl_pkg::*;
    logic rst_n = 1'b0;
    always_ff @(posedge clk) rst_n <= 1'b1;
    initial assume (!rst_n);
    logic [3:0] ci0;
    logic [5:0] ck0;
    always_ff @(posedge clk) begin ci0 <= ci; ck0 <= ck; end
    always_comb if (rst_n) assume (ci == ci0 && ck == ck0 && ci < 4'(NP));
    logic signed [33:0] tp;
    logic               tv;
    wire v = op_v && rst_n;
    rl_lane #(.LANE (0)) dut (.clk, .rst_n, .op_v (v), .op, .tp, .tv);

    always_comb if (v) begin
        assume (op.kind <= OP_INIT && op.idx < 4'(NP));
        assume (op.kind != OP_L1 || op.idx <= 4'd6);
        assume (!(op.kind inside {OP_L2, OP_DH, OP_G2}) || op.idx >= 4'd7);
        assume (op.kind != OP_G1 || op.idx <= 4'd6);
    end

    // ---- history of the last 4 ops, for the spacing rules ----------------------------------------
    logic  hv [1:4];
    op_t   ho [1:4];
    always_ff @(posedge clk) begin
        hv[1] <= v; ho[1] <= op;
        for (int i = 2; i <= 4; i++) begin hv[i] <= hv[i - 1]; ho[i] <= ho[i - 1]; end
    end
    initial for (int i = 1; i <= 4; i++) assume (!hv[i]);
    function automatic logic reads_w(input op_t o);
        return (o.kind inside {OP_L1, OP_L2, OP_DH} && !o.tgt) || o.kind inside {OP_UPD, OP_SYNC};
    endfunction
    always_comb if (v) for (int i = 1; i <= 4; i++) if (hv[i]) begin
        if (i <= 3) begin
            if (reads_w(op)) assume (!(ho[i].kind inside {OP_UPD, OP_INIT} && ho[i].idx == op.idx));
            if (op.kind inside {OP_L1, OP_L2, OP_DH} && op.tgt) assume (!(ho[i].kind == OP_SYNC && ho[i].idx == op.idx));
            if (op.kind == OP_UPD) assume (!(ho[i].kind inside {OP_G1, OP_G2} && ho[i].idx == op.idx));
            if (op.kind == OP_G1)  assume (!(ho[i].kind == OP_DH && ho[i].k[0] == op.k[0]));
        end
        if (op.kind inside {OP_L2, OP_DH, OP_G2}) assume (!(ho[i].kind == OP_L1 && ho[i].last && ho[i].k == op.k));
    end

    // ---- the reference: every op at once --------------------------------------------------------
    logic signed [23:0] rw  [NP];
    logic signed [15:0] rwt [NP];
    logic signed [35:0] rg  [NP];
    logic        [15:0] rhb [64];
    logic signed [16:0] rdh [2];
    logic signed [35:0] rz;
    // The lane and the reference start from the same state, any state (the memories are not
    // initialised; the solver picks them), so a short window of ops stands for the same window
    // anywhere in a long run. To keep that cheap, the ops use two activation slots, ck and the
    // slot of the other parity (the solver picks ck): only those two start equal.
    wire [5:0] ck2 = ck ^ 6'd1;
    always_comb if (!rst_n) begin
        for (int i = 0; i < NP; i++) assume (dut.w[i] == rw[i] && dut.wt[i] == rwt[i] && dut.g[i] == rg[i]);
        assume (dut.hb[ck] == rhb[ck] && dut.hb[ck2] == rhb[ck2]);
        assume (dut.dh[0] == rdh[0] && dut.dh[1] == rdh[1] && dut.z == rz);
    end
    always_comb if (v) assume (op.k == ck || op.k == ck2);
    function automatic logic signed [33:0] mul(input logic signed [16:0] a, input logic signed [17:0] b);
        return 34'(a) ^ 34'(b);
    endfunction
    wire  rv = hv[3];                       // the op the reference applies now: the one the lane
    op_t  ro;                               // writes back now (it arrived 3 clocks ago)
    assign ro = ho[3];
    logic signed [33:0] rp;                 // the op's product
    always_comb begin
        automatic logic signed [16:0] a;
        automatic logic signed [17:0] b;
        automatic logic [15:0] h = rhb[ro.k];
        case (ro.kind)
            OP_L1, OP_L2, OP_DH: a = ro.tgt ? 17'(rwt[ro.idx]) : 17'($signed(rw[ro.idx][23:8]));
            OP_G2:               a = 17'($signed(ro.e));
            default:             a = rdh[ro.k[0]];
        endcase
        case (ro.kind)
            OP_L2, OP_G2: b = $signed({2'b00, h});
            OP_DH:        b = 18'($signed(ro.e));
            default:      b = $signed(ro.x);
        endcase
        rp = mul(a, b);
    end
    logic signed [33:0] ref_tp;
    logic               ref_tv;
    initial ref_tv = 1'b0;
    always_ff @(posedge clk) begin
        ref_tv <= rv && ro.kind == OP_L2; ref_tp <= rp;
        if (rv) case (ro.kind)
            OP_L1: begin
                automatic logic signed [35:0] zs = ((ro.idx == 4'd0) ? 36'sd0 : rz) + 36'(rp);
                rz <= zs;
                if (ro.last) begin
                    automatic logic signed [35:0] r = (zs + 36'sd2048) >>> 12;
                    rhb[ro.k] <= (r < 36'sd0) ? 16'd0 : (r > 36'sd32767) ? 16'd32767 : r[15:0];
                end
            end
            OP_DH:   rdh[ro.k[0]] <= (rhb[ro.k] != 16'd0) ? 17'((36'(rp) + 36'sd2048) >>> 12) : 17'sd0;
            OP_G1, OP_G2: rg[ro.idx] <= rg[ro.idx] + 36'(rp);
            OP_UPD: begin
                automatic logic signed [35:0] del;
                automatic logic signed [36:0] d;
                case (ro.sh)
                    2'd0:    del = (rg[ro.idx] + 36'sd4096)  >>> 13;
                    2'd1:    del = (rg[ro.idx] + 36'sd8192)  >>> 14;
                    2'd2:    del = (rg[ro.idx] + 36'sd16384) >>> 15;
                    default: del = (rg[ro.idx] + 36'sd32768) >>> 16;
                endcase
                d = 37'(rw[ro.idx]) - 37'(del);
                rw[ro.idx] <= (d > 37'sd8388607) ? 24'sd8388607 : (d < -37'sd8388608) ? -24'sd8388608 : d[23:0];
                rg[ro.idx] <= '0;
            end
            OP_SYNC: rwt[ro.idx] <= $signed(rw[ro.idx][23:8]);
            OP_INIT: begin
                if (ro.lane == 6'd0) rw[ro.idx] <= ro.data;
                rg[ro.idx] <= '0;
            end
            default: ;
        endcase
    end

    // ---- the claims --------------------------------------------------------------------------
    always_comb if (rst_n) begin
        p_tree_v: assert (tv == ref_tv);
        if (tv) p_tree: assert (tp == ref_tp);
        // every clock: one parameter and one activation slot, chosen by the solver (so any of them)
        p_w:  assert (dut.w[ci] == rw[ci]);
        p_wt: assert (dut.wt[ci] == rwt[ci]);
        p_g:  assert (dut.g[ci] == rg[ci]);
        p_dh: assert (dut.dh[0] == rdh[0] && dut.dh[1] == rdh[1]);
        // the activation is written a stage later than the reference writes it
        if (!(hv[4] && ho[4].kind == OP_L1 && ho[4].last && ho[4].k == ck)) p_hb: assert (dut.hb[ck] == rhb[ck]);
        if (!(hv[4] && ho[4].kind == OP_L1 && ho[4].last && ho[4].k == ck2)) p_hb2: assert (dut.hb[ck2] == rhb[ck2]);
`ifdef COVER
        c_upd:  cover (rv && ro.kind == OP_UPD && ro.idx == ci && rg[ci] > 36'sd65536);
        c_sync: cover (rv && ro.kind == OP_SYNC && ro.idx == ci && rwt[ci] != $signed(rw[ci][23:8]));
        c_tree: cover (tv && tp != 34'sd0);
`endif
    end
endmodule
