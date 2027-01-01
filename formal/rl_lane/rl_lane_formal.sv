// Formal harness for rl_lane, one of the self-teaching game player's 64 lanes (rl/, guide 92).
// The lane is a 5-stage pipeline (read, multiply, product, write, activation) with its
// parameters in LUT RAM. The reference here is the same lane without a pipeline: each operation
// takes effect the clock it arrives. For any operation stream (free inputs) that keeps the core's
// spacing rules (assumed below; rl_core's schedule is built to keep them and rl/dv checks it
// bit for bit against the model), the pipelined lane is the reference:
//   p_tree   every L2 product reaches the tree, 4 clocks later, as the reference computes it
//   p_state  whenever nothing is in flight, every w, wt, g, dh and hb entry equals the reference's
//            (one entry of each, chosen and held by the solver, so any of them)
// Products are XOR under RL_ALTOPS (routing, not arithmetic: the arithmetic is the model's).
// Spacing rules (clocks between an op writing a thing and one reading it): w, wt, g, dh: 4;
// hb: 5 (the activation is one stage later).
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
    initial begin
        for (int i = 0; i < NP; i++) begin rw[i] = '0; rwt[i] = '0; rg[i] = '0; end
        for (int i = 0; i < 64; i++) rhb[i] = '0;
        rdh[0] = '0; rdh[1] = '0; rz = '0;
    end
    function automatic logic signed [33:0] mul(input logic signed [16:0] a, input logic signed [17:0] b);
        return 34'(a) ^ 34'(b);
    endfunction
    logic signed [33:0] rp;                 // the op's product
    always_comb begin
        automatic logic signed [16:0] a;
        automatic logic signed [17:0] b;
        automatic logic [15:0] h = rhb[op.k];
        case (op.kind)
            OP_L1, OP_L2, OP_DH: a = op.tgt ? 17'(rwt[op.idx]) : 17'($signed(rw[op.idx][23:8]));
            OP_G2:               a = 17'($signed(op.e));
            default:             a = rdh[op.k[0]];
        endcase
        case (op.kind)
            OP_L2, OP_G2: b = $signed({2'b00, h});
            OP_DH:        b = 18'($signed(op.e));
            default:      b = $signed(op.x);
        endcase
        rp = mul(a, b);
    end
    logic signed [33:0] ref_tp [1:4];
    logic               ref_tv [1:4];
    initial for (int i = 1; i <= 4; i++) ref_tv[i] = 1'b0;
    always_ff @(posedge clk) begin
        ref_tv[1] <= v && op.kind == OP_L2; ref_tp[1] <= rp;
        for (int i = 2; i <= 4; i++) begin ref_tv[i] <= ref_tv[i - 1]; ref_tp[i] <= ref_tp[i - 1]; end
        if (v) case (op.kind)
            OP_L1: begin
                automatic logic signed [35:0] zs = ((op.idx == 4'd0) ? 36'sd0 : rz) + 36'(rp);
                rz <= zs;
                if (op.last) begin
                    automatic logic signed [35:0] r = (zs + 36'sd2048) >>> 12;
                    rhb[op.k] <= (r < 36'sd0) ? 16'd0 : (r > 36'sd32767) ? 16'd32767 : r[15:0];
                end
            end
            OP_DH:   rdh[op.k[0]] <= (rhb[op.k] != 16'd0) ? 17'((36'(rp) + 36'sd2048) >>> 12) : 17'sd0;
            OP_G1, OP_G2: rg[op.idx] <= rg[op.idx] + 36'(rp);
            OP_UPD: begin
                automatic logic signed [35:0] del;
                automatic logic signed [36:0] d;
                case (op.sh)
                    2'd0:    del = (rg[op.idx] + 36'sd4096)  >>> 13;
                    2'd1:    del = (rg[op.idx] + 36'sd8192)  >>> 14;
                    2'd2:    del = (rg[op.idx] + 36'sd16384) >>> 15;
                    default: del = (rg[op.idx] + 36'sd32768) >>> 16;
                endcase
                d = 37'(rw[op.idx]) - 37'(del);
                rw[op.idx] <= (d > 37'sd8388607) ? 24'sd8388607 : (d < -37'sd8388608) ? -24'sd8388608 : d[23:0];
                rg[op.idx] <= '0;
            end
            OP_SYNC: rwt[op.idx] <= $signed(rw[op.idx][23:8]);
            OP_INIT: begin
                if (op.lane == 6'd0) rw[op.idx] <= op.data;
                rg[op.idx] <= '0;
            end
            default: ;
        endcase
    end

    // ---- the claims --------------------------------------------------------------------------
    logic [2:0] quiet;                      // clocks since the last op (saturating at 6)
    initial quiet = 3'd6;
    always_ff @(posedge clk) quiet <= v ? 3'd0 : (quiet == 3'd6) ? 3'd6 : quiet + 3'd1;
    always_comb if (rst_n) begin
        p_tree_v: assert (tv == ref_tv[4]);
        if (tv) p_tree: assert (tp == ref_tp[4]);
        if (quiet >= 3'd5) begin
            // one parameter and one activation slot, chosen by the solver: so every one of them
            p_w:  assert (dut.w[ci] == rw[ci]);
            p_wt: assert (dut.wt[ci] == rwt[ci]);
            p_g:  assert (dut.g[ci] == rg[ci]);
            p_hb: assert (dut.hb[ck] == rhb[ck]);
            p_dh: assert (dut.dh[0] == rdh[0] && dut.dh[1] == rdh[1]);
        end
`ifdef COVER
        c_upd:  cover (quiet == 3'd5 && rw[3] != 24'sd0 && rg[3] == 36'sd0 && rwt[3] != 16'sd0);
        c_tree: cover (tv && tp != 34'sd0);
`endif
    end
endmodule
