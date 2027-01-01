// One lane of the learner: hidden unit j of the network (rl_model.Agent, fixed=True). It holds
// the unit's ten parameters (W1[j, 0..5], b1[j], W2[0..2, j]) as 24-bit masters w, their target
// network copies wt (16 bits), their minibatch gradient sums g (36 bits), the unit's activation for
// each sample of the minibatch hb[0..31] (+ slot 32 for single forward passes) and dh for the two
// latest samples. Every lane does the same operation each clock (rl_pkg::op_e): the core is a SIMD
// machine with 64 lanes and one multiplier (a DSP48) each.
//
//   S1  read w/wt/hb/g/dh (LUT RAM, asynchronous), pick the multiplier's operands
//   S2  A * B                      (DSP M register)
//   S3  product                    (DSP P register)
//   S4  z (+)= p | g[idx] += p | dh | tree <- p | w, g, wt written
//   S5  h = sat16(relu(round(z >> 12))) -> hb[k]          (after the last L1 term)
module rl_lane import rl_pkg::*; #(
    parameter int LANE = 0
)(
    input  logic               clk,
    input  logic               rst_n,
    input  logic               op_v,
    input  op_t                op,          // registered by the core (the bus)
    output logic signed [33:0] tp,          // tree input: the L2 product
    output logic               tv
);
    (* ram_style = "distributed" *) logic signed [23:0] w  [NP];
    (* ram_style = "distributed" *) logic signed [15:0] wt [NP];
    (* ram_style = "distributed" *) logic signed [35:0] g  [NP];
    (* ram_style = "distributed" *) logic        [15:0] hb [64];
    logic signed [16:0] dh [2];
    logic signed [35:0] z;                  // the L1 sum
`ifdef FORMAL
    initial begin                           // formal/rl_lane: the lane and its reference start alike
        for (int i = 0; i < NP; i++) begin w[i] = '0; wt[i] = '0; g[i] = '0; end
        for (int i = 0; i < 64; i++) hb[i] = '0;
        dh[0] = '0; dh[1] = '0; z = '0;
    end
`endif

    // ---- S1 -----------------------------------------------------------------------------------
    logic               v1, v2, v3;
    op_t                o1, o2, o3;
    logic signed [16:0] a1;
    logic signed [17:0] b1;
    logic               hpos1, hpos2, hpos3;
    logic signed [35:0] gr1;
    logic signed [23:0] wr1, wr2, wr3;
    logic signed [35:0] del2;
    logic signed [33:0] p2, p3;

    wire signed [23:0] w_rd  = w[op.idx];
    wire signed [15:0] wt_rd = wt[op.idx];
    wire        [15:0] h_rd  = hb[op.k];
    always_ff @(posedge clk) begin
        o1 <= op;
        wr1 <= w_rd;
        gr1 <= g[op.idx];
        hpos1 <= h_rd != 16'd0;
        case (op.kind)
            OP_L1, OP_L2, OP_DH: a1 <= op.tgt ? 17'(wt_rd) : 17'($signed(w_rd[23:8]));
            OP_G2:               a1 <= 17'($signed(op.e));
            default:             a1 <= dh[op.k[0]];                 // G1
        endcase
        case (op.kind)
            OP_L2, OP_G2: b1 <= $signed({2'b00, h_rd});
            OP_DH:        b1 <= 18'($signed(op.e));
            default:      b1 <= $signed(op.x);                      // L1, G1
        endcase
    end

    // ---- S2, S3: the multiplier; the update's shift and subtract ----------------------------------
    always_ff @(posedge clk) begin
        o2 <= o1; hpos2 <= hpos1; wr2 <= wr1;
`ifdef RL_ALTOPS
        p2 <= 34'(a1) ^ 34'(b1);            // formal/rl_lane: data routing, not arithmetic
`else
        p2 <= a1 * b1;
`endif
        case (o1.sh)
            2'd0:    del2 <= (gr1 + 36'sd4096)  >>> 13;
            2'd1:    del2 <= (gr1 + 36'sd8192)  >>> 14;
            2'd2:    del2 <= (gr1 + 36'sd16384) >>> 15;
            default: del2 <= (gr1 + 36'sd32768) >>> 16;
        endcase
        o3 <= o2; hpos3 <= hpos2; p3 <= p2;
        begin
            automatic logic signed [36:0] d = 37'(wr2) - 37'(del2);
            wr3 <= (o2.kind == OP_UPD) ? ((d > 37'sd8388607) ? 24'sd8388607 : (d < -37'sd8388608) ? -24'sd8388608 : d[23:0])
                                       : (o2.kind == OP_INIT) ? o2.data : wr2;
        end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) {v1, v2, v3} <= '0;
        else        {v1, v2, v3} <= {op_v, v1, v2};
    end

    // ---- S4 -------------------------------------------------------------------------------------
    logic               mk5;
    logic [5:0]         k5;
    wire  signed [35:0] zs = ((o3.idx == 4'd0) ? 36'sd0 : z) + 36'(p3);
    always_ff @(posedge clk) begin
        if (v3) begin
            case (o3.kind)
                OP_G1, OP_G2: g[o3.idx] <= g[o3.idx] + 36'(p3);
                OP_UPD:       begin w[o3.idx] <= wr3; g[o3.idx] <= '0; end
                OP_SYNC:      wt[o3.idx] <= $signed(wr3[23:8]);
                OP_INIT:      begin
                                  if (o3.lane == 6'(LANE)) w[o3.idx] <= wr3;
                                  g[o3.idx] <= '0;
                              end
                default: ;
            endcase
        end
        if (v3 && o3.kind == OP_L1) z <= zs;
        if (v3 && o3.kind == OP_DH)
            dh[o3.k[0]] <= hpos3 ? 17'((36'(p3) + 36'sd2048) >>> 12) : 17'sd0;
        tp <= p3;
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tv <= 1'b0; mk5 <= 1'b0; k5 <= '0;
        end else begin
            tv  <= v3 && o3.kind == OP_L2;
            mk5 <= v3 && o3.kind == OP_L1 && o3.last;
            k5  <= o3.k;
        end
    end

    // ---- S5 -------------------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (mk5) begin
            automatic logic signed [35:0] r = (z + 36'sd2048) >>> 12;
            hb[k5] <= (r < 36'sd0) ? 16'd0 : (r > 36'sd32767) ? 16'd32767 : r[15:0];
        end
    end
endmodule
