// One force pipeline: star i (held for a pass) against the j stream, a star a clock
// (gx_model.pair_terms; docs/learn/87). Stages after the bus register b:
//   1      d = sat18(p_j - p_i) per axis; the pass's first star swaps p_i for the shadow, which
//          caught this pipeline's next star from the stream (b.sh, b.shk == K)
//   2..6   r2 = dx^2 + dy^2 + dz^2 + EPS2: three DSPs, a cascade (A/B, M, P registers)
//   7, 8   e = floor(log2 r2): leading one of six 6-bit groups, then the group;
//          coarse shift (the top group to the top)
//   9      fine shift: table index {e & 1, 10 bits after the leading one}, sh = max(3h - 24, 0)
//   10, 11 the shared table (gx_pair, two read registers)
//   12..14 F = (m T + 256) >> 9: one DSP
//   15..17 P = F d per axis: three DSPs
//   18, 19 P >> sh (by 8s, then by 1s), carrying bit sh - 1 for the rounding
//   20     acc = (first ? 0 : acc) + (P >> sh) + P[sh - 1]; the pass's last star puts the sum in
//          the result register (the update chain: gx_engine shifts it out a pipeline a clock)
module gx_pipe import gx_pkg::*; #(
    parameter int K = 0                    // this pipeline's number in the pass
)(
    input  logic                   clk,
    input  jb_t                    b,      // the stream, registered by the fan-out tree
    input  logic [31:0]            eps2,
    output logic [10:0]            t_addr, // to the table (gx_pair), stage 9
    input  logic [16:0]            t_data, // stage 11
    // the result chain
    input  logic                   ch_shift,
    input  logic [3*ACCW-1:0]      ch_in,  // from pipeline K + 1
    output logic [3*ACCW-1:0]      ch_out,
    output logic                   ld      // (pipeline 0's tells the engine a pass's sums are in)
);
    localparam int L = 20;

    // ---- 1: the differences ---------------------------------------------------------------
    logic [3*PB-1:0] pi, shadow;
    logic [3*PB-1:0] pj, pu;
    assign pj = {b.x, b.y, b.z};
    assign pu = b.first ? shadow : pi;
    logic signed [PB-1:0] d1 [3];
    logic [15:0]          m1;
    always_ff @(posedge clk) begin
        if (b.v && b.first) pi <= shadow;
        if (b.sh && b.shk == 5'(K)) shadow <= pj;
        for (int a = 0; a < 3; a++)
            d1[a] <= sat18(19'(signed'(pj[PB*(2-a) +: PB])) - 19'(signed'(pu[PB*(2-a) +: PB])));
        m1 <= b.m;
    end
    // control beside the data: {v, first, last}
    // (power-up zero, like every FPGA flop: no reset, so these can be shift-register LUTs)
    // (stage 0 is b itself: an array written by both an assign and a process is an error in Vivado)
    logic [2:0] cq [1:L] = '{default: 3'b000};
    logic       ld_q = 1'b0;
    always_ff @(posedge clk) begin
        cq[1] <= {b.v, b.first, b.last};
        for (int s = 2; s <= L; s++) cq[s] <= cq[s-1];
    end
    assign ld = ld_q;

    // ---- 2..6: r2 ---------------------------------------------------------------------------
    logic signed [PB-1:0] ax, ay, ay1, az, az1, az2;
    logic signed [35:0]   mx, my, mz;
    logic        [35:0]   px, py, pz;
    always_ff @(posedge clk) begin
        ax <= d1[0];                       // 2
        ay1 <= d1[1];
        az1 <= d1[2];
        mx <= ax * ax;                     // 3
        ay <= ay1;
        az2 <= az1;
        px <= 36'(mx) + 36'(eps2);         // 4
        my <= ay * ay;
        az <= az2;
        py <= 36'(my) + px;                // 5
        mz <= az * az;
        pz <= 36'(mz) + py;                // 6: r2
    end

    // ---- 7, 8: the leading one -------------------------------------------------------------
    logic [5:0]  gany;                     // group g (bits 6g+5 .. 6g) has a one
    logic [2:0]  gpos [6];                 // its highest one within the group
    logic [35:0] r7;
    always_ff @(posedge clk) begin
        r7 <= pz;
        for (int g = 0; g < 6; g++) begin
            gany[g] <= pz[6*g +: 6] != 6'd0;
            gpos[g] <= pz[6*g+5] ? 3'd5 : pz[6*g+4] ? 3'd4 : pz[6*g+3] ? 3'd3 :
                       pz[6*g+2] ? 3'd2 : pz[6*g+1] ? 3'd1 : 3'd0;
        end
    end
    logic [2:0]  g8, p8;
    logic [35:0] n8;                       // r2 << 6 (5 - group)
    always_ff @(posedge clk) begin
        automatic logic [2:0] g;
        g = gany[5] ? 3'd5 : gany[4] ? 3'd4 : gany[3] ? 3'd3 : gany[2] ? 3'd2 : gany[1] ? 3'd1 : 3'd0;
        g8 <= g;
        p8 <= gpos[g];
        n8 <= r7 << (6 * (5 - int'(g)));
    end

    // ---- 9: index and shift ----------------------------------------------------------------
    logic [5:0] sh9;
    always_ff @(posedge clk) begin
        automatic logic [5:0]  e, h3;
        automatic logic [35:0] n;
        e  = 6'(6 * int'(g8)) + 6'(p8);
        n  = n8 << (5 - int'(p8));
        h3 = 6'(3 * int'(e[5:1]));
        t_addr <= {e[0], n[34:25]};
        sh9 <= (h3 > 6'(SH0)) ? h3 - 6'(SH0) : 6'd0;
    end

    // ---- 12..14: F = (m T + 256) >> 9 ----------------------------------------------------------
    logic [15:0] mq [1:11];                // m of stages 2 .. 12 (stage 1's is m1)
    always_ff @(posedge clk) begin
        mq[1] <= m1;
        for (int s = 2; s < 12; s++) mq[s] <= mq[s-1];
    end
    logic signed [16:0] am;
    logic signed [17:0] bt;
    logic signed [34:0] mm;
    logic        [34:0] pf;
    always_ff @(posedge clk) begin
        am <= signed'({1'b0, mq[10]});     // 12 (m of stage 11, the table data's stage)
        bt <= signed'({1'b0, t_data});
        mm <= am * bt;                     // 13
        pf <= 35'(mm) + 35'd256;           // 14
    end

    // ---- 15..17: P = F d ---------------------------------------------------------------------
    logic signed [PB-1:0] dq [3][13];      // d, stages 2 .. 14
    always_ff @(posedge clk)
        for (int a = 0; a < 3; a++) begin
            dq[a][0] <= d1[a];
            for (int s = 1; s < 13; s++) dq[a][s] <= dq[a][s-1];
        end
    logic signed [24:0] af;
    logic signed [PB-1:0] bd [3];
    logic signed [42:0] mp [3];
    logic signed [42:0] pp [3];
    always_ff @(posedge clk) begin
        af <= signed'({1'b0, pf[32:9]});   // 15
        for (int a = 0; a < 3; a++) begin
            bd[a] <= dq[a][12];            // (d of stage 14)
            mp[a] <= af * bd[a];           // 16
            pp[a] <= mp[a];                // 17
        end
    end

    // ---- 18, 19: >> sh with the rounding bit ---------------------------------------------------
    logic [5:0] shq [1:8];                 // sh of stages 10 .. 17 (stage 9's is sh9)
    always_ff @(posedge clk) begin
        shq[1] <= sh9;
        for (int s = 2; s < 9; s++) shq[s] <= shq[s-1];
    end
    logic signed [43:0] c18 [3], c19 [3];
    logic [2:0]         sf18;
    always_ff @(posedge clk) begin
        sf18 <= shq[8][2:0];
        for (int a = 0; a < 3; a++) begin
            c18[a] <= signed'({pp[a], 1'b0}) >>> {shq[8][5:3], 3'b000};
            c19[a] <= c18[a] >>> sf18;
        end
    end

    // ---- 20: accumulate ------------------------------------------------------------------------
    logic signed [ACCW-1:0] acc [3];
    logic [3*ACCW-1:0] res;
    wire v20 = cq[19][2], f20 = cq[19][1], l20 = cq[19][0];
    always_ff @(posedge clk) begin
        ld_q <= 1'b0;
        if (v20) begin
            for (int a = 0; a < 3; a++) begin
                automatic logic signed [ACCW-1:0] n, q, r;
                q = ACCW'(signed'(c19[a][43:1]));
                r = signed'(ACCW'(c19[a][0]));
                n = (f20 ? '0 : acc[a]) + q + r;
                acc[a] <= n;
                if (l20) res[ACCW*(2-a) +: ACCW] <= n;
            end
            ld_q <= l20;
        end
        if (ch_shift) res <= ch_in;
    end
    assign ch_out = res;
endmodule
