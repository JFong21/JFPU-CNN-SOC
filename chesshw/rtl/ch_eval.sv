// Static evaluation (ch_model.evaluate), in 5 pipeline stages straight from the board
// registers. The result is valid 5 clocks after the board last changed (stage 3 also needs
// the attacked-square masks, valid 2 clocks after a change).
//
//   material + piece-square tables: one small table per square (13 piece codes), summed
//   king tables, middle game and end game, blended by the game phase (0..32)
//   mobility: squares each side attacks that don't hold its own pieces, x CH_MOB
//   bishop pair, doubled / isolated / passed pawns
//
//   E1  per-square table values summed in 16 groups of 4; piece masks
//   E2  16 -> 4 partial sums; piece counts; king squares -> king table values; pawn terms
//   E3  material total; game phase; king table values; mobility counts
//   E4  phase blend (two multiplies, inputs from registers); the other terms added
//   E5  the two added; negated if black is to move
module ch_eval (
    input  logic          clk,
    input  ch_pkg::pos_t  p,
    input  logic [63:0]   by_r [2],
    output logic signed [15:0] ev           // from the side to move's point of view
);
    import ch_pkg::*;
    `include "ch_tables.svh"

    // doubled + isolated penalty for one side on one file: n pawns, nb = a pawn on a neighbouring file
    function automatic logic signed [8:0] pawn_pen(input logic [3:0] n, input logic nb);
        logic signed [8:0] a;
        a = '0;
        if (n > 4'd1) a = a + 9'(CH_DBL) * 9'(n - 4'd1);
        if (!nb)      a = a + 9'(CH_ISO) * 9'(n);
        return a;
    endfunction

    function automatic logic [3:0] pop8(input logic [7:0] v);
        logic [3:0] n;
        n = '0;
        for (int i = 0; i < 8; i++) n = n + 4'(v[i]);
        return n;
    endfunction
    function automatic logic [6:0] pop64(input logic [63:0] v);     // adder tree of byte counts
        logic [3:0] b [8];
        for (int i = 0; i < 8; i++) b[i] = pop8(v[8*i +: 8]);
        return ((7'(b[0]) + 7'(b[1])) + (7'(b[2]) + 7'(b[3]))) + ((7'(b[4]) + 7'(b[5])) + (7'(b[6]) + 7'(b[7])));
    endfunction
    function automatic logic [3:0] pri8(input logic [7:0] v);       // {found, lowest set bit}
        pri8 = 4'd0;
        for (int i = 7; i >= 0; i--) if (v[i]) pri8 = {1'b1, 3'(i)};
    endfunction
    function automatic logic [5:0] sq_of(input logic [63:0] m);      // lowest set square (a tree)
        logic [7:0] any;
        logic [3:0] g, b;
        for (int i = 0; i < 8; i++) any[i] = |m[8*i +: 8];
        g = pri8(any);
        b = pri8(m[8*g[2:0] +: 8]);
        return {g[2:0], b[2:0]};
    endfunction

    // ---------------- E1
    logic signed [13:0] g16 [16];
    logic [63:0] m_n, m_bw, m_bb, m_r, m_q, m_kw, m_kb, m_pw, m_pb, m_ow, m_ob;
    logic        stm1;
    logic signed [13:0] g16_c [16];
    always_comb
        for (int g = 0; g < 16; g++) begin
            g16_c[g] = '0;
            for (int k = 0; k < 4; k++) g16_c[g] = g16_c[g] + 14'(ch_base(p.bd[4*(4*g+k) +: 4], 6'(4*g+k)));
        end
    always_ff @(posedge clk) begin
        g16 <= g16_c;
        for (int s = 0; s < 64; s++) begin
            logic [3:0] v;
            v = p.bd[4*s +: 4];
            m_n[s]  <= v[2:0] == T_N;
            m_bw[s] <= v == {1'b0, T_B};
            m_bb[s] <= v == {1'b1, T_B};
            m_r[s]  <= v[2:0] == T_R;
            m_q[s]  <= v[2:0] == T_Q;
            m_kw[s] <= v == {1'b0, T_K};
            m_kb[s] <= v == {1'b1, T_K};
            m_pw[s] <= v == {1'b0, T_P};
            m_pb[s] <= v == {1'b1, T_P};
            m_ow[s] <= v[2:0] != 3'd0 && !v[3];
            m_ob[s] <= v[2:0] != 3'd0 &&  v[3];
        end
        stm1 <= p.stm;
    end

    // ---------------- E2
    logic signed [15:0] g4 [4];
    logic [6:0]  c_n, c_bw, c_bb, c_r, c_q;
    logic [5:0]  kw2, kb2;                     // king squares (black's mirrored)
    logic        kwv2, kbv2;
    logic signed [8:0]  pf_c [8], pf2 [8];       // doubled + isolated, per file
    logic signed [9:0]  pp_c [8], pp2 [8];       // passed, per rank (8 squares each)
    always_comb begin
        logic [7:0] fw [8], fb [8];
        for (int f = 0; f < 8; f++)
            for (int r = 0; r < 8; r++) begin
                fw[f][r] = m_pw[r*8+f];
                fb[f][r] = m_pb[r*8+f];
            end
        for (int f = 0; f < 8; f++) begin
            logic [3:0] nw, nb;
            logic nbw, nbb;
            nw  = pop8(fw[f]);
            nb  = pop8(fb[f]);
            nbw = (f > 0 && |fw[f > 0 ? f - 1 : 0]) || (f < 7 && |fw[f < 7 ? f + 1 : 7]);
            nbb = (f > 0 && |fb[f > 0 ? f - 1 : 0]) || (f < 7 && |fb[f < 7 ? f + 1 : 7]);
            // each side's penalty is a function of 5 bits (one LUT level), then one subtract
            pf_c[f] = pawn_pen(nb, nbb) - pawn_pen(nw, nbw);
        end
        // passed: no enemy pawn ahead on the same or a neighbouring file
        for (int r = 0; r < 8; r++) begin
            logic signed [9:0] v [8];
            for (int f = 0; f < 8; f++) begin
                logic blocked_w, blocked_b;
                int s;
                s = r * 8 + f;
                blocked_w = 1'b0;
                blocked_b = 1'b0;
                for (int u = 0; u < 64; u++) begin
                    if ((u % 8 - f <= 1) && (f - u % 8 <= 1)) begin
                        if (u / 8 > r && m_pb[u]) blocked_w = 1'b1;
                        if (u / 8 < r && m_pw[u]) blocked_b = 1'b1;
                    end
                end
                v[f] = '0;
                if (m_pw[s] && !blocked_w) v[f] = v[f] + 10'(ch_passed(3'(r)));
                if (m_pb[s] && !blocked_b) v[f] = v[f] - 10'(ch_passed(3'(7 - r)));
            end
            pp_c[r] = ((v[0] + v[1]) + (v[2] + v[3])) + ((v[4] + v[5]) + (v[6] + v[7]));
        end
    end
    logic [63:0] ow2, ob2;
    logic        stm2;
    always_ff @(posedge clk) begin
        g4[0] <= 16'(g16[0]) + 16'(g16[1]) + 16'(g16[2]) + 16'(g16[3]);
        g4[1] <= 16'(g16[4]) + 16'(g16[5]) + 16'(g16[6]) + 16'(g16[7]);
        g4[2] <= 16'(g16[8]) + 16'(g16[9]) + 16'(g16[10]) + 16'(g16[11]);
        g4[3] <= 16'(g16[12]) + 16'(g16[13]) + 16'(g16[14]) + 16'(g16[15]);
        c_n  <= pop64(m_n);
        c_bw <= pop64(m_bw);
        c_bb <= pop64(m_bb);
        c_r  <= pop64(m_r);
        c_q  <= pop64(m_q);
        // a missing king contributes 0 (never happens in a legal position)
        kw2  <= sq_of(m_kw);
        kb2  <= sq_of(m_kb) ^ 6'd56;
        kwv2 <= |m_kw;
        kbv2 <= |m_kb;
        pf2   <= pf_c;
        pp2   <= pp_c;
        ow2  <= m_ow;
        ob2  <= m_ob;
        stm2 <= stm1;
    end

    // ---------------- E3
    logic signed [15:0] mat3;
    logic [5:0]  ph3;                      // game phase 0..32
    logic signed [8:0]  mg3, eg3;          // king tables, white - black
    logic [6:0]  mw3, mb3;
    logic signed [7:0] bp3;
    logic signed [11:0] pawn3;
    logic        stm3;
    always_ff @(posedge clk) begin
        logic [9:0] ph;
        mat3  <= g4[0] + g4[1] + g4[2] + g4[3];
        ph     = 10'(c_n) + 10'(c_bw) + 10'(c_bb) + 10'd3 * 10'(c_r) + 10'd6 * 10'(c_q);
        ph3   <= ph > 10'd32 ? 6'd32 : 6'(ph);
        mg3   <= (kwv2 ? 9'(ch_kmg(kw2)) : 9'sd0) - (kbv2 ? 9'(ch_kmg(kb2)) : 9'sd0);
        eg3   <= (kwv2 ? 9'(ch_keg(kw2)) : 9'sd0) - (kbv2 ? 9'(ch_keg(kb2)) : 9'sd0);
        mw3   <= pop64(by_r[0] & ~ow2);
        mb3   <= pop64(by_r[1] & ~ob2);
        bp3   <= (c_bw >= 7'd2 ? 8'(CH_BPAIR) : 8'sd0) - (c_bb >= 7'd2 ? 8'(CH_BPAIR) : 8'sd0);
        pawn3 <= ((12'(pf2[0]) + 12'(pf2[1])) + (12'(pf2[2]) + 12'(pf2[3]))) +
                 ((12'(pf2[4]) + 12'(pf2[5])) + (12'(pf2[6]) + 12'(pf2[7]))) +
                 (((12'(pp2[0]) + 12'(pp2[1])) + (12'(pp2[2]) + 12'(pp2[3]))) +
                  ((12'(pp2[4]) + 12'(pp2[5])) + (12'(pp2[6]) + 12'(pp2[7]))));
        stm3  <= stm2;
    end

    // ---------------- E4: the phase blend (multiplies from registers only); the other terms
    logic signed [15:0] blend4;            // (mg * ph + eg * (32 - ph)) >>> 5
    logic signed [15:0] rest4;
    logic        stm4;
    always_ff @(posedge clk) begin
        logic signed [15:0] prod;
        prod   = 16'(mg3) * $signed({10'd0, ph3}) + 16'(eg3) * $signed({10'd0, 6'd32 - ph3});
        blend4 <= prod >>> 5;
        rest4  <= mat3 + 16'(CH_MOB) * (16'(mw3) - 16'(mb3)) + 16'(bp3) + 16'(pawn3);
        stm4   <= stm3;
    end

    // ---------------- E5
    always_ff @(posedge clk) begin
        logic signed [15:0] e;
        e  = rest4 + blend4;
        ev <= stm4 ? -e : e;
    end
endmodule
