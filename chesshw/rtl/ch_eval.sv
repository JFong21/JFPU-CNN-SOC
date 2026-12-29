// Static evaluation (ch_model.evaluate), in 4 pipeline stages straight from the board
// registers. The result is valid 4 clocks after the board last changed (stage 3 also needs
// the attacked-square masks, valid 2 clocks after a change).
//
//   material + piece-square tables: one small table per square (13 piece codes), summed
//   king tables, middle game and end game, blended by the game phase (0..32)
//   mobility: squares each side attacks that don't hold its own pieces, x CH_MOB
//   bishop pair, doubled / isolated / passed pawns
//
//   E1  per-square table values summed in 16 groups of 4; piece masks
//   E2  16 -> 4 partial sums; piece counts; king squares -> king table values; pawn terms
//   E3  material total; phase blend (a multiply); mobility counts
//   E4  everything added; negated if black is to move
module ch_eval (
    input  logic          clk,
    input  ch_pkg::pos_t  p,
    input  logic [63:0]   by_r [2],
    output logic signed [15:0] ev           // from the side to move's point of view
);
    import ch_pkg::*;
    `include "ch_tables.svh"

    function automatic logic [6:0] pop64(input logic [63:0] v);
        logic [6:0] n;
        n = '0;
        for (int i = 0; i < 64; i++) n = n + 7'(v[i]);
        return n;
    endfunction
    function automatic logic [3:0] pop8(input logic [7:0] v);
        logic [3:0] n;
        n = '0;
        for (int i = 0; i < 8; i++) n = n + 4'(v[i]);
        return n;
    endfunction
    function automatic logic [5:0] sq_of(input logic [63:0] m);      // lowest set square
        logic [5:0] s;
        s = '0;
        for (int i = 63; i >= 0; i--) if (m[i]) s = 6'(i);
        return s;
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
    logic signed [8:0] mg2, eg2;
    logic signed [11:0] pawn2;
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
        mg2  <= (|m_kw ? 9'(ch_kmg(sq_of(m_kw))) : 9'sd0) - (|m_kb ? 9'(ch_kmg(sq_of(m_kb) ^ 6'd56)) : 9'sd0);
        eg2  <= (|m_kw ? 9'(ch_keg(sq_of(m_kw))) : 9'sd0) - (|m_kb ? 9'(ch_keg(sq_of(m_kb) ^ 6'd56)) : 9'sd0);
        begin
            logic signed [11:0] a;
            logic [7:0] fw [8], fb [8];
            a = '0;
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
                if (nw > 4'd1) a = a - 12'(CH_DBL) * 12'(nw - 4'd1);
                if (nb > 4'd1) a = a + 12'(CH_DBL) * 12'(nb - 4'd1);
                if (!nbw) a = a - 12'(CH_ISO) * 12'(nw);
                if (!nbb) a = a + 12'(CH_ISO) * 12'(nb);
            end
            // passed: no enemy pawn ahead on the same or a neighbouring file
            for (int s = 0; s < 64; s++) begin
                logic blocked_w, blocked_b;
                blocked_w = 1'b0;
                blocked_b = 1'b0;
                for (int u = 0; u < 64; u++) begin
                    if ((u % 8 - s % 8 <= 1) && (s % 8 - u % 8 <= 1)) begin
                        if (u / 8 > s / 8 && m_pb[u]) blocked_w = 1'b1;
                        if (u / 8 < s / 8 && m_pw[u]) blocked_b = 1'b1;
                    end
                end
                if (m_pw[s] && !blocked_w) a = a + 12'(ch_passed(3'(s / 8)));
                if (m_pb[s] && !blocked_b) a = a - 12'(ch_passed(3'(7 - s / 8)));
            end
            pawn2 <= a;
        end
        ow2  <= m_ow;
        ob2  <= m_ob;
        stm2 <= stm1;
    end

    // ---------------- E3
    logic signed [15:0] mat3;
    logic signed [15:0] blend3;            // (mg * ph + eg * (32 - ph)) >>> 5
    logic [6:0]  mw3, mb3;
    logic signed [7:0] bp3;
    logic signed [11:0] pawn3;
    logic        stm3;
    always_ff @(posedge clk) begin
        logic [9:0] ph;
        logic signed [15:0] prod;
        mat3  <= g4[0] + g4[1] + g4[2] + g4[3];
        ph     = 10'(c_n) + 10'(c_bw) + 10'(c_bb) + 10'd3 * 10'(c_r) + 10'd6 * 10'(c_q);
        if (ph > 10'd32) ph = 10'd32;
        prod   = 16'(mg2) * $signed({6'd0, ph}) + 16'(eg2) * $signed({6'd0, 10'd32 - ph});
        blend3 <= prod >>> 5;
        mw3   <= pop64(by_r[0] & ~ow2);
        mb3   <= pop64(by_r[1] & ~ob2);
        bp3   <= (c_bw >= 7'd2 ? 8'(CH_BPAIR) : 8'sd0) - (c_bb >= 7'd2 ? 8'(CH_BPAIR) : 8'sd0);
        pawn3 <= pawn2;
        stm3  <= stm2;
    end

    // ---------------- E4
    always_ff @(posedge clk) begin
        logic signed [15:0] e;
        e  = mat3 + blend3 + 16'(CH_MOB) * (16'(mw3) - 16'(mb3)) + 16'(bp3) + 16'(pawn3);
        ev <= stm3 ? -e : e;
    end
endmodule
