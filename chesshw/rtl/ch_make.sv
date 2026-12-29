// Make a move: the position after move m, as logic (ch_model.make). Each square picks its new
// piece from a few cases: the from square empties, the to square gets the mover (or the
// promotion piece), an en passant victim disappears, a castling rook jumps over the king.
// Castling rights drop when a king or rook leaves, or anything lands on, a corner/king square.
// The halfmove clock restarts after a capture or a pawn move, else counts up (to 127).
module ch_make (
    input  ch_pkg::pos_t  p,
    input  ch_pkg::move_t m,
    output ch_pkg::pos_t  q
);
    import ch_pkg::*;

    logic [3:0] mover, placed;
    logic [2:0] typ;
    logic       promo, epcap, castle_k, castle_q, dbl;
    logic [5:0] epv, rk_from, rk_to;

    always_comb begin
        mover    = pc_at(p.bd, m.f);
        typ      = mover[2:0];
        promo    = typ == T_P && is_last_rank(m.t);
        case (m.pr)
            2'd0: placed = {p.stm, T_Q};
            2'd1: placed = {p.stm, T_N};
            2'd2: placed = {p.stm, T_R};
            default: placed = {p.stm, T_B};
        endcase
        if (!promo) placed = mover;
        epcap    = typ == T_P && p.ep_v && m.t == p.ep && pc_at(p.bd, m.t) == 4'd0;
        epv      = p.stm ? m.t + 6'd8 : m.t - 6'd8;
        castle_k = typ == T_K && 7'(m.t) == 7'(m.f) + 7'd2;
        castle_q = typ == T_K && 7'(m.f) == 7'(m.t) + 7'd2;
        rk_from  = castle_k ? m.f + 6'd3 : m.f - 6'd4;
        rk_to    = castle_k ? m.f + 6'd1 : m.f - 6'd1;
        dbl      = typ == T_P && (7'(m.t) == 7'(m.f) + 7'd16 || 7'(m.f) == 7'(m.t) + 7'd16);

        q = p;
        for (int s = 0; s < 64; s++) begin
            logic [3:0] v;
            v = p.bd[4*s +: 4];
            if (s == m.f) v = 4'd0;
            if (epcap && s == epv) v = 4'd0;
            if ((castle_k || castle_q) && s == rk_from) v = 4'd0;
            if ((castle_k || castle_q) && s == rk_to) v = {p.stm, T_R};
            if (s == m.t) v = placed;
            q.bd[4*s +: 4] = v;
        end
        if (m.f == 6'd4  || m.t == 6'd4)  q.castle[1:0] = 2'b00;
        if (m.f == 6'd7  || m.t == 6'd7)  q.castle[0] = 1'b0;
        if (m.f == 6'd0  || m.t == 6'd0)  q.castle[1] = 1'b0;
        if (m.f == 6'd60 || m.t == 6'd60) q.castle[3:2] = 2'b00;
        if (m.f == 6'd63 || m.t == 6'd63) q.castle[2] = 1'b0;
        if (m.f == 6'd56 || m.t == 6'd56) q.castle[3] = 1'b0;
        q.ep_v = dbl;
        q.ep   = dbl ? 6'((7'(m.f) + 7'(m.t)) >> 1) : 6'd0;
        q.stm  = !p.stm;
        q.hm   = (typ == T_P || p.bd[{m.t, 2'b00} +: 3] != T_E) ? 7'd0 : (p.hm == 7'd127 ? 7'd127 : p.hm + 7'd1);
    end
endmodule
