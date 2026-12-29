// Shared types and helpers of the chess engine (chesshw/). The rules they encode are defined
// in chesshw/model/ch_model.py: board squares 0..63 (a1 = 0, h8 = 63), 4-bit piece codes
// (bit 3 black, bits 2..0: 0 empty, 1 pawn, 2 knight, 3 bishop, 4 rook, 5 queen, 6 king).
package ch_pkg;
    localparam logic [2:0] T_E = 3'd0, T_P = 3'd1, T_N = 3'd2, T_B = 3'd3, T_R = 3'd4, T_Q = 3'd5, T_K = 3'd6;

    // a move: from, to, promotion index (0 queen, 1 knight, 2 rook, 3 bishop)
    typedef struct packed {
        logic [5:0] f;
        logic [5:0] t;
        logic [1:0] pr;
    } move_t;

    // the iterator's position in the move order: (victim rank, to, attacker rank, from, promo)
    typedef struct packed {
        logic [2:0] vr;
        logic [5:0] t;
        logic [2:0] ar;
        logic [5:0] f;
        logic [1:0] pr;
    } okey_t;

    // the whole position
    typedef struct packed {
        logic [255:0] bd;          // square s in bits 4s+3..4s
        logic         stm;         // 0 white to move, 1 black
        logic [3:0]   castle;      // 1 WK, 2 WQ, 4 BK, 8 BQ
        logic         ep_v;        // en passant square valid
        logic [5:0]   ep;
        logic [6:0]   hm;          // halfmove clock: plies since a capture or pawn move (saturates)
    } pos_t;

    // the same position for the repetition rules: everything but the halfmove clock (the en
    // passant square only counts when it is valid)
    function automatic logic same_pos(input pos_t a, input pos_t b);
        return a.bd == b.bd && a.stm == b.stm && a.castle == b.castle && a.ep_v == b.ep_v &&
               (!a.ep_v || a.ep == b.ep);
    endfunction

    function automatic logic [3:0] pc_at(input logic [255:0] bd, input logic [5:0] s);
        return bd[{s, 2'b00} +: 4];
    endfunction

    // victim rank of the piece on a square: Q 0, R 1, B 2, N 3, P 4, empty 5 (K 0)
    function automatic logic [2:0] vrank(input logic [3:0] pc);
        case (pc[2:0])
            T_P: return 3'd4; T_N: return 3'd3; T_B: return 3'd2; T_R: return 3'd1;
            T_Q: return 3'd0; T_K: return 3'd0;
            default: return 3'd5;
        endcase
    endfunction

    function automatic logic is_last_rank(input logic [5:0] t);
        return t[5:3] == 3'd0 || t[5:3] == 3'd7;
    endfunction
endpackage
