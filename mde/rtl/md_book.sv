// The order books: an order table and, per symbol slot and side, a price ladder with a two-level
// bitmap of the levels that hold shares. One message at a time (6 to 13 clocks each, see the
// state list); the parser has the next one ready by then.
//
//   order table  BUCKETS = 2^HB buckets x WAYS ways (one RAM per way, all read together). A
//                bucket is fold_hash(ref); an entry is {valid, ref, slot, side, level, shares}.
//                New orders take the first free way; a full bucket drops the order (table_full).
//   ladder       one RAM word per (book, level): the shares resting there. book = {slot, side}.
//                A level's word is only trusted while its bitmap bit is set, so clearing the
//                books clears only the bitmaps (LEVELS/32 words a book), not the ladders.
//   bitmap       one bit per level, 32 to a RAM word, and a summary register per book with a
//                bit per word that has any bit set. The best bid is the highest set bit: the
//                summary's highest set bit picks the word, the word's highest set bit the level
//                (two priority encoders and one RAM read; the best ask takes the lowest).
//   top          per book: valid, level, shares at the best level, recomputed after every
//                message that changed that book (TOP..TOP2).
//
// Price to level: x = price - base[slot]; level = x / 100 must be whole and below LEVELS.
// x / 100 is (x * 5243) >> 19, exact for every multiple of 100 below 102,400 (= 1024 levels);
// the result is accepted only if level * 100 == x, which also rejects prices off the cent grid.
//
//   state  does                                                         next
//   IDLE   takes a message                                              ACHK (add), RRD
//   ACHK   x = price - base, reads the order's bucket                   ADIV
//   ADIV   level = x * 5243 >> 19                                       AOK
//   AOK    rejects or finds a free way (bucket data here); writes the   ALAD (or TOP / IDLE)
//          entry, reads the level's ladder word and bitmap word
//   ALAD   ladder += shares (0 if the bit was clear), sets the bit      TOP
//   RRD    reads the order's bucket                                     RBKT
//   RBKT   finds the order (unknown: counted), writes it back with      RLAD (or IDLE)
//          the shares left (invalid at 0), reads ladder + bitmap word
//   RLAD   ladder -= taken, clears the bit at 0                         TOP, or ACHK (replace)
//   TOP    summary empty: no top; else reads the best word              TOP1 / IDLE
//   TOP1   picks the best level in it, reads its ladder word            TOP2
//   TOP2   top <= {1, level, shares}                                    IDLE
//   CLR    sweeps the order table's valid bits and the bitmaps          IDLE
module md_book #(
    parameter int NSYM   = 8,      // symbol slots (a power of two)
    parameter int LEVELS = 1024,   // one-cent levels per book (a power of two, 32..1024)
    parameter int HB     = 10,     // order table buckets = 2^HB
    parameter int WAYS   = 4,
    localparam int NB  = 2 * NSYM,
    localparam int SB  = NSYM > 1 ? $clog2(NSYM) : 1,
    localparam int BB  = $clog2(NB),
    localparam int LB  = $clog2(LEVELS),
    localparam int LW  = LEVELS / 32,
    localparam int WB  = LW > 1 ? $clog2(LW) : 1,
    localparam int BAW = LW > 1 ? BB + WB : BB      // bitmap RAM address {book, word}
)(
    input  logic                 clk,
    input  logic                 rst_n,
    input  logic                 clear,          // pulse: empty every book and the order table
    output logic                 idle,           // nothing in progress (no message, no clear)
    // one message from the parser
    input  logic                 msg_v,
    output logic                 msg_rdy,
    input  md_pkg::op_t          op,
    input  logic [SB-1:0]        slot,           // OP_ADD: the slot its locate code picked
    input  logic                 side_ok,        // OP_ADD: side was 'B' or 'S'
    input  logic                 side,           // OP_ADD: 0 bid ('B'), 1 ask ('S')
    input  logic [63:0]          ref_no,         // the order (OP_REPL: the original)
    input  logic [63:0]          nref,           // OP_REPL: the new order
    input  logic [31:0]          shares,         // OP_ADD/OP_REPL: shares; OP_RED: shares taken
    input  logic [31:0]          price,          // OP_ADD/OP_REPL
    input  logic [NSYM-1:0][31:0] base,          // each slot's level-0 price
    // the best levels, per book {slot, side}
    output logic [NB-1:0]           top_v,
    output logic [NB-1:0][LB-1:0]   top_idx,
    output logic [NB-1:0][31:0]     top_q,
    // events (pulses)
    output logic                 ev_rej,         // an add rejected (side, zero shares, price)
    output logic                 ev_full,        // an add dropped: its bucket is full
    output logic                 ev_unk          // a reference not in the table
);
    import md_pkg::*;
    localparam int BKT = 1 << HB;
    localparam int EW  = 1 + 64 + SB + 1 + LB + 32;
    localparam int NCLR = BKT > NB * LW ? BKT : NB * LW;
    localparam int CB  = $clog2(NCLR);

    typedef struct packed {
        logic          v;
        logic [63:0]   r;
        logic [SB-1:0] slot;
        logic          side;
        logic [LB-1:0] idx;
        logic [31:0]   sh;
    } ent_t;

    typedef enum logic [3:0] {
        IDLE, ACHK, ADIV, AOK, ALAD, RRD, RBKT, RLAD, TOP, TOP1, TOP2, CLR
    } st_t;
    st_t st;

    // ---- the message being worked on ----------------------------------------------------------
    op_t           m_op;
    logic [SB-1:0] m_slot;
    logic          m_side, m_sok;
    logic [63:0]   m_ref, m_nref;
    logic [31:0]   m_sh, m_px;
    logic [BB-1:0] dirty_b;          // the book to recompute the top of
    logic          dirty;
    logic [CB-1:0] ccnt;

    // ---- order table: WAYS RAMs, one bucket address ------------------------------------------
    logic [HB-1:0]        o_ra, o_wa;
    logic [WAYS-1:0]      o_we;
    ent_t                 o_wd;
    ent_t [WAYS-1:0]      o_rd;
    for (genvar w = 0; w < WAYS; w++) begin : g_way
        md_ram #(.W (EW), .DEPTH (BKT)) u_way (
            .clk, .we (o_we[w]), .waddr (o_wa), .wdata (o_wd), .raddr (o_ra), .rdata (o_rd[w])
        );
    end

    // ---- ladders and bitmap words -----------------------------------------------------------
    logic                 l_we, b_we;
    logic [BB+LB-1:0]     l_ra, l_wa;
    logic [31:0]          l_wd, l_rd;
    logic [BAW-1:0]       b_ra, b_wa;
    logic [31:0]          b_wd, b_rd;
    md_ram #(.W (32), .DEPTH (NB * LEVELS)) u_ladder (
        .clk, .we (l_we), .waddr (l_wa), .wdata (l_wd), .raddr (l_ra), .rdata (l_rd)
    );
    md_ram #(.W (32), .DEPTH (NB * LW)) u_bits (
        .clk, .we (b_we), .waddr (b_wa), .wdata (b_wd), .raddr (b_ra), .rdata (b_rd)
    );
    logic [NB-1:0][LW-1:0] summ;     // per book: which bitmap words have a bit set

    // ---- priority encoders ----------------------------------------------------------------------
    function automatic logic [4:0] hi32(input logic [31:0] v);
        logic [4:0] p;
        p = '0;
        for (int i = 0; i < 32; i++) if (v[i]) p = 5'(i);
        return p;
    endfunction
    function automatic logic [4:0] lo32(input logic [31:0] v);
        logic [4:0] p;
        p = '0;
        for (int i = 31; i >= 0; i--) if (v[i]) p = 5'(i);
        return p;
    endfunction

    // ---- the add's price check: x, then the level, then the check ------------------------------
    logic [31:0]   ax;               // price - base
    logic          a_lt, a_in;       // price below base / x below LEVELS * 100
    logic [LB-1:0] a_idx;
    logic [29:0]   a_mul;
    logic          a_grid;           // level * 100 == x
`ifndef MD_FORMAL_TICK1
    assign a_mul  = 30'(ax[16:0]) * 30'd5243;
    assign a_grid = 32'(a_idx) * 32'd100 == ax;
`else
    // the order book proof (mde/formal/book) runs with a tick of 1 (level = x), to keep the
    // multipliers away from the solver; the divide by 100 is checked exhaustively in the model
    assign a_mul  = 30'(ax[16:0]) << 19;
    assign a_grid = 32'(a_idx) == ax;
`endif
    logic          a_ok;
    assign a_ok = m_sok && m_sh != 0 && !a_lt && a_in && a_grid;

    // the first free way / the way holding m_ref
    logic          fr_hit, mt_hit;
    logic [$clog2(WAYS > 1 ? WAYS : 2)-1:0] fr_w, mt_w;
    always_comb begin
        fr_hit = 1'b0; fr_w = '0; mt_hit = 1'b0; mt_w = '0;
        for (int w = WAYS - 1; w >= 0; w--) begin
            if (!o_rd[w].v) begin fr_hit = 1'b1; fr_w = w[$bits(fr_w)-1:0]; end
            if (o_rd[w].v && o_rd[w].r == m_ref) begin mt_hit = 1'b1; mt_w = w[$bits(mt_w)-1:0]; end
        end
    end
    ent_t mt_e;
    assign mt_e = o_rd[mt_w];
    logic [31:0] r_dec;              // shares the reduce takes off the order
    assign r_dec = (m_op != OP_RED || m_sh > mt_e.sh) ? mt_e.sh : m_sh;

    // the order being reduced, and its level
    logic [BB-1:0] r_b;
    logic [LB-1:0] r_idx;
    logic [31:0]   r_take;
    logic [BB-1:0] a_b;
    assign a_b = BB'({m_slot, m_side});

    // bit position of a level inside its bitmap word
    /* verilator lint_off UNUSEDSIGNAL */
    function automatic logic [31:0] onehot(input logic [LB-1:0] i);
        return 32'd1 << i[4:0];
    endfunction
    /* verilator lint_on UNUSEDSIGNAL */
    function automatic logic [WB-1:0] word_of(input logic [LB-1:0] i);
        return LW > 1 ? WB'(i >> 5) : '0;
    endfunction
    // the bitmap RAM address of a book's word (just the book when it has one word)
    function automatic logic [BAW-1:0] badr(input logic [BB-1:0] b, input logic [WB-1:0] w);
        return LW > 1 ? BAW'({b, w}) : BAW'(b);
    endfunction

    // best word of the dirty book (TOP) and the level in it (TOP1)
    logic [LW-1:0] t_s;
    logic [WB-1:0] t_w, t_wq;
    logic          t_bid;
    assign t_s   = summ[dirty_b];
    assign t_bid = !dirty_b[0];
    always_comb begin
        t_w = '0;
        if (t_bid) begin for (int i = 0; i < LW; i++) if (t_s[i]) t_w = WB'(i); end
        else       begin for (int i = LW - 1; i >= 0; i--) if (t_s[i]) t_w = WB'(i); end
    end
    logic [LB-1:0] t_idx, t_idxq;
    logic [4:0]    t_bit;
    assign t_bit = t_bid ? hi32(b_rd) : lo32(b_rd);
    always_comb begin
        if (LW > 1) t_idx = LB'({t_wq, t_bit});
        else        t_idx = LB'(t_bit);
    end

    // ---- RAM ports ----------------------------------------------------------------------------
    always_comb begin
        o_ra = HB'(fold_hash(st == IDLE ? ref_no : m_ref, HB));
        o_wa = st == CLR ? HB'(ccnt) : o_ra;
        o_we = '0;
        o_wd = '0;
        l_ra = '0; l_we = 1'b0; l_wa = {r_b, r_idx}; l_wd = '0;
        b_ra = '0; b_we = 1'b0; b_wa = badr(r_b, word_of(r_idx)); b_wd = '0;
        case (st)
            AOK: begin
                o_wd = '{v: 1'b1, r: m_ref, slot: m_slot, side: m_side, idx: a_idx, sh: m_sh};
                if (a_ok && fr_hit) o_we[fr_w] = 1'b1;
                l_ra = {a_b, a_idx};
                b_ra = badr(a_b, word_of(a_idx));
            end
            ALAD: begin
                l_we = 1'b1;
                l_wd = (b_rd & onehot(r_idx)) != 0 ? l_rd + m_sh : m_sh;
                b_we = 1'b1;
                b_wd = b_rd | onehot(r_idx);
            end
            RBKT: begin
                o_wd = mt_e;
                o_wd.sh = mt_e.sh - r_dec;
                o_wd.v  = mt_e.sh != r_dec;
                if (mt_hit) o_we[mt_w] = 1'b1;
                l_ra = {BB'({mt_e.slot, mt_e.side}), mt_e.idx};
                b_ra = badr(BB'({mt_e.slot, mt_e.side}), word_of(mt_e.idx));
            end
            RLAD: begin
                l_we = 1'b1;
                l_wd = l_rd - r_take;
                b_we = 1'b1;
                b_wd = l_rd == r_take ? b_rd & ~onehot(r_idx) : b_rd;
            end
            TOP:  b_ra = badr(dirty_b, t_w);
            TOP1: l_ra = {dirty_b, t_idx};
            CLR: begin
                o_we = '1;                       // o_wd = 0: invalid
                b_we = 32'(ccnt) < NB * LW;
                b_wa = BAW'(ccnt);
            end
            default: ;
        endcase
    end

    assign msg_rdy = st == IDLE;
    assign idle    = st == IDLE && !clear;

    // ---- the state machine ------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= CLR; ccnt <= '0;
            m_op <= OP_ADD; m_slot <= '0; m_side <= 1'b0; m_sok <= 1'b0; m_ref <= '0; m_nref <= '0;
            m_sh <= '0; m_px <= '0; dirty <= 1'b0; dirty_b <= '0;
            ax <= '0; a_lt <= 1'b0; a_in <= 1'b0; a_idx <= '0;
            r_b <= '0; r_idx <= '0; r_take <= '0; t_wq <= '0; t_idxq <= '0;
            summ <= '0; top_v <= '0; top_idx <= '0; top_q <= '0;
            ev_rej <= 1'b0; ev_full <= 1'b0; ev_unk <= 1'b0;
        end else begin
            ev_rej <= 1'b0; ev_full <= 1'b0; ev_unk <= 1'b0;
            if (clear) begin
                st <= CLR; ccnt <= '0;
            end else case (st)
                CLR: begin
                    ccnt <= ccnt + 1'b1;
                    if (ccnt == CB'(NCLR - 1)) begin
                        st <= IDLE;
                        summ <= '0; top_v <= '0; top_idx <= '0; top_q <= '0;
                    end
                end
                IDLE: if (msg_v) begin
                    m_op <= op; m_slot <= slot; m_side <= side; m_sok <= side_ok;
                    m_ref <= ref_no; m_nref <= nref; m_sh <= shares; m_px <= price;
                    dirty <= 1'b0;
                    st <= op == OP_ADD ? ACHK : RRD;
                end
                ACHK: begin
                    ax   <= m_px - base[m_slot];
                    a_lt <= m_px < base[m_slot];
                    st   <= ADIV;
                end
                ADIV: begin
                    a_in  <= ax < 32'(LEVELS * TICK);
                    a_idx <= LB'(a_mul >> 19);
                    st    <= AOK;
                end
                AOK: begin
                    r_b <= a_b; r_idx <= a_idx;
                    if (!a_ok) begin
                        ev_rej <= 1'b1;
                        st <= dirty ? TOP : IDLE;
                    end else if (!fr_hit) begin
                        ev_full <= 1'b1;
                        st <= dirty ? TOP : IDLE;
                    end else
                        st <= ALAD;
                end
                ALAD: begin
                    summ[r_b][word_of(r_idx)] <= 1'b1;
                    dirty <= 1'b1; dirty_b <= r_b;
                    st <= TOP;
                end
                RRD: st <= RBKT;
                RBKT: begin
                    r_b <= BB'({mt_e.slot, mt_e.side}); r_idx <= mt_e.idx; r_take <= r_dec;
                    if (!mt_hit) begin
                        ev_unk <= 1'b1;
                        st <= IDLE;
                    end else
                        st <= RLAD;
                end
                RLAD: begin
                    if (l_rd == r_take)
                        summ[r_b][word_of(r_idx)] <= (b_rd & ~onehot(r_idx)) != 0;
                    dirty <= 1'b1; dirty_b <= r_b;
                    if (m_op == OP_REPL) begin
                        // the new order: the original's slot and side, the new price and shares
                        m_slot <= SB'(r_b >> 1); m_side <= r_b[0]; m_sok <= 1'b1;
                        m_ref <= m_nref; m_op <= OP_ADD;
                        st <= ACHK;
                    end else
                        st <= TOP;
                end
                TOP: begin
                    t_wq <= t_w;
                    if (t_s == '0) begin
                        top_v[dirty_b] <= 1'b0; top_idx[dirty_b] <= '0; top_q[dirty_b] <= '0;
                        st <= IDLE;
                    end else
                        st <= TOP1;
                end
                TOP1: begin
                    t_idxq <= t_idx;
                    st <= TOP2;
                end
                TOP2: begin
                    top_v[dirty_b] <= 1'b1; top_idx[dirty_b] <= t_idxq; top_q[dirty_b] <= l_rd;
                    st <= IDLE;
                end
                default: st <= IDLE;
            endcase
        end
    end

    // bucket reads: IDLE presents the incoming message's reference (o_ra above), so the bucket
    // is in o_rd by ADIV (add) or RBKT (reduce: RRD waits a clock to line up). ACHK and RRD
    // keep the address on m_ref, which holds the same reference.
    // A replace's add reads the new reference's bucket in ACHK (o_ra = m_ref = the new one).
endmodule
