// The database half of the key-value store: everything that touches DDR2. kv_cmd (the protocol)
// asks for one operation at a time (kv_pkg::op_t); this module turns it into DDR2 word reads and
// masked writes through ddr_bridge's command port, exactly as kv_model.KVS does it (the tests
// compare the DDR2 contents byte for byte, not only the answers).
//
// Layout (kv_model docstring): words 0 .. 2^HB-1 are the index, 2^HB buckets of four 32-bit
// entries {valid, tag[7:0], item word address[22:0]}; then NPAGES pages of 2^PW words, each
// carved into one slab class's slots. An item: word 0 = {flags, exptime, hash B, hash A},
// word 1 = {0, ref, live, class, key length, value length, cas}, then key and value bytes.
//
// Operations (kv_pkg::op_t):
//   LOOKUP   read both buckets; for each entry whose tag matches (bucket 1's four, then bucket
//            2's), read the item's header and key words and compare the whole key (kv_cmd's key
//            buffer, read here through kb_row/kb_q). A match that has expired or was flushed is
//            unlinked on the spot (entry cleared, live byte 0) and reported as a miss.
//   ALLOC    carve a slot of the size's class from its current page, else take the next free
//            page, else run the class's CLOCK hand (at most SWEEP candidates with ref passed
//            over; dead slots and expired items are taken first; the slot `protect` is never
//            taken). Unlinking an item found by the hand reads its buckets to find its entry.
//   WRITE    the two header words from the inputs, then the key and value from kv_cmd's build
//            buffer (bb_row/bb_q, one row = one word, bytes past the item zeroed)
//   LINKHIT, LINKNEW, DEL, KILL, SETEXP, SETREF: single masked word writes (LINKNEW reads the
//            buckets first to find a free entry, or evicts the entry `victim` points at)
//   RDVAL    stream the value bytes (val_v/val_d/val_rdy) starting in the middle of a word
//
// Reads: a read engine issues rq_left reads from rq_addr up while fewer than FD words are
// either in flight or waiting in the response FIFO, so the FIFO (FD words) can't overflow
// (ddr_bridge's responses have no backpressure). The operation pops words in order.
// After reset the whole index is written with zeros (2^HB words); `ready` rises after that.
module kv_store #(
    parameter int HB     = 20,       // index: 2^HB buckets (2^HB words)
    parameter int PW     = 16,       // a page is 2^PW words
    parameter int NPAGES = 112,
    parameter int SWEEP  = 16,
    parameter int FD     = 32        // read FIFO depth (<= ddr_bridge RSP_DEPTH)
)(
    input  logic          clk,
    input  logic          rst_n,
    input  logic          calib,
    output logic          ready,
    // operation
    input  logic          op_v,
    input  kv_pkg::op_t   op,
    output logic          busy,
    output logic          done,          // one clock: the operation finished, results valid
    input  logic [7:0]    klen,
    input  logic [31:0]   ha,
    input  logic [31:0]   hb,
    output logic [3:0]    kb_row,
    input  logic [127:0]  kb_q,          // key buffer row kb_row (asynchronous read)
    input  logic [11:0]   size,
    input  logic [22:0]   protect,
    input  logic [22:0]   addr,
    input  logic [31:0]   w_exptime,
    input  logic [31:0]   w_flags,
    input  logic [63:0]   w_cas,
    input  logic [15:0]   w_vlen,
    input  logic [7:0]    w_ref,
    output logic [6:0]    bb_row,
    input  logic [127:0]  bb_q,          // build buffer row bb_row of the clock before
    input  logic [31:0]   now_s,
    input  logic [63:0]   flush_cas,
    // results
    output logic          hit,
    output logic          oom,
    output logic [22:0]   it_addr,
    output logic [22:0]   alloc_addr,
    output logic [31:0]   it_exptime,
    output logic [31:0]   it_flags,
    output logic [63:0]   it_cas,
    output logic [15:0]   it_vlen,
    output logic [7:0]    it_ref,
    // value bytes (RDVAL)
    output logic          val_v,
    output logic [7:0]    val_d,
    input  logic          val_rdy,
    // events (one clock each)
    output logic          ev_curr_inc,
    output logic          ev_curr_dec,
    output logic          ev_total,
    output logic          ev_evict,
    output logic          ev_reclaim,
    output logic          ev_conflict,
    output logic          ev_expired,
    output logic          ev_flushed,
    output logic [7:0]    pages_used,    // pages handed to a class so far (stats)
    // ddr_bridge's command port
    output logic          c_valid,
    input  logic          c_ready,
    output logic          c_we,
    output logic [22:0]   c_addr,
    output logic [127:0]  c_wdata,
    output logic [15:0]   c_wbe,
    input  logic          r_valid,
    input  logic [127:0]  r_data
);
    import kv_pkg::*;
    localparam logic [22:0] TBASE = 23'(1) << HB;
    localparam logic [22:0] PWORDS = 23'(1) << PW;
    localparam int PB = NPAGES > 1 ? $clog2(NPAGES) : 1;
    localparam int FB = $clog2(FD);

    typedef enum logic [5:0] {
        S_WAIT, S_CLEAR, S_IDLE, S_DONE,
        S_SW,                                   // one masked word write (sw_*), then sw_ret
        LK_R1, LK_R2, LK_P1, LK_P2, LK_SCAN, LK_ITEM, LK_DEC, LK_ZAP,
        AL_START, AL_HAND, AL_PG, AL_RD, AL_DEC, AL_RECL, AL_EVICT,
        UL_RD1, UL_P1, UL_RD2, UL_P2, UL_KILL,
        WR_H0, WR_H1, WR_DQ, WR_D,
        LH_KILL, LN_R1, LN_R2, LN_P1, LN_P2, LN_PICK, LN_ENT,
        DL_KILL, RV_POP, RV_OUT
    } st_t;
    st_t st, sw_ret, ul_ret;

    // ---- the read engine and its FIFO ------------------------------------------------------------
    logic [22:0]  rq_addr;
    logic [7:0]   rq_left;
    logic [FB:0]  nfl, fcnt;                    // reads in flight, words in the FIFO
    logic [127:0] fifo [FD];
    logic [FB-1:0] fwp, frp;
    logic [127:0] head;
    logic         pop, rd_req, wv;
    logic [22:0]  wa;
    logic [127:0] wd;
    logic [15:0]  wbe;
    assign head   = fifo[frp];
    assign rd_req = rq_left != 0 && (nfl + fcnt) < (FB+1)'(FD) && !wv;
    assign c_valid = wv || rd_req;
    assign c_we    = wv;
    assign c_addr  = wv ? wa : rq_addr;
    assign c_wdata = wd;
    assign c_wbe   = wbe;
    always_ff @(posedge clk) if (r_valid) fifo[fwp] <= r_data;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            nfl <= '0; fcnt <= '0; fwp <= '0; frp <= '0;
        end else begin
            nfl  <= nfl + (FB+1)'(c_valid && c_ready && !c_we) - (FB+1)'(r_valid);
            fcnt <= fcnt + (FB+1)'(r_valid) - (FB+1)'(pop);
            if (r_valid) fwp <= fwp + 1'b1;
            if (pop)     frp <= frp + 1'b1;
        end
    end

    // ---- operation registers ----------------------------------------------------------------
    logic [22:0]  b1, b2, sw_a, ul_a, ka, hand_a;
    logic [127:0] bw1, bw2, sw_d, hdr0, hdr1;
    logic [15:0]  sw_be;
    logic [31:0]  ul_ha, ul_hb;
    logic [2:0]   cand, vic;
    logic [22:0]  hit_b;
    logic [1:0]   hit_e;
    logic [4:0]   pi, ntot;                     // item words popped / to pop (LOOKUP)
    logic         mism;
    logic [7:0]   wi, nw;                        // words written / to write (WRITE)
    logic [15:0]  vleft;
    logic [3:0]   lane;
    logic [127:0] vreg;
    logic [3:0]   cl;
    logic [7:0]   swc;                           // the class's slot words
    logic [5:0]   n_sw;                          // candidates looked at in this sweep
    logic [HB-1:0] clr;
    logic         hdr_n;
    // per class
    logic [NCLS-1:0]       cur_v;
    logic [PB-1:0]         cur_page  [NCLS];
    logic [22:0]           carve     [NCLS];
    logic [PB-1:0]         hand_page [NCLS];
    logic [22:0]           hand      [NCLS];
    logic [3:0]            own       [NPAGES];
    logic [PB:0]           next_page;
    assign pages_used = 8'(next_page);
    logic [PB-1:0]         pg;

    function automatic logic [22:0] pbase(input logic [PB-1:0] p);
        return TBASE + (23'(p) << PW);
    endfunction
    function automatic logic [31:0] ent(input logic [127:0] w, input logic [2:0] i);
        return w[32*i[1:0] +: 32];
    endfunction
    function automatic logic [22:0] ent_ptr(input logic [127:0] w, input logic [2:0] i);
        return w[32*i[1:0] +: 23];
    endfunction
    function automatic logic ent_v(input logic [127:0] w, input logic [2:0] i);
        return w[32*i[1:0] + 31];
    endfunction
    function automatic logic [127:0] rep32(input logic [31:0] v);
        return {v, v, v, v};
    endfunction
    function automatic logic dead(input logic [31:0] exptime, input logic [63:0] cas);
        return (exptime != 0 && exptime <= now_s) || cas < flush_cas;
    endfunction

    // the two buckets of a key
    logic [22:0] kb1, kb2;
    always_comb begin
        kb1 = 23'(ha[HB-1:0]);
        kb2 = 23'(hb[HB-1:0]);
        if (kb2 == kb1) kb2 = kb1 ^ 23'd1;
    end
    logic [22:0] ub1, ub2;                       // ... of the item being unlinked
    always_comb begin
        ub1 = 23'(ul_ha[HB-1:0]);
        ub2 = 23'(ul_hb[HB-1:0]);
        if (ub2 == ub1) ub2 = ub1 ^ 23'd1;
    end

    // LOOKUP: the next candidate entry at or after `cand` whose tag matches
    logic       c_found;
    logic [2:0] c_idx;
    logic [7:0] tag;
    assign tag = ha[31:24];
    always_comb begin
        c_found = 1'b0;
        c_idx   = 3'd0;
        for (int i = 7; i >= 0; i--) begin
            logic [31:0] e;
            e = ent(i < 4 ? bw1 : bw2, 3'(i));
            if (3'(i) >= cand && e[31] && e[30:23] == tag) begin
                c_found = 1'b1;
                c_idx   = 3'(i);
            end
        end
    end

    // LINKNEW: the first free entry
    logic       f_found;
    logic [2:0] f_idx;
    always_comb begin
        f_found = 1'b0;
        f_idx   = 3'd0;
        for (int i = 7; i >= 0; i--)
            if (!ent_v(i < 4 ? bw1 : bw2, 3'(i))) begin
                f_found = 1'b1;
                f_idx   = 3'(i);
            end
    end
    // unlink: the entry in bw1 (head word) that points at ul_a
    logic       u_found;
    logic [1:0] u_idx;
    always_comb begin
        u_found = 1'b0;
        u_idx   = 2'd0;
        for (int i = 3; i >= 0; i--) begin
            logic [31:0] e;
            e = head[32*i +: 32];
            if (e[31] && e[22:0] == ul_a) begin
                u_found = 1'b1;
                u_idx   = 2'(i);
            end
        end
    end

    // key compare of item word pi (>= 2) against key buffer row pi-2
    logic [7:0]  kbase;
    logic        k_eq;
    assign kb_row = 4'(pi - 5'd2);
    assign kbase  = {pi[3:0] - 4'd2, 4'd0};
    always_comb begin
        k_eq = 1'b1;
        for (int l = 0; l < 16; l++)
            if ({1'b0, kbase} + 9'(l) < {1'b0, klen} && head[8*l +: 8] != kb_q[8*l +: 8]) k_eq = 1'b0;
    end

    // WRITE: the build buffer row for word wi (wi >= 2), bytes past the item zeroed
    logic [11:0]  isz;                          // the item's bytes
    logic [127:0] wdat;
    assign isz    = 12'(HDR) + 12'(klen) + 12'(w_vlen);
    assign bb_row = 7'(wi - 8'd2);
    always_comb begin
        for (int l = 0; l < 16; l++)
            wdat[8*l +: 8] = ({wi, 4'd0} + 12'(l) < isz) ? bb_q[8*l +: 8] : 8'h00;
    end

    // ---- DDR2 writes: whatever the state writes this clock -----------------------------------------
    always_comb begin
        wv = 1'b0; wa = '0; wd = '0; wbe = '0;
        case (st)
            S_CLEAR: begin wv = 1'b1; wa = 23'(clr); wbe = 16'hFFFF; end
            S_SW:    begin wv = 1'b1; wa = sw_a; wd = sw_d; wbe = sw_be; end
            WR_H0:   begin wv = 1'b1; wa = addr; wbe = 16'hFFFF; wd = {w_flags, w_exptime, hb, ha}; end
            WR_H1:   begin
                wv = 1'b1; wa = addr + 23'd1; wbe = 16'hFFFF;
                wd = {16'h0, w_ref, 8'd1, 4'd0, cls_of(isz), klen, w_vlen, w_cas};
            end
            WR_D:    begin wv = 1'b1; wa = addr + 23'(wi); wbe = 16'hFFFF; wd = wdat; end
            default: ;
        endcase
    end
    logic wacc;                                  // this clock's write is taken
    assign wacc = wv && c_ready;

    // ---- the operations ---------------------------------------------------------------------------
    assign busy  = st != S_IDLE;
    assign val_v = st == RV_OUT;
    assign val_d = vreg[8*lane +: 8];
    assign pop   = fcnt != 0 && (st == LK_P1 || st == LK_P2 || st == LK_ITEM || st == AL_RD ||
                                 st == UL_P1 || st == UL_P2 || st == LN_P1 || st == LN_P2 || st == RV_POP);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_WAIT; sw_ret <= S_IDLE; ul_ret <= S_IDLE;
            ready <= 1'b0; done <= 1'b0; clr <= '0;
            rq_addr <= '0; rq_left <= '0;
            hit <= 1'b0; oom <= 1'b0; it_addr <= '0; alloc_addr <= '0;
            it_exptime <= '0; it_flags <= '0; it_cas <= '0; it_vlen <= '0; it_ref <= '0;
            b1 <= '0; b2 <= '0; bw1 <= '0; bw2 <= '0; sw_a <= '0; sw_d <= '0; sw_be <= '0;
            ul_a <= '0; ul_ha <= '0; ul_hb <= '0; ka <= '0; hand_a <= '0;
            hdr0 <= '0; hdr1 <= '0; cand <= '0; vic <= '0; hit_b <= '0; hit_e <= '0;
            pi <= '0; ntot <= '0; mism <= 1'b0; wi <= '0; nw <= '0; vleft <= '0; lane <= '0;
            vreg <= '0; cl <= '0; swc <= '0; n_sw <= '0; pg <= '0;
            cur_v <= '0; next_page <= '0;   // (the class arrays and own[] mean nothing until these say so)
            {ev_curr_inc, ev_curr_dec, ev_total, ev_evict, ev_reclaim, ev_conflict, ev_expired, ev_flushed} <= '0;
        end else begin
            done <= 1'b0;
            {ev_curr_inc, ev_curr_dec, ev_total, ev_evict, ev_reclaim, ev_conflict, ev_expired, ev_flushed} <= '0;
            if (c_valid && c_ready && !c_we) begin
                rq_left <= rq_left - 1'b1;
                rq_addr <= rq_addr + 1'b1;
            end
            case (st)
                // ---- start-up: clear the index ----------------------------------------------------
                S_WAIT: if (calib) st <= S_CLEAR;
                S_CLEAR: if (wacc) begin
                    clr <= clr + 1'b1;
                    if (&clr) begin st <= S_IDLE; ready <= 1'b1; end
                end
                S_IDLE: if (op_v) begin
                    case (op)
                        OP_LOOKUP: begin
                            hit <= 1'b0; b1 <= kb1; b2 <= kb2;
                            rq_addr <= kb1; rq_left <= 8'd1; st <= LK_R1;
                        end
                        OP_ALLOC:   begin oom <= 1'b0; cl <= cls_of(size); swc <= cls_words(cls_of(size)); st <= AL_START; end
                        OP_WRITE:   begin nw <= 8'd2 + 8'((12'(klen) + 12'(w_vlen) + 12'd15) >> 4); st <= WR_H0; end
                        OP_LINKHIT: begin
                            sw_a <= hit_b; sw_be <= 16'hF << (4 * hit_e);
                            sw_d <= rep32({1'b1, tag, addr}); sw_ret <= LH_KILL; st <= S_SW;
                        end
                        OP_LINKNEW: begin rq_addr <= kb1; rq_left <= 8'd1; b1 <= kb1; b2 <= kb2; st <= LN_R1; end
                        OP_DEL: begin
                            sw_a <= hit_b; sw_be <= 16'hF << (4 * hit_e); sw_d <= '0;
                            sw_ret <= DL_KILL; st <= S_SW;
                        end
                        OP_KILL: begin
                            sw_a <= addr + 23'd1; sw_be <= 16'h1000; sw_d <= '0; sw_ret <= S_DONE; st <= S_SW;
                        end
                        OP_SETEXP: begin
                            sw_a <= it_addr; sw_be <= 16'h0F00; sw_d <= rep32(w_exptime); sw_ret <= S_DONE; st <= S_SW;
                        end
                        OP_SETREF: begin
                            sw_a <= it_addr + 23'd1; sw_be <= 16'h2000; sw_d <= {8{16'h0101}};
                            sw_ret <= S_DONE;
                            st <= it_ref == 8'd0 ? S_SW : S_DONE;
                        end
                        OP_RDVAL: begin
                            if (it_vlen == 16'd0) st <= S_DONE;
                            else begin
                                rq_addr <= it_addr + 23'd2 + 23'(klen[7:4]);
                                rq_left <= 8'((((16'(klen) + it_vlen - 16'd1) >> 4) - 16'(klen[7:4])) + 16'd1);
                                lane <= klen[3:0]; vleft <= it_vlen; st <= RV_POP;
                            end
                        end
                        default: st <= S_DONE;
                    endcase
                end
                S_DONE: begin done <= 1'b1; st <= S_IDLE; end
                S_SW: if (wacc) st <= sw_ret;

                // ---- LOOKUP --------------------------------------------------------------------
                LK_R1: if (rq_left == 0 || (c_valid && c_ready && !c_we)) begin
                    rq_addr <= b2; rq_left <= 8'd1; st <= LK_R2;
                end
                LK_R2: st <= LK_P1;
                LK_P1: if (pop) begin bw1 <= head; st <= LK_P2; end
                LK_P2: if (pop) begin bw2 <= head; cand <= 3'd0; st <= LK_SCAN; end
                LK_SCAN: begin
                    if (!c_found) st <= S_DONE;
                    else begin
                        cand <= c_idx;
                        ka <= ent_ptr(c_idx < 4 ? bw1 : bw2, c_idx);
                        rq_addr <= ent_ptr(c_idx < 4 ? bw1 : bw2, c_idx);
                        ntot <= 5'd2 + 5'((9'(klen) + 9'd15) >> 4);
                        rq_left <= 8'd2 + 8'((9'(klen) + 9'd15) >> 4);
                        pi <= '0; mism <= 1'b0; st <= LK_ITEM;
                    end
                end
                LK_ITEM: if (pop) begin
                    if (pi == 5'd0) hdr0 <= head;
                    if (pi == 5'd1) begin
                        hdr1 <= head;
                        if (head[87:80] != klen) mism <= 1'b1;
                    end
                    if (pi >= 5'd2 && !k_eq) mism <= 1'b1;
                    pi <= pi + 1'b1;
                    if (pi + 1'b1 == ntot) st <= LK_DEC;
                end
                LK_DEC: begin
                    if (mism) begin
                        if (cand == 3'd7) st <= S_DONE;
                        else begin cand <= cand + 1'b1; st <= LK_SCAN; end
                    end else begin
`ifndef SYNTHESIS
                        assert (hdr1[103:96] == 8'd1) else $error("kv_store: indexed item %h isn't live", ka);
`endif
                        hit_b <= cand < 4 ? b1 : b2;
                        hit_e <= cand[1:0];
                        it_addr <= ka;
                        it_exptime <= hdr0[95:64]; it_flags <= hdr0[127:96];
                        it_cas <= hdr1[63:0]; it_vlen <= hdr1[79:64]; it_ref <= hdr1[111:104];
                        if (dead(hdr0[95:64], hdr1[63:0])) begin
                            // gone: lazily out of the index (entry cleared, item dead), a miss
                            if (hdr1[63:0] < flush_cas) ev_flushed <= 1'b1;
                            else                        ev_expired <= 1'b1;
                            ev_curr_dec <= 1'b1;
                            sw_a <= cand < 4 ? b1 : b2; sw_be <= 16'hF << (4 * cand[1:0]); sw_d <= '0;
                            sw_ret <= LK_ZAP; st <= S_SW;
                        end else begin
                            hit <= 1'b1;
                            st <= S_DONE;
                        end
                    end
                end
                LK_ZAP: begin
                    sw_a <= ka + 23'd1; sw_be <= 16'h1000; sw_d <= '0; sw_ret <= S_DONE; st <= S_SW;
                end

                // ---- ALLOC ---------------------------------------------------------------------
                AL_START: begin
                    if (cur_v[cl] && carve[cl] + 23'(swc) <= pbase(cur_page[cl]) + PWORDS) begin
                        alloc_addr <= carve[cl];
                        carve[cl] <= carve[cl] + 23'(swc);
                        st <= S_DONE;
                    end else if (next_page < (PB+1)'(NPAGES)) begin
                        next_page <= next_page + 1'b1;
                        own[PB'(next_page)] <= cl;
                        if (!cur_v[cl]) begin
                            hand_page[cl] <= PB'(next_page);
                            hand[cl] <= pbase(PB'(next_page));
                        end
                        cur_v[cl] <= 1'b1;
                        cur_page[cl] <= PB'(next_page);
                        carve[cl] <= pbase(PB'(next_page)) + 23'(swc);
                        alloc_addr <= pbase(PB'(next_page));
                        st <= S_DONE;
                    end else if (!cur_v[cl]) begin
                        oom <= 1'b1;
                        st <= S_DONE;
                    end else begin
                        n_sw <= '0;
                        st <= AL_HAND;
                    end
                end
                AL_HAND: begin                   // read the slot under the hand, move the hand on
                    hand_a <= hand[cl];
                    rq_addr <= hand[cl]; rq_left <= 8'd2;
                    if (hand[cl] + 23'(swc) + 23'(swc) > pbase(hand_page[cl]) + PWORDS) begin
                        pg <= hand_page[cl] == PB'(NPAGES - 1) ? '0 : hand_page[cl] + 1'b1;
                        st <= AL_PG;
                    end else begin
                        hand[cl] <= hand[cl] + 23'(swc);
                        st <= AL_RD;
                    end
                end
                AL_PG: begin                     // the class's next page (wrapping)
                    if (own[pg] == cl) begin
                        hand_page[cl] <= pg;
                        hand[cl] <= pbase(pg);
                        st <= AL_RD;
                    end else pg <= pg == PB'(NPAGES - 1) ? '0 : pg + 1'b1;
                end
                AL_RD: if (pop) begin            // header word 0, then word 1
                    if (!hdr_n) hdr0 <= head;
                    else begin hdr1 <= head; st <= AL_DEC; end
                end
                AL_DEC: begin
                    n_sw <= n_sw + 1'b1;
                    if (hdr1[103:96] == 8'd0) begin
                        alloc_addr <= hand_a; st <= S_DONE;
                    end else if (hand_a == protect) begin
                        st <= AL_HAND;
                    end else if (dead(hdr0[95:64], hdr1[63:0])) begin
                        ul_a <= hand_a; ul_ha <= hdr0[31:0]; ul_hb <= hdr0[63:32];
                        ul_ret <= AL_RECL; st <= UL_RD1;
                    end else if (hdr1[111:104] != 8'd0 && n_sw < 6'(SWEEP - 1)) begin
                        sw_a <= hand_a + 23'd1; sw_be <= 16'h2000; sw_d <= '0;
                        sw_ret <= AL_HAND; st <= S_SW;
                    end else begin
                        ul_a <= hand_a; ul_ha <= hdr0[31:0]; ul_hb <= hdr0[63:32];
                        ul_ret <= AL_EVICT; st <= UL_RD1;
                    end
                end
                AL_RECL:  begin ev_reclaim <= 1'b1; alloc_addr <= hand_a; st <= S_DONE; end
                AL_EVICT: begin ev_evict <= 1'b1;   alloc_addr <= hand_a; st <= S_DONE; end

                // ---- unlink ul_a (hashes ul_ha/ul_hb): find its entry, clear it, kill the item -----
                UL_RD1: begin rq_addr <= ub1; rq_left <= 8'd1; st <= UL_P1; end
                UL_P1: if (pop) begin
                    if (u_found) begin
                        ev_curr_dec <= 1'b1;
                        sw_a <= ub1; sw_be <= 16'hF << (4 * u_idx); sw_d <= '0;
                        sw_ret <= UL_KILL; st <= S_SW;
                    end else st <= UL_RD2;
                end
                UL_RD2: begin rq_addr <= ub2; rq_left <= 8'd1; st <= UL_P2; end
                UL_P2: if (pop) begin
                    if (u_found) begin
                        ev_curr_dec <= 1'b1;
                        sw_a <= ub2; sw_be <= 16'hF << (4 * u_idx); sw_d <= '0;
                        sw_ret <= UL_KILL; st <= S_SW;
                    end else begin
`ifndef SYNTHESIS
                        $error("kv_store: live item %h is in neither bucket", ul_a);
`endif
                        st <= UL_KILL;
                    end
                end
                UL_KILL: begin
                    sw_a <= ul_a + 23'd1; sw_be <= 16'h1000; sw_d <= '0; sw_ret <= ul_ret; st <= S_SW;
                end

                // ---- WRITE ---------------------------------------------------------------------
                WR_H0: if (wacc) st <= WR_H1;
                WR_H1: if (wacc) begin
                    wi <= 8'd2;
                    st <= nw == 8'd2 ? S_DONE : WR_DQ;
                end
                WR_DQ: st <= WR_D;               // bb_row = wi - 2 is read this clock
                WR_D: if (wacc) begin
                    wi <= wi + 1'b1;
                    st <= wi + 1'b1 == nw ? S_DONE : WR_DQ;
                end

                // ---- LINKHIT, DEL: then the old item dies ----------------------------------------
                LH_KILL: begin
                    ev_total <= 1'b1;
                    sw_a <= it_addr + 23'd1; sw_be <= 16'h1000; sw_d <= '0; sw_ret <= S_DONE; st <= S_SW;
                end
                DL_KILL: begin
                    ev_curr_dec <= 1'b1;
                    sw_a <= it_addr + 23'd1; sw_be <= 16'h1000; sw_d <= '0; sw_ret <= S_DONE; st <= S_SW;
                end

                // ---- LINKNEW ---------------------------------------------------------------------
                LN_R1: if (rq_left == 0 || (c_valid && c_ready && !c_we)) begin
                    rq_addr <= b2; rq_left <= 8'd1; st <= LN_R2;
                end
                LN_R2: st <= LN_P1;
                LN_P1: if (pop) begin bw1 <= head; st <= LN_P2; end
                LN_P2: if (pop) begin bw2 <= head; st <= LN_PICK; end
                LN_PICK: begin
                    ev_total <= 1'b1;
                    if (f_found) begin
                        ev_curr_inc <= 1'b1;
                        sw_a <= f_idx < 4 ? b1 : b2; sw_be <= 16'hF << (4 * f_idx[1:0]);
                        sw_d <= rep32({1'b1, tag, addr}); sw_ret <= S_DONE; st <= S_SW;
                    end else begin               // all eight taken: evict the victim's item
                        ev_evict <= 1'b1; ev_conflict <= 1'b1;
                        cand <= vic; vic <= vic + 1'b1;
                        sw_a <= ent_ptr(vic < 4 ? bw1 : bw2, vic) + 23'd1; sw_be <= 16'h1000; sw_d <= '0;
                        sw_ret <= LN_ENT; st <= S_SW;
                    end
                end
                LN_ENT: begin
                    sw_a <= cand < 4 ? b1 : b2; sw_be <= 16'hF << (4 * cand[1:0]);
                    sw_d <= rep32({1'b1, tag, addr}); sw_ret <= S_DONE; st <= S_SW;
                end

                // ---- RDVAL -----------------------------------------------------------------------
                RV_POP: if (pop) begin vreg <= head; st <= RV_OUT; end
                RV_OUT: if (val_rdy) begin
                    lane <= lane + 1'b1;
                    vleft <= vleft - 1'b1;
                    if (vleft == 16'd1) st <= S_DONE;
                    else if (lane == 4'd15) st <= RV_POP;
                end
                default: st <= S_IDLE;
            endcase
        end
    end

    // AL_RD: the first popped word is header word 0, the second word 1
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)                 hdr_n <= 1'b0;
        else if (st != AL_RD)       hdr_n <= 1'b0;
        else if (pop)               hdr_n <= 1'b1;
endmodule
