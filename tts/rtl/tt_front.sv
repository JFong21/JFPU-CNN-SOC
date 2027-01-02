// The front end: characters in, phrases of phoneme tokens out (into the phrase RAM, with a descriptor
// queue for the frame engine). Bit exact with tts_model.Front.
//
//   letters (and an apostrophe inside a word) gather in a word buffer (20 letters; longer words are
//   cut); digits in a digit buffer (6). Anything else ends the word / number: , ; : end a phrase with
//   a comma's tune, . ! CR LF a statement's, ? a question's. A byte with bit 7 set speaks one letter's
//   (or digit's) name (spelling mode) and ends the phrase.
//
//   a word: a single letter other than a and i is its letter name; otherwise a binary search of the
//   exceptions dictionary (2048 entries, sorted; 11 probes, each comparing the word with an entry's
//   key byte by byte); a miss goes to the letter-to-sound tree: for each letter, walk from the root
//   while a child matches the letter at the next context position (order TT_ORDER: the letter, R1, L1,
//   R2, L2, ...); the deepest node's class gives 0..2 phonemes. Then exactly one primary stress
//   (lts.fix_stress).
//   a number: 1..4 digits without a leading zero are read as a number ("two thousand twenty seven"),
//   anything else digit by digit; the words come straight from the dictionary (TT_NUMIX).
//
// Tokens: {src (1 dictionary, 0 rules), word start, function word, code}. A phrase is cut (with a
// comma's tune) when it would pass TT_PMAX phonemes. Writes wait while the ring (512) or the
// descriptor queue (16) is full. Esc (abort): the buffers and the queue are dropped; the front end then
// waits for the frame engine to let go of its phrase and starts again with empty rings.
module tt_front #(
    parameter TREE_INIT = "tt_tree.hex",
    parameter CLS_INIT  = "tt_cls.hex",
    parameter DIDX_INIT = "tt_didx.hex",
    parameter DICT_INIT = "tt_dict.hex"
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        in_v,
    input  logic [7:0]  in_d,
    output logic        in_take,        // a clock: in_d consumed
    input  logic        abort,
    input  logic        pros_busy,      // the frame engine holds a phrase
    input  logic        pros_abq,       // the frame engine hasn't applied an abort yet
    // the phrase RAM (read port for the frame engine and the screen)
    input  logic [8:0]  ra,
    output logic [10:0] rd,
    input  logic [8:0]  ra2,
    output logic [10:0] rd2,
    // the descriptor queue
    output logic        q_v,
    output logic [8:0]  q_start,
    output logic [7:0]  q_len,
    output logic [1:0]  q_bt,
    input  logic        q_pop,
    input  logic        rel,
    input  logic [7:0]  rel_len,
    // trace (tests, screen): a word was looked up
    output logic        w_v,
    output logic        w_src,          // 1 dictionary
    output logic [15:0] n_words,
    output logic [15:0] n_rules
);
    `include "tt_cfg.svh"
    localparam int TAW = $clog2(TT_NNODE);
    localparam int DAW = $clog2(TT_NDATA);

    // ---- memories ------------------------------------------------------------------------------
    logic [35:0] tree [TT_NNODE];
    logic [15:0] clsr [512];
    logic [14:0] didx [2048];
    logic [7:0]  dict [TT_NDATA];
    initial begin
        $readmemh(TREE_INIT, tree);
        $readmemh(CLS_INIT, clsr);
        $readmemh(DIDX_INIT, didx);
        $readmemh(DICT_INIT, dict);
    end
    logic [TAW-1:0] t_a;
    logic [35:0]    t_q;
    logic [8:0]     c_a;
    logic [15:0]    c_q;
    logic [10:0]    x_a;
    logic [14:0]    x_q;
    logic [DAW-1:0] d_a;
    logic [7:0]     d_q;
    always_ff @(posedge clk) begin
        t_q <= tree[t_a];
        c_q <= clsr[c_a];
        x_q <= didx[x_a];
        d_q <= dict[d_a];
    end

    // phrase RAM: 512 x 11, one write port, two read ports
    logic [10:0] pram [512];
    logic        p_we;
    logic [8:0]  p_wa;
    logic [10:0] p_wd;
    always_ff @(posedge clk) begin
        if (p_we) pram[p_wa] <= p_wd;
        rd  <= pram[ra];
        rd2 <= pram[ra2];
    end

    // descriptor queue: 16 x {start, len, bt}
    logic [18:0] dq [16];
    logic [3:0]  dq_h, dq_t;
    logic [4:0]  dq_n;
    assign q_v = dq_n != 5'd0;
    assign {q_start, q_len, q_bt} = dq[dq_h];

    // ---- state ---------------------------------------------------------------------------------
    logic [4:0]  w [20];                 // word letters (symbols 1..27)
    logic [4:0]  wn;
    logic [3:0]  dg [6];
    logic [2:0]  dn;
    logic [8:0]  wr, cstart;
    logic [7:0]  cnt;                    // tokens in the phrase being built
    logic [9:0]  used;                   // live tokens in the ring
    logic [7:0]  wp [40];                // the rules' phonemes of a word
    logic [5:0]  wpn;

    typedef enum logic [5:0] {
        S_IDLE, S_DEC, S_NEXT, S_FW, S_FW1, S_SR0, S_SR1, S_SR2, S_SRW, S_SRD, S_ENT0, S_ENT1, S_ENT2,
        S_ENW, S_END, S_LT0, S_LT1, S_LTW, S_LTD, S_LTK, S_LKW, S_LKD, S_LTC, S_LCW, S_LCD, S_FX1, S_FX2, S_RUL, S_RU2,
        S_FD, S_NUMW, S_PUT, S_PUTW, S_PHR, S_ABW
    } st_t;
    st_t st;

    // a byte's actions, in the model's order
    localparam logic [2:0] A_NONE = 3'd0, A_FW = 3'd1, A_FD = 3'd2, A_APP = 3'd3, A_SPELL = 3'd4, A_PHR = 3'd5;
    logic [7:0]  b;
    logic [2:0]  act [4];
    logic [2:0]  ai;
    logic [1:0]  bt;

    wire [7:0] bl = (b[6:0] >= 7'h41 && b[6:0] <= 7'h5A) ? {1'b0, b[6:0] + 7'h20} : {1'b0, b[6:0]};
    wire       b_let = bl >= 8'h61 && bl <= 8'h7A;
    wire       b_dig = bl >= 8'h30 && bl <= 8'h39;
    wire       b_apo = bl == 8'h27;

    // emission
    logic [10:0] ent;                    // dictionary entry to emit
    logic [1:0]  eret;                   // after an entry: 0 the byte's next action, 1 the next number word
    logic        rules;                  // the token being put comes from the rules (S_RUL)
    logic        e_src, e_fw, e_first, cut;
    logic [7:0]  e_code;
    logic [1:0]  e_ph;                   // entry bytes: 0 key, 1 flag, 2 codes
    // binary search
    logic [10:0] s_idx, s_probe;
    logic [11:0] s_bit;
    logic [4:0]  s_j;
    // number words
    logic [4:0]  nw [6];
    logic [2:0]  nwn, nwi;
    // tree walk
    logic [4:0]  li;
    logic [3:0]  lvl;
    logic [TAW-1:0] kid;
    logic [5:0]  kleft;
    logic [8:0]  cls;
    logic [4:0]  feat;
    // stress fix
    logic [5:0]  fi, f1i, f2i, fni, fvi, tgt;
    logic [7:0]  wq;                     // wp[fi], registered
    logic        h1, h2, hn, hv;

    // the context letter at feature f for letter li (0 outside the word)
    always_comb begin
        int p;
        logic [3:0] f;
        f = TT_ORDER[lvl];
        if (f == 4'd0)      p = int'(li);
        else if (f <= 4'd4) p = int'(li) - int'(f);
        else                p = int'(li) + int'(f) - 4;
        feat = (p < 0 || p >= int'(wn)) ? 5'd0 : w[p[4:0]];
    end
    wire [4:0] kc = (s_j < wn) ? w[s_j] : 5'd0;           // the word's byte s_j (0 past the end)

    // The word letters' and the descriptor queue's writes, in processes of their own without a reset
    // (in the state machine's process, which has an asynchronous reset, Vivado would make them flip-
    // flops rather than LUT RAM: guide 31). Same conditions as the state machine's S_NEXT / A_APP and
    // S_PHR branches below, same clock.
    always_ff @(posedge clk)
        if (!abort && st == S_NEXT && ai != 3'd4 && act[ai[1:0]] == A_APP && !b_dig)
            w[wn] <= b_apo ? 5'd27 : 5'(bl - 8'h60);
    always_ff @(posedge clk)
        if (!abort && st == S_PHR && cnt != 8'd0 && dq_n != 5'd16) dq[dq_t] <= {cstart, cnt, cut ? 2'd1 : bt};

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; b <= '0; in_take <= 1'b0; ai <= '0; bt <= '0;
            for (int k = 0; k < 4; k++) act[k] <= A_NONE;
            wn <= '0; dn <= '0; wr <= '0; cstart <= '0; cnt <= '0; used <= '0; wpn <= '0;
            p_we <= 1'b0; p_wa <= '0; p_wd <= '0; dq_h <= '0; dq_t <= '0; dq_n <= '0;
            t_a <= '0; c_a <= '0; x_a <= '0; d_a <= '0; ent <= '0; eret <= '0; rules <= 1'b0;
            e_src <= 1'b0; e_fw <= 1'b0; e_first <= 1'b0; cut <= 1'b0; e_code <= '0; e_ph <= '0;
            s_idx <= '0; s_probe <= '0; s_bit <= '0; s_j <= '0; nwn <= '0; nwi <= '0; li <= '0; lvl <= '0;
            kid <= '0; kleft <= '0; cls <= '0; fi <= '0; wq <= '0; f1i <= '0; f2i <= '0; fni <= '0; fvi <= '0;
            tgt <= '0; h1 <= 1'b0; h2 <= 1'b0; hn <= 1'b0; hv <= 1'b0;
            w_v <= 1'b0; w_src <= 1'b0; n_words <= '0; n_rules <= '0;
        end else begin
            logic tok_w, push;
            tok_w = 1'b0;
            push  = 1'b0;
            in_take <= 1'b0;
            p_we    <= 1'b0;
            w_v     <= 1'b0;

            if (abort && st != S_ABW) begin
                st <= S_ABW;
                wn <= '0; dn <= '0; cnt <= '0;
            end else case (st)
                S_ABW: begin                   // wait for the frame engine to let go of its phrase
                    if (!pros_busy && !pros_abq && !abort) begin
                        wr <= '0; cstart <= '0; cnt <= '0; dq_h <= '0; dq_t <= '0;
                        st <= S_IDLE;
                    end
                end
                S_IDLE: if (in_v) begin
                    b       <= in_d;
                    in_take <= 1'b1;
                    st      <= S_DEC;
                end
                S_DEC: begin
                    for (int k = 0; k < 4; k++) act[k] <= A_NONE;
                    ai <= '0;
                    bt <= 2'd0;
                    if (b[7]) begin
                        act[0] <= A_FW; act[1] <= A_FD; act[2] <= A_SPELL; act[3] <= A_PHR; bt <= 2'd2;
                    end else if (b_let || (b_apo && wn != 5'd0)) begin
                        act[0] <= (dn != 3'd0) ? A_FD : A_NONE;
                        act[1] <= (wn == 5'd20) ? A_FW : A_NONE;
                        act[2] <= A_APP;
                    end else if (b_apo) begin
                        act[0] <= A_FD;
                    end else if (b_dig) begin
                        act[0] <= (wn != 5'd0) ? A_FW : A_NONE;
                        act[1] <= (dn == 3'd6) ? A_FD : A_NONE;
                        act[2] <= A_APP;
                    end else begin
                        act[0] <= A_FW;
                        act[1] <= A_FD;
                        if (bl == 8'h2C || bl == 8'h3B || bl == 8'h3A) begin
                            act[2] <= A_PHR; bt <= 2'd1;
                        end else if (bl == 8'h2E || bl == 8'h21 || bl == 8'h0D || bl == 8'h0A) begin
                            act[2] <= A_PHR; bt <= 2'd2;
                        end else if (bl == 8'h3F) begin
                            act[2] <= A_PHR; bt <= 2'd3;
                        end
                    end
                    st <= S_NEXT;
                end
                S_NEXT: begin
                    if (ai == 3'd4) st <= S_IDLE;
                    else begin
                        ai <= ai + 3'd1;
                        case (act[ai[1:0]])
                            A_FW:  st <= S_FW;
                            A_FD:  st <= S_FD;
                            A_APP: begin
                                if (b_dig) begin
                                    dg[dn] <= 4'(bl - 8'h30);
                                    dn     <= dn + 3'd1;
                                end else begin
                                    wn    <= wn + 5'd1;
                                end
                            end
                            A_SPELL: begin
                                if (b_let) begin
                                    ent <= TT_LETIX[5'(bl - 8'h61)]; eret <= 2'd0; st <= S_ENT0;
                                end else if (b_dig) begin
                                    ent <= TT_NUMIX[5'(bl - 8'h30)]; eret <= 2'd0; st <= S_ENT0;
                                end
                            end
                            A_PHR: begin
                                cut <= 1'b0;
                                st  <= S_PHR;
                            end
                            default: ;
                        endcase
                    end
                end
                // ---- flush the word -----------------------------------------------------------
                S_FW: begin                    // strip trailing apostrophes
                    if (wn == 5'd0) st <= S_NEXT;
                    else if (w[wn - 5'd1] == 5'd27) wn <= wn - 5'd1;
                    else st <= S_FW1;
                end
                S_FW1: begin
                    if (wn == 5'd1 && w[0] != 5'd1 && w[0] != 5'd9) begin
                        ent  <= TT_LETIX[w[0] - 5'd1];
                        eret <= 2'd0;
                        st   <= S_ENT0;
                    end else begin
                        s_idx <= '0;
                        s_bit <= 12'd1024;
                        st    <= S_SR0;
                    end
                end
                S_SR0: begin                   // probe s_idx | s_bit (the final check: s_idx)
                    s_probe <= s_idx | 11'(s_bit);
                    x_a     <= s_idx | 11'(s_bit);
                    st      <= S_SR1;
                end
                S_SR1: st <= S_SR2;
                S_SR2: begin
                    d_a <= DAW'(x_q);
                    s_j <= '0;
                    st  <= S_SRW;
                end
                S_SRW: st <= S_SRD;
                S_SRD: begin                   // entry byte d_q vs word byte kc
                    if (d_q == 8'(kc) && kc != 5'd0) begin
                        s_j <= s_j + 5'd1;
                        d_a <= d_a + DAW'(1);
                        st  <= S_SRW;
                    end else if (s_bit != 12'd0) begin
                        if (d_q <= 8'(kc)) s_idx <= s_probe;          // entry <= word
                        s_bit <= s_bit >> 1;
                        st    <= S_SR0;
                    end else if (d_q == 8'(kc)) begin                  // equal: a hit
                        ent  <= s_idx;
                        eret <= 2'd0;
                        st   <= S_ENT0;
                    end else st <= S_LT0;
                end
                // ---- emit a dictionary entry ----------------------------------------------------
                S_ENT0: begin
                    x_a     <= ent;
                    e_first <= 1'b1;
                    e_src   <= 1'b1;
                    e_ph    <= 2'd0;
                    rules   <= 1'b0;
                    w_v     <= 1'b1;
                    w_src   <= 1'b1;
                    n_words <= n_words + 16'd1;
                    st      <= S_ENT1;
                end
                S_ENT1: st <= S_ENT2;
                S_ENT2: begin
                    d_a <= DAW'(x_q);
                    st  <= S_ENW;
                end
                S_ENW: st <= S_END;
                S_END: begin                   // d_q = the byte at d_a
                    d_a <= d_a + DAW'(1);
                    st  <= S_ENW;
                    if (e_ph == 2'd0) begin
                        if (d_q == 8'd0) e_ph <= 2'd1;
                    end else if (e_ph == 2'd1) begin
                        e_fw <= d_q[0];
                        e_ph <= 2'd2;
                    end else if (d_q == 8'hFF) begin
                        wn <= (eret == 2'd0) ? 5'd0 : wn;
                        st <= (eret == 2'd0) ? S_NEXT : S_NUMW;
                    end else begin
                        e_code <= d_q;
                        st     <= S_PUT;
                    end
                end
                // ---- the letter-to-sound tree ---------------------------------------------------
                S_LT0: begin
                    li      <= '0;
                    wpn     <= '0;
                    w_v     <= 1'b1;
                    w_src   <= 1'b0;
                    n_words <= n_words + 16'd1;
                    n_rules <= n_rules + 16'd1;
                    st      <= S_LT1;
                end
                S_LT1: begin                   // a letter: from the root
                    lvl <= '0;
                    t_a <= '0;
                    st  <= S_LTW;
                end
                S_LTW: st <= S_LTD;
                S_LTD: begin                   // t_q: the node reached; its class and children
                    cls   <= t_q[30:22];
                    kid   <= TAW'(t_q[21:6]);
                    kleft <= t_q[5:0];
                    st    <= S_LTK;
                end
                S_LTK: begin
                    if (kleft == 6'd0 || lvl == 4'd9) st <= S_LTC;
                    else begin
                        t_a <= kid;
                        st  <= S_LKW;
                    end
                end
                S_LKW: st <= S_LKD;
                S_LKD: begin
                    if (t_q[35:31] == feat) begin              // descend
                        lvl <= lvl + 4'd1;
                        st  <= S_LTD;
                    end else if (t_q[35:31] > feat) st <= S_LTC;
                    else begin
                        kid   <= kid + TAW'(1);
                        kleft <= kleft - 6'd1;
                        st    <= S_LTK;
                    end
                end
                S_LTC: begin
                    c_a <= cls;
                    st  <= S_LCW;
                end
                S_LCW: st <= S_LCD;
                S_LCD: begin
                    if (c_q[15:8] != 8'hFF) begin
                        wp[wpn] <= c_q[15:8];
                        if (c_q[7:0] != 8'hFF) begin
                            wp[wpn + 6'd1] <= c_q[7:0];
                            wpn <= wpn + 6'd2;
                        end else wpn <= wpn + 6'd1;
                    end
                    if (li + 5'd1 == wn) begin
                        fi <= '0; h1 <= 1'b0; h2 <= 1'b0; hn <= 1'b0; hv <= 1'b0;
                        st <= S_FX1;
                    end else begin
                        li <= li + 5'd1;
                        st <= S_LT1;
                    end
                end
                S_FX1: begin                   // find the first stress 1, stress 2, non-schwa vowel, vowel
                    if (fi == wpn) begin
                        tgt     <= h2 ? f2i : hn ? fni : fvi;
                        fi      <= '0;
                        e_first <= 1'b1;
                        e_fw    <= 1'b0;
                        e_src   <= 1'b0;
                        rules   <= 1'b1;
                        st      <= S_RUL;
                    end else begin
                        wq <= wp[fi];                  // (the 40-way read registered first)
                        st <= S_FX2;
                    end
                end
                S_FX2: begin
                    if (wq[5:0] >= 6'd1 && wq[5:0] <= 6'd15) begin
                        if (!hv) begin hv <= 1'b1; fvi <= fi; end
                        if (wq[7:6] == 2'd1 && !h1) begin h1 <= 1'b1; f1i <= fi; end
                        if (wq[7:6] == 2'd2 && !h2) begin h2 <= 1'b1; f2i <= fi; end
                        if (wq != 8'(TT_AH0) && !hn) begin hn <= 1'b1; fni <= fi; end
                    end
                    fi <= fi + 6'd1;
                    st <= S_FX1;
                end
                S_RUL: begin                   // the rules' phonemes, stress fixed
                    if (fi == wpn) begin
                        wn <= '0;
                        st <= S_NEXT;
                    end else begin
                        wq <= wp[fi];
                        st <= S_RU2;
                    end
                end
                S_RU2: begin
                    logic [7:0] c;
                    c = wq;
                    if (c[5:0] >= 6'd1 && c[5:0] <= 6'd15) begin
                        if (h1) begin
                            if (c[7:6] == 2'd1 && fi != f1i) c[7:6] = 2'd2;
                        end else if (fi == tgt) c[7:6] = 2'd1;
                    end
                    e_code <= c;
                    fi     <= fi + 6'd1;
                    st     <= S_PUT;
                end
                // ---- flush the digits ---------------------------------------------------------
                S_FD: begin
                    if (dn == 3'd0) st <= S_NEXT;
                    else begin
                        logic [3:0] th, hu, te, on;
                        logic [2:0] k;
                        nwi <= '0;
                        if (dn <= 3'd4 && (dg[0] != 4'd0 || dn == 3'd1)) begin
                            th = (dn == 3'd4) ? dg[0] : 4'd0;
                            hu = (dn == 3'd4) ? dg[1] : (dn == 3'd3) ? dg[0] : 4'd0;
                            te = (dn == 3'd4) ? dg[2] : (dn == 3'd3) ? dg[1] : (dn == 3'd2) ? dg[0] : 4'd0;
                            on = dg[dn - 3'd1];
                            k = '0;
                            if (th == 0 && hu == 0 && te == 0 && on == 0) begin
                                nw[0] <= 5'd0; k = 3'd1;
                            end else begin
                                if (th != 0) begin nw[k] <= 5'(th); nw[k + 3'd1] <= 5'd29; k = k + 3'd2; end
                                if (hu != 0) begin nw[k] <= 5'(hu); nw[k + 3'd1] <= 5'd28; k = k + 3'd2; end
                                if (te == 4'd1) begin nw[k] <= 5'(10 + on); k = k + 3'd1; end
                                else begin
                                    if (te != 0) begin nw[k] <= 5'(18 + te); k = k + 3'd1; end
                                    if (on != 0) begin nw[k] <= 5'(on); k = k + 3'd1; end
                                end
                            end
                            nwn <= k;
                        end else begin
                            for (int j = 0; j < 6; j++) nw[j] <= 5'(dg[j]);
                            nwn <= dn;
                        end
                        dn <= '0;
                        st <= S_NUMW;
                    end
                end
                S_NUMW: begin
                    if (nwi == nwn) st <= S_NEXT;
                    else begin
                        ent  <= TT_NUMIX[nw[nwi]];
                        eret <= 2'd1;
                        nwi  <= nwi + 3'd1;
                        st   <= S_ENT0;
                    end
                end
                // ---- put a token; cut the phrase first when it is full ----------------------------
                S_PUT: begin
                    if (cnt == 8'(TT_PMAX)) begin
                        cut <= 1'b1;
                        st  <= S_PHR;
                    end else st <= S_PUTW;
                end
                S_PUTW: begin
                    if (used != 10'd512) begin
                        tok_w    = 1'b1;
                        p_we    <= 1'b1;
                        p_wa    <= wr;
                        p_wd    <= {e_src, e_first, e_fw, e_code};
                        wr      <= wr + 9'd1;
                        cnt     <= cnt + 8'd1;
                        e_first <= 1'b0;
                        st      <= rules ? S_RUL : S_ENW;
                    end
                end
                default: begin                 // S_PHR: push {cstart, cnt, bt} when there is room
                    if (cnt == 8'd0) st <= S_NEXT;
                    else if (dq_n != 5'd16) begin
                        push      = 1'b1;
                        dq_t     <= dq_t + 4'd1;
                        cstart   <= wr;
                        cnt      <= '0;
                        cut      <= 1'b0;
                        st       <= cut ? S_PUTW : S_NEXT;
                    end
                end
            endcase

            // the queue and the ring's fill
            if (abort || st == S_ABW) begin
                dq_n <= '0;
                dq_h <= dq_t;
                used <= (st == S_ABW && !pros_busy && !pros_abq && !abort) ? 10'd0 :
                        used - (rel ? 10'(rel_len) : 10'd0);
            end else begin
                dq_n <= dq_n + (push ? 5'd1 : 5'd0) - (q_pop ? 5'd1 : 5'd0);
                if (q_pop) dq_h <= dq_h + 4'd1;
                used <= used + (tok_w ? 10'd1 : 10'd0) - (rel ? 10'(rel_len) : 10'd0);
            end
        end
    end
endmodule
