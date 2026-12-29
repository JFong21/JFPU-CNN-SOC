// The game: the position on the board, whose turn it is, the keyboard, and the engine.
//
// After every change of the position the engine runs perft depth 1 on it: that writes the
// legal moves into the move list here (and says whether the side to move is in check). The
// list decides which pieces may be picked up, where they may go, and mate / stalemate (no
// legal move). Then the draw rules: threefold repetition (the history is scanned for the
// position 4, 6, ... plies back, as far as the halfmove clock goes), the fifty-move rule
// (halfmove clock 100) and a dead position (ch_dead); the game ends there as a draw (the
// claim is made for the players). When it is the engine's turn it searches for think_cyc
// clocks and the move is played. The history keeps the last 256 positions, for take-back
// and for the engine, which scores a repetition of a game position as a draw.
//
// The UART link (ch_link) can also use the engine: it sets the position (the board then
// shows it and stops playing by itself: "link mode", until F1), asks for searches and perft.
// 'H' packets before a 'P' fill the history with the game before that position.
module ch_game #(
    parameter int CLK_HZ  = 75_000_000,
    parameter int THINK_Q = CLK_HZ / 4      // think time at level 0, clocks
)(
    input  logic          clk,
    input  logic          rst_n,
    input  logic          key_v,
    input  logic [3:0]    key,
    input  logic [2:0]    level,            // think time 0.25 s x 2^level
    input  logic          demo,             // the engine plays both sides
    // link
    input  logic          lk_pos_v,
    input  logic          lk_hist_v,        // lk_pos is a history position (H), not the position
    input  ch_pkg::pos_t  lk_pos,
    input  logic          lk_go,
    input  logic          lk_perft,
    input  logic [5:0]    lk_depth,
    input  logic [31:0]   lk_nodes,
    input  logic [39:0]   lk_cycles,
    input  logic          lk_stop,
    output logic          lk_busy,          // a link request is pending or running
    output logic          lk_info_v,        // engine results for the link
    output logic          lk_done,
    // engine results (also for the display)
    output ch_pkg::move_t res_move,
    output logic          res_mv_v,
    output logic signed [15:0] res_score,
    output logic [5:0]    res_depth,
    output logic [31:0]   nodes,
    output logic [39:0]   cycles,
    output logic [39:0]   pcount,
    output logic          eng_busy,
    // display
    output ch_pkg::pos_t  root,
    output logic [5:0]    cursor,
    output logic          sel_v,
    output logic [5:0]    sel,
    output logic [63:0]   tgt,              // where the picked piece may go
    output logic          last_v,
    output ch_pkg::move_t last,
    output logic          flip,
    output logic          human,            // the colour the keyboard plays
    output logic          link_mode,
    output logic          chk,              // side to move in check
    output logic          over,             // game over: no legal move (chk: mate, else stalemate) or a draw
    output logic [1:0]    drawr,            // draw: 1 threefold repetition, 2 fifty-move rule, 3 dead position
    output logic [7:0]    nlegal,
    output logic          thinking,         // the engine is choosing its own move
    output logic          perft_m,          // the engine's current request is a perft
    output logic          idle,             // waiting for a key or a command
    // the latest search (kept while perft runs), live counts while searching
    output ch_pkg::move_t sr_move,
    output logic          sr_mv_v,
    output logic signed [15:0] sr_score,
    output logic [5:0]    sr_depth,
    output logic [31:0]   sr_nodes,
    output logic [39:0]   sr_cycles
);
    import ch_pkg::*;
    localparam logic [3:0] K_UP = 4'd1, K_DOWN = 4'd2, K_LEFT = 4'd3, K_RIGHT = 4'd4, K_ENTER = 4'd5,
                           K_ESC = 4'd6, K_BACK = 4'd7, K_Q = 4'd8, K_R = 4'd9, K_B = 4'd10, K_N = 4'd11,
                           K_NEW = 4'd12, K_SWAP = 4'd13, K_GO = 4'd14, K_FLIP = 4'd15;
    localparam logic [39:0] QUARTER = 40'(THINK_Q);

    function automatic pos_t start_pos();
        pos_t p;
        p = '0;
        p.bd[4*0 +: 4] = 4'h4; p.bd[4*1 +: 4] = 4'h2; p.bd[4*2 +: 4] = 4'h3; p.bd[4*3 +: 4] = 4'h5;
        p.bd[4*4 +: 4] = 4'h6; p.bd[4*5 +: 4] = 4'h3; p.bd[4*6 +: 4] = 4'h2; p.bd[4*7 +: 4] = 4'h4;
        for (int f = 0; f < 8; f++) begin
            p.bd[4*(8+f) +: 4]  = 4'h1;
            p.bd[4*(48+f) +: 4] = 4'h9;
            p.bd[4*(56+f) +: 4] = p.bd[4*f +: 4] | 4'h8;
        end
        p.castle = 4'hF;
        return p;
    endfunction

    // ---------------- engine
    logic [7:0]  hn, hval;                 // history write pointer, valid count (see below)
    ch_pkg::pos_t h_q;
    logic        e_start, e_mode, e_stop, e_done, e_info, e_chk, l_we, gh_re;
    logic [7:0]  gh_ra;
    logic [5:0]  e_depth;
    logic [31:0] e_nodes;
    logic [39:0] e_cyc;
    logic [7:0]  l_idx;
    move_t       l_mv;
    ch_engine u_eng (
        .clk, .rst_n, .start (e_start), .mode (e_mode), .root, .max_depth (e_depth), .node_lim (e_nodes),
        .cyc_lim (e_cyc), .stop (e_stop), .gh_n (hval), .gh_wp (hn), .gh_re, .gh_ra, .gh_q (h_q), .busy (eng_busy), .done (e_done), .res_move, .res_mv_v,
        .res_score, .res_depth, .res_chk (e_chk), .nodes, .cycles, .pcount, .info_v (e_info),
        .list_we (l_we), .list_idx (l_idx), .list_mv (l_mv));

    // ---------------- legal move list (written by perft depth 1)
    move_t       mlist [256];
    logic [63:0] from_m;
    logic [7:0]  scan;
    move_t       scan_mv;
    always_ff @(posedge clk) if (l_we) mlist[l_idx] <= l_mv;
    assign scan_mv = mlist[scan];


    // ---------------- control
    typedef enum logic [3:0] {G_LIST, G_LISTW, G_DRAW, G_DECIDE, G_IDLE, G_TGT, G_APPLY, G_THINK, G_UNDO1,
                              G_UNDO2, G_LINK} gst_t;
    gst_t   gs;
    move_t  mv_in;
    logic   go_p, perft_p, pos_p, owner_link, undo2, stop_p, dr_ph;
    logic [1:0] dr_cnt;
    pos_t   pos_in;
    logic [5:0]  ld;
    logic [31:0] ln;
    logic [39:0] lc;
    pos_t   made;
    ch_make u_make (.p (root), .m (mv_in), .q (made));

    // ---------------- history (positions before each move): block RAM, one write and one
    // read port; the read address belongs to the engine while it asks, else to the draw scan
    // and take-back
    pos_t        hist [256];
    // hn: write pointer, the latest position is at hn - 1; hval: how many are valid (max 255)
    logic [7:0]  hw;                       // write pointer of H packets
    logic        h_we, h_pend;
    logic [7:0]  h_wa, h_ra, dr_d;
    pos_t        h_wd, h_in;
    always_comb begin
        h_we = 1'b1;
        h_wa = hn;
        h_wd = root;
        if (gs != G_APPLY) begin
            h_we = h_pend;
            h_wa = hw;
            h_wd = h_in;
        end
        h_ra = gh_re ? gh_ra : gs == G_DRAW ? hn - dr_d : hn - 8'd1;
    end
    always_ff @(posedge clk) begin
        if (h_we) hist[h_wa] <= h_wd;
        h_q <= hist[h_ra];
    end
    logic dead;
    ch_dead u_dead (.clk, .bd (root.bd), .dead);           // 2 clocks behind root (G_LIST takes longer)

    assign lk_busy   = go_p || perft_p || pos_p || (owner_link && gs == G_LINK);
    assign lk_info_v = owner_link && e_info;
    assign lk_done   = owner_link && e_done;
    // a stop that comes while a link search waits to start stops it as soon as it starts
    assign e_stop    = lk_stop || (gs == G_LINK && stop_p) || (gs == G_THINK && ((key_v && key == K_ESC) || pos_p));

    assign thinking = gs == G_THINK;
    assign idle     = gs == G_IDLE && !eng_busy && !go_p && !perft_p && !pos_p;
    assign perft_m  = e_mode;
    wire my_turn = !link_mode && !demo && root.stm == human && !over;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            gs <= G_LIST; root <= start_pos(); cursor <= 6'd12; sel_v <= 1'b0; sel <= '0; tgt <= '0;
            last_v <= 1'b0; last <= '0; flip <= 1'b0; human <= 1'b0; link_mode <= 1'b0; chk <= 1'b0;
            over <= 1'b0; nlegal <= '0; from_m <= '0; scan <= '0; hn <= '0; mv_in <= '0;
            go_p <= 1'b0; perft_p <= 1'b0; pos_p <= 1'b0; pos_in <= '0; owner_link <= 1'b0; undo2 <= 1'b0; ld <= '0; ln <= '0; lc <= '0;
            hval <= '0; hw <= '0; h_pend <= 1'b0; h_in <= '0; stop_p <= 1'b0; dr_ph <= 1'b0; dr_cnt <= '0; dr_d <= '0; drawr <= '0;
            e_start <= 1'b0; e_mode <= 1'b0; e_depth <= '0; e_nodes <= '0; e_cyc <= '0;
            sr_move <= '0; sr_mv_v <= 1'b0; sr_score <= '0; sr_depth <= '0; sr_nodes <= '0; sr_cycles <= '0;
        end else begin
            e_start <= 1'b0;
            if (l_we) from_m[l_mv.f] <= 1'b1;
            if (eng_busy && !e_mode) begin sr_nodes <= nodes; sr_cycles <= cycles; end
            if ((e_info || e_done) && !e_mode) begin
                sr_move <= res_move; sr_mv_v <= res_mv_v; sr_score <= res_score; sr_depth <= res_depth;
                sr_nodes <= nodes; sr_cycles <= cycles;
            end

            // link requests are queued here
            if (lk_go)    begin go_p <= 1'b1; ld <= lk_depth; ln <= lk_nodes; lc <= lk_cycles; end
            if (lk_perft) begin perft_p <= 1'b1; ld <= lk_depth; end
            if (lk_pos_v) begin pos_p <= 1'b1; pos_in <= lk_pos; end
            if (lk_stop && go_p) stop_p <= 1'b1;
            // history packets are written as they come (a game move's write goes first)
            if (h_pend && gs != G_APPLY) begin h_pend <= 1'b0; hw <= hw + 8'd1; end
            if (lk_hist_v) begin h_pend <= 1'b1; h_in <= lk_pos; end

            // display-only keys work at any time
            if (key_v && key == K_FLIP) flip <= !flip;

            // a position from the link replaces the game (an engine move being thought about is dropped)
            if (pos_p && !lk_pos_v && !eng_busy && (gs == G_IDLE || gs == G_LIST)) begin
                root <= pos_in; pos_p <= 1'b0; link_mode <= 1'b1; sel_v <= 1'b0; last_v <= 1'b0;
                hn <= hw; hval <= hw; hw <= '0;    // the H packets sent before it are its history
                gs <= G_LIST;
            end else case (gs)
            G_LIST: if (!eng_busy) begin                  // perft 1 on the position
                e_start <= 1'b1; e_mode <= 1'b1; e_depth <= 6'd1; e_nodes <= '0; e_cyc <= '0;
                from_m  <= '0;
                gs      <= G_LISTW;
            end
            G_LISTW: if (e_done) begin
                nlegal <= pcount[7:0];
                chk    <= e_chk;
                over   <= pcount == 40'd0;
                drawr  <= '0;
                dr_d   <= 8'd4;
                dr_ph  <= 1'b0;
                dr_cnt <= '0;
                gs     <= pcount == 40'd0 ? G_DECIDE : G_DRAW;
            end
            G_DRAW: begin                                // draw rules (mate/stalemate come first)
                if (!dr_ph) begin
                    if (dr_d > {1'b0, root.hm} || dr_d > hval || dr_cnt == 2'd2) begin
                        if (dr_cnt == 2'd2)            begin drawr <= 2'd1; over <= 1'b1; end
                        else if (root.hm >= 7'd100)    begin drawr <= 2'd2; over <= 1'b1; end
                        else if (dead)                 begin drawr <= 2'd3; over <= 1'b1; end
                        gs <= G_DECIDE;
                    end else
                        dr_ph <= 1'b1;                   // hist[hn - dr_d] is read this clock
                end else begin
                    dr_ph <= 1'b0;
                    dr_d  <= dr_d + 8'd2;
                    if (same_pos(h_q, root)) dr_cnt <= dr_cnt + 2'd1;
                end
            end
            G_DECIDE: begin
                if (!link_mode && !over && (demo || root.stm != human)) begin
                    e_start <= 1'b1; e_mode <= 1'b0; e_depth <= 6'd48; e_nodes <= '0;
                    e_cyc   <= QUARTER << level;
                    gs      <= G_THINK;
                end else
                    gs <= G_IDLE;
            end
            G_THINK: if (e_done) begin
                if (pos_p) gs <= G_IDLE;
                else if (res_mv_v) begin mv_in <= res_move; gs <= G_APPLY; end
                else gs <= G_LIST;
            end
            G_APPLY: begin                               // history write happens this clock
                root   <= made;
                hn     <= hn + 8'd1;
                if (hval != 8'd255) hval <= hval + 8'd1;
                last_v <= 1'b1;
                last   <= mv_in;
                sel_v  <= 1'b0;
                gs     <= G_LIST;
            end
            G_TGT: begin                                  // targets of the picked piece
                if (scan_mv.f == sel && scan < nlegal) tgt[scan_mv.t] <= 1'b1;
                scan <= scan + 8'd1;
                if (scan == 8'd255) gs <= G_IDLE;
            end
            G_UNDO1: gs <= G_UNDO2;                       // history read
            G_UNDO2: begin
                root   <= h_q;
                hn     <= hn - 8'd1;
                hval   <= hval - 8'd1;
                last_v <= 1'b0;
                sel_v  <= 1'b0;
                // take back one more if that leaves the engine to move
                if (undo2 && hval != 8'd1 && h_q.stm != human) begin undo2 <= 1'b0; gs <= G_UNDO1; end
                else gs <= G_LIST;
            end
            G_LINK: if (e_done) begin
                owner_link <= 1'b0;
                if (!go_p) stop_p <= 1'b0;               // (a stop for a search still waiting stays)
                gs <= G_IDLE;
            end
            default: begin                                // G_IDLE
                if (go_p || perft_p) begin
                    e_start    <= 1'b1;
                    e_mode     <= !go_p;
                    e_depth    <= ld;
                    e_nodes    <= go_p ? ln : 32'd0;
                    e_cyc      <= go_p ? lc : 40'd0;
                    go_p       <= 1'b0;
                    perft_p    <= go_p ? perft_p : 1'b0;
                    owner_link <= 1'b1;
                    gs         <= G_LINK;
                end else if (key_v) begin
                    case (key)
                        K_UP:    cursor <= flip ? (cursor < 6'd8 ? cursor : cursor - 6'd8) : (cursor >= 6'd56 ? cursor : cursor + 6'd8);
                        K_DOWN:  cursor <= flip ? (cursor >= 6'd56 ? cursor : cursor + 6'd8) : (cursor < 6'd8 ? cursor : cursor - 6'd8);
                        K_LEFT:  cursor <= flip ? (cursor[2:0] == 3'd7 ? cursor : cursor + 6'd1) : (cursor[2:0] == 3'd0 ? cursor : cursor - 6'd1);
                        K_RIGHT: cursor <= flip ? (cursor[2:0] == 3'd0 ? cursor : cursor - 6'd1) : (cursor[2:0] == 3'd7 ? cursor : cursor + 6'd1);
                        K_ENTER, K_Q, K_R, K_B, K_N: if (my_turn) begin
                            if (sel_v && cursor == sel) sel_v <= 1'b0;
                            else if (sel_v && tgt[cursor]) begin
                                mv_in <= '{f: sel, t: cursor, pr: key == K_N ? 2'd1 : key == K_R ? 2'd2 : key == K_B ? 2'd3 : 2'd0};
                                gs    <= G_APPLY;
                            end else if (from_m[cursor]) begin
                                sel_v <= 1'b1; sel <= cursor; tgt <= '0; scan <= '0; gs <= G_TGT;
                            end
                        end
                        K_ESC:  begin
                            sel_v <= 1'b0;
                            // leave PC link mode: the keyboard takes the side to move
                            if (link_mode) begin link_mode <= 1'b0; human <= root.stm; gs <= G_LIST; end
                        end
                        K_NEW:  begin
                            root <= start_pos(); human <= 1'b0; link_mode <= 1'b0; hn <= '0; hval <= '0;
                            last_v <= 1'b0; sel_v <= 1'b0; cursor <= 6'd12; gs <= G_LIST;
                        end
                        K_SWAP: begin human <= !human; sel_v <= 1'b0; link_mode <= 1'b0; gs <= G_LIST; end
                        K_GO:   begin human <= !root.stm; sel_v <= 1'b0; link_mode <= 1'b0; gs <= G_LIST; end
                        K_BACK: if (!link_mode && hval != 8'd0) begin
                            undo2 <= !demo;      // take back to the keyboard player's turn
                            gs    <= G_UNDO1;
                        end
                        default: ;
                    endcase
                end
            end
            endcase
        end
    end
endmodule
