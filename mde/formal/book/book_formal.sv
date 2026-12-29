// Formal harness for md_book, the order books (small configuration: one symbol slot, so two
// books, 32 levels = one bitmap word each, an order table of 2 buckets x 2 ways).
//
// The solver plays md_rx: any message at any time it is idle (any operation, reference, side,
// shares below 2^28, price), and a clear now and then. Whenever the book is idle, for a level
// and a book it picks once, these hold, proved for any number of messages
// (k-induction):
//   p_bit     the level's bitmap bit is set exactly when some order in the table rests there
//   p_sum     its ladder word is then the sum of those orders' remaining shares (never zero)
//   p_live    every order in the table has shares left (an order at zero has left it)
//   p_summ    the book's summary bit says whether its bitmap word has any bit set
//   p_top     the top register is the best level (highest bid / lowest ask set bit) and its
//             ladder word, or invalid when the book is empty
// The table's four entries are read straight out of the RAMs (hierarchical references).
module book_formal (
    input logic        clk,
    input logic        rst_n,
    input logic        clear,
    input logic        msg_v,
    input logic [1:0]  op,
    input logic        side_ok,
    input logic        side,
    input logic [63:0] ref_no,
    input logic [63:0] nref,
    input logic [31:0] shares,
    input logic [31:0] price,
    input logic [31:0] base,             // the slot's base price, a level and a book to watch:
    input logic [4:0]  lvl,              // picked by the solver, then held
    input logic        bk
);
    import md_pkg::*;
    localparam int LEVELS = 32, HB = 1, WAYS = 2;
    logic init = 1'b1;
    always @(posedge clk) init <= 1'b0;
    always @(*) if (init) assume (!rst_n);

    always @(posedge clk) if (!init) assume (base == $past(base) && lvl == $past(lvl) && bk == $past(bk));

    logic        idle, msg_rdy, ev_rej, ev_full, ev_unk;
    logic [1:0]       top_v;
    logic [1:0][4:0]  top_idx;
    logic [1:0][31:0] top_q;
    md_book #(.NSYM (1), .LEVELS (LEVELS), .HB (HB), .WAYS (WAYS)) dut (
        .clk, .rst_n, .clear, .idle, .msg_v, .msg_rdy, .op (op_t'(op)), .slot (1'b0), .side_ok,
        .side, .ref_no, .nref, .shares, .price, .base (base), .top_v, .top_idx, .top_q,
        .ev_rej, .ev_full, .ev_unk
    );

    // md_rx's side: clear only while idle (md_engine does that), shares small enough that the
    // sums of four orders can't wrap
    always @(*) begin
        if (clear) assume (idle);
        if (msg_v) assume (shares < 32'h1000_0000);
    end

    // ---- the table, the bitmaps and the ladder, from the RAMs ----------------------------------
    // entry {v, ref 64, slot 1, side 1, level 5, shares 32}
    logic [3:0][103:0] e;
    assign e[0] = dut.g_way[0].u_way.mem[0];
    assign e[1] = dut.g_way[0].u_way.mem[1];
    assign e[2] = dut.g_way[1].u_way.mem[0];
    assign e[3] = dut.g_way[1].u_way.mem[1];
    logic [3:0]       ev, eb;                // valid, book (= side: one slot)
    logic [3:0][4:0]  el;                    // level
    logic [3:0][31:0] es;                    // shares left
    always @(*)
        for (int i = 0; i < 4; i++) begin
            ev[i] = e[i][103]; eb[i] = e[i][37]; el[i] = e[i][36:32]; es[i] = e[i][31:0];
        end

    logic [31:0] word, lad, sum;
    logic        any;
    assign word = dut.u_bits.mem[bk];
    assign lad  = dut.u_ladder.mem[{bk, lvl}];
    always @(*) begin
        sum = '0; any = 1'b0;
        for (int i = 0; i < 4; i++)
            if (ev[i] && eb[i] == bk && el[i] == lvl) begin
                sum = sum + es[i]; any = 1'b1;
            end
    end
    logic live;
    always @(*) begin
        live = 1'b1;
        for (int i = 0; i < 4; i++)
            if (ev[i] && (es[i] == 0 || es[i] >= 32'h1000_0000)) live = 1'b0;
    end
    logic [4:0] best;
    always @(*) begin
        best = '0;
        if (!bk) begin for (int i = 0; i < 32; i++) if (word[i]) best = 5'(i); end
        else     begin for (int i = 31; i >= 0; i--) if (word[i]) best = 5'(i); end
    end

    always @(posedge clk) if (rst_n && !init && dut.st == 4'd0 && !clear) begin
        p_bit:  assert (word[lvl] == any);
        p_sum:  assert (!word[lvl] || (lad == sum && lad != 0));
        p_live: assert (live);
        p_summ: assert (dut.summ[bk][0] == (word != 0));
        p_top:  assert (top_v[bk] == (word != 0) &&
                        (!top_v[bk] || (top_idx[bk] == best && top_q[bk] == dut.u_ladder.mem[{bk, best}])));
    end

    // reachability: a book with two levels, a replace that moves an order, a full bucket
    always @(posedge clk) if (rst_n && !init) begin
        c_two:  cover (dut.st == 4'd0 && word[lvl] && $countones(word) == 2);
        c_full: cover (ev_full);
        c_repl: cover (dut.st == 4'd3 && dut.m_op == OP_ADD && dut.dirty && dut.a_ok);
    end
endmodule
