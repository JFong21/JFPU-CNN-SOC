// rd_rank (radar/rtl/rd_rank.sv, guide 84): the CFAR's top-N list, N = 4 here, after any mix of
// clears and insertions (k-induction, so for every length of run):
//   - the valid entries are a prefix of the list and their keys never rise down the list
//   - one insertion of the run is marked (the harness picks it freely): from then until the next
//     clear, it is in the list exactly once with its own key, unless it fell off, and it falls off
//     only when the list is full of entries at least as strong (an equal key never pushes an
//     earlier one out, since ties go to the earlier), and an entry with the same key inserted
//     after it always sits below it
module rd_rank_formal import rd_pkg::*; (
    input logic        clk,
    input logic        clear,
    input logic        ins,
    input logic [13:0] key,
    input det_t        item_in,
    input logic        mark            // this insertion is the watched one
);
    localparam int N = 4;
    logic rst_n = 1'b0;
    always_ff @(posedge clk) rst_n <= 1'b1;
    // the item's l field carries the mark in bit 0, and in bit 1 "inserted after the mark with the
    // same key" (such an entry must stay below the marked one: ties go to the earlier)
    logic        armed = 1'b0;
    logic [13:0] wkey = '0;
    det_t item;
    always_comb begin item = item_in; item.l[0] = mark; item.l[1] = armed && key == wkey; end
    logic top_v [N];
    det_t top_t [N];
    rd_rank #(.N (N)) dut (.clk, .rst_n, .clear, .ins, .key, .item, .top_v, .top_t);

    // the watch: armed by the marked insertion, at most one per clear
    always_ff @(posedge clk)
        if (!rst_n || clear) begin
            armed <= 1'b0;
        end else if (ins && mark) begin
            armed <= 1'b1; wkey <= key;
        end
    always_comb if (rst_n && mark && ins && !clear) assume (!armed);
    always_comb if (!(rst_n && ins && !clear)) assume (!mark);   // the bit marks one insertion only

    int n_mark;
    always_comb begin
        n_mark = 0;
        for (int k = 0; k < N; k++) if (top_v[k] && top_t[k].l[0]) n_mark++;
    end
    always_comb if (rst_n) begin
        for (int k = 0; k + 1 < N; k++) begin
            if (top_v[k + 1]) assert (top_v[k]);
            if (top_v[k + 1]) assert (dut.top_k[k] >= dut.top_k[k + 1]);
        end
        assert (n_mark <= 1);
        if (!armed) assert (n_mark == 0);
        for (int k = 0; k < N; k++)
            if (top_v[k] && top_t[k].l[0]) assert (dut.top_k[k] == wkey);
        for (int k = 0; k < N; k++)
            if (top_v[k] && top_t[k].l[1]) assert (armed && dut.top_k[k] == wkey && !top_t[k].l[0]);
        for (int j = 0; j < N; j++)
            for (int k = j + 1; k < N; k++)
                if (top_v[k] && top_t[j].l[1]) assert (!top_t[k].l[0]);
        if (armed && n_mark == 0) assert (top_v[N-1] && dut.top_k[N-1] >= wkey);
    end
`ifdef COVER
    always_comb cover (rst_n && armed && n_mark == 0);          // the watched one pushed out
    always_comb cover (rst_n && armed && top_v[N-1] && top_t[N-1].l[0]);
`endif
endmodule
