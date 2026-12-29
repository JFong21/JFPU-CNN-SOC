// Engine testbench: runs ch_engine on the requests in +in=<file> and writes what it answers
// to +out=<file>. One request per line:
//   <64 hex digits: piece code of a1, b1, ... h8> <stm> <castle> <ep_v> <ep> <mode> <depth> <nodes> <cycles> <hm> <nh>
// followed by nh lines, the game before the root (oldest first): <64 hex digits> <stm> <castle> <ep_v> <ep>
// (kept in a model of the game's history memory, at a write pointer that wraps).
// Answers:
//   I <depth> <score> <nodes> <cycles> <mv_v> <f> <t> <pr>      one per finished iteration
//   L <idx> <f> <t> <pr>                                   legal moves (perft depth 1)
//   R <mv_v> <f> <t> <pr> <score> <depth> <nodes> <cycles> <pcount> <chk>
module ch_tb;
    import ch_pkg::*;
    logic clk = 1'b0, rst_n = 1'b0;
    always #5 clk = !clk;

    logic        start, mode, stop, busy, done, res_mv_v, res_chk, info_v, list_we;
    pos_t        root;
    logic [5:0]  max_depth, res_depth;
    logic [31:0] node_lim, nodes;
    logic [39:0] cyc_lim, cycles, pcount;
    move_t       res_move, list_mv;
    logic signed [15:0] res_score;
    logic [7:0]  list_idx;

    logic [7:0]  gh_n, gh_wp, gh_ra;
    logic        gh_re;
    pos_t        gh_q;
    pos_t        ghist [256];
    always_ff @(posedge clk) gh_q <= ghist[gh_ra];

    ch_engine dut (.*);

    task automatic read_pos(input string bds, input int stm, cs, epv, ep, output pos_t p);
        p = '0;
        for (int s = 0; s < 64; s++) begin
            byte c;
            c = bds[s];
            p.bd[4*s +: 4] = (c >= "a") ? 4'(c - "a" + 10) : 4'(c - "0");
        end
        p.stm = stm[0]; p.castle = cs[3:0]; p.ep_v = epv[0]; p.ep = ep[5:0];
    endtask

    integer fi, fo, n;
    string  bds, fin, fout;
    int     stm, cs, epv, ep, md, dep, hm, nh, wp0;
    longint nl, cl;
    initial begin
        if (!$value$plusargs("in=%s", fin)) fin = "in.txt";
        if (!$value$plusargs("out=%s", fout)) fout = "out.txt";
        fi = $fopen(fin, "r");
        fo = $fopen(fout, "w");
        start = 0; mode = 0; stop = 0; root = '0; max_depth = 0; node_lim = 0; cyc_lim = 0;
        gh_n = 0; gh_wp = 0; wp0 = 200;    // history written from index 200: the pointer wraps
        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);
        while (!$feof(fi)) begin
            n = $fscanf(fi, "%s %d %d %d %d %d %d %d %d %d %d\n", bds, stm, cs, epv, ep, md, dep, nl, cl, hm, nh);
            if (n != 11) break;
            read_pos(bds, stm, cs, epv, ep, root);
            root.hm = hm[6:0];
            for (int i = 0; i < nh; i++) begin
                pos_t h;
                string hb;
                int hs, hc, hev, he;
                n = $fscanf(fi, "%s %d %d %d %d\n", hb, hs, hc, hev, he);
                read_pos(hb, hs, hc, hev, he, h);
                h.hm = 7'(i);              // not compared: must not matter
                ghist[8'(wp0 + i)] = h;
            end
            gh_n = 8'(nh); gh_wp = 8'(wp0 + nh);
            mode = md[0]; max_depth = dep[5:0]; node_lim = nl[31:0]; cyc_lim = cl[39:0];
            @(posedge clk); start <= 1'b1;
            @(posedge clk); start <= 1'b0;
            do begin
                @(posedge clk);
                if (info_v)
                    $fwrite(fo, "I %0d %0d %0d %0d %0d %0d %0d %0d\n", res_depth, res_score, nodes, cycles,
                            res_mv_v, res_move.f, res_move.t, res_move.pr);
                if (list_we)
                    $fwrite(fo, "L %0d %0d %0d %0d\n", list_idx, list_mv.f, list_mv.t, list_mv.pr);
            end while (!done);
            $fwrite(fo, "R %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d\n", res_mv_v, res_move.f, res_move.t,
                    res_move.pr, res_score, res_depth, nodes, cycles, pcount, res_chk);
            $fflush(fo);
        end
        $fclose(fo);
        $display("DONE");
        $finish;
    end
endmodule
