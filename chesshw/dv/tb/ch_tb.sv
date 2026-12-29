// Engine testbench: runs ch_engine on the requests in +in=<file> and writes what it answers
// to +out=<file>. One request per line:
//   <64 hex digits: piece code of a1, b1, ... h8> <stm> <castle> <ep_v> <ep> <mode> <depth> <nodes> <cycles>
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

    ch_engine dut (.*);

    integer fi, fo, n;
    string  bds, fin, fout;
    int     stm, cs, epv, ep, md, dep;
    longint nl, cl;
    initial begin
        if (!$value$plusargs("in=%s", fin)) fin = "in.txt";
        if (!$value$plusargs("out=%s", fout)) fout = "out.txt";
        fi = $fopen(fin, "r");
        fo = $fopen(fout, "w");
        start = 0; mode = 0; stop = 0; root = '0; max_depth = 0; node_lim = 0; cyc_lim = 0;
        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);
        while (!$feof(fi)) begin
            n = $fscanf(fi, "%s %d %d %d %d %d %d %d %d\n", bds, stm, cs, epv, ep, md, dep, nl, cl);
            if (n != 9) break;
            for (int s = 0; s < 64; s++) begin
                logic [3:0] v;
                byte c;
                c = bds[s];
                v = (c >= "a") ? 4'(c - "a" + 10) : 4'(c - "0");
                root.bd[4*s +: 4] = v;
            end
            root.stm = stm[0]; root.castle = cs[3:0]; root.ep_v = epv[0]; root.ep = ep[5:0];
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
