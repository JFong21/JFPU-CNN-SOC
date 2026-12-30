// Testbench for sat_core: problems from +in=FILE, the solver's events, answer, model and proof
// to +out=FILE (sat/dv/test_core.py compares them with sat/model/sat_model.py).
//
// in:   P nv limit maxl proof stop_at ncl      then per clause: len lit lit ...   (literal codes)
//       (a clause "len" of -1 sends a bare end token: an empty clause)
// out:  D v pol | K clause level | L bt lbd lit.. | S | G ncl lits | N |
//       R result conf dec prop rest red cycles | M model bits (hex, var 1 = first char's bit 0) |
//       P proof bytes (hex)
// +ce=N: ce is low on random clocks (1 in N), +bp=N: the proof sink stalls on 1 in N clocks.
module sat_tb #(
    parameter int NV = 4095, parameter int CW = 14, parameter int AW = 15,
    parameter int STW = 24, parameter int UNITL = 6
);
    localparam int VW = $clog2(NV + 1);
    localparam int LW = VW + 1;
    logic clk = 0, rst_n = 0;
    always #5 clk = ~clk;

    logic ld_bad = 0;
    logic ce, searching, ld_start, tk_v, tk_end, tk_rdy, go, stop, busy, done;
    logic [VW-1:0] ld_nv, mr_var, vm_var, st_nv;
    logic [15:0] tk_lit;
    logic [31:0] go_limit; logic [19:0] go_maxl; logic go_proof;
    logic [2:0] result;
    logic [31:0] st_conf, st_dec, st_prop, st_rest, st_red; logic [39:0] st_cyc;
    logic [1:0] mr_val, vm_val; logic vm_we;
    logic pt_v, pt_rdy; logic [LW+1:0] pt_tok;
    logic tr_v, tr_lv; logic [7:0] tr_kind; logic [31:0] tr_a, tr_b, tr_c; logic [LW-1:0] tr_lit;
    logic b_v, b_rdy; logic [7:0] b_d;

    sat_core #(.NV(NV), .CW(CW), .AW(AW), .STW(STW), .UNITL(UNITL)) dut (.*);
    sat_drat #(.LW(LW)) drat (.clk, .rst_n, .clr(1'b0), .t_v(pt_v), .t_tok(pt_tok), .t_rdy(pt_rdy),
                              .b_v, .b_d, .b_rdy);

    int ce_n = 0, bp_n = 0;
    logic [31:0] lfsr = 32'h1234_5678;
    always @(posedge clk) lfsr <= {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
    logic ce_force = 0;
    assign ce    = ce_force || (ce_n == 0) || ((lfsr % ce_n) != 0);
    assign b_rdy = (bp_n == 0) || (((lfsr >> 7) % bp_n) != 0);

    int fo, stop_at;
    string lbuf, pbuf;
    logic in_l;
    int l_left;
    // events
    always @(posedge clk) begin
        if (tr_v) begin
            if (in_l) begin $fwrite(fo, "%s\n", lbuf); in_l = 0; end
            case (tr_kind)
                "D": $fwrite(fo, "D %0d %0d\n", tr_a, tr_b);
                "K": $fwrite(fo, "K %0d %0d\n", tr_a, tr_b);
                "S": $fwrite(fo, "S\n");
                "G": $fwrite(fo, "G %0d %0d\n", tr_a, tr_b);
                "N": $fwrite(fo, "N\n");
                "L": begin lbuf = $sformatf("L %0d %0d", tr_a, tr_b); in_l = 1; l_left = tr_c; end
                default: ;
            endcase
        end
        if (tr_lv) begin
            lbuf = {lbuf, $sformatf(" %0d", tr_lit)};
            l_left--;
            if (l_left == 0) begin $fwrite(fo, "%s\n", lbuf); in_l = 0; end
        end
        if (b_v && b_rdy) pbuf = {pbuf, $sformatf("%02x", b_d)};
    end
    assign stop = (stop_at != 0) && (st_dec >= stop_at);

    task automatic send(input logic e, input int lit);
        tk_v = 1; tk_end = e; tk_lit = 16'(lit);
        do @(posedge clk); while (!tk_rdy);
        #1 tk_v = 0;
    endtask

    initial begin
        string fin, fout, mstr;
        int fi, nv, lim, maxl, prf, ncl, len, lit, nprob;
        if (!$value$plusargs("in=%s", fin) || !$value$plusargs("out=%s", fout)) $fatal(1, "+in +out");
        void'($value$plusargs("ce=%d", ce_n));
        void'($value$plusargs("bp=%d", bp_n));
        fi = $fopen(fin, "r"); fo = $fopen(fout, "w");
        ld_start = 0; tk_v = 0; tk_end = 0; tk_lit = 0; go = 0; go_limit = 0; go_maxl = 0;
        go_proof = 0; mr_var = 0; stop_at = 0; in_l = 0;
        repeat (3) @(posedge clk);
        #1 rst_n = 1;
        nprob = 0;
        while ($fscanf(fi, " P %d %d %d %d %d %d", nv, lim, maxl, prf, stop_at, ncl) == 6) begin
            int tmp;
            tmp = stop_at; stop_at = 0;
            @(posedge clk); #1;
            ld_start = 1; ld_nv = VW'(nv);
            @(posedge clk); #1;
            ld_start = 0;
            for (int c = 0; c < ncl; c++) begin
                void'($fscanf(fi, " %d", len));
                for (int i = 0; i < len; i++) begin
                    void'($fscanf(fi, " %d", lit));
                    send(0, lit);
                end
                send(1, 0);
            end
            pbuf = "";
            stop_at = tmp;
            @(posedge clk); #1;
            go = 1; go_limit = lim; go_maxl = 20'(maxl); go_proof = prf[0];
            @(posedge clk); #1;
            go = 0;
            do @(posedge clk); while (!done);
            stop_at = 0;
            repeat (40) @(posedge clk);               // drain the proof
            while (pt_v || drat.hi) @(posedge clk);
            if (in_l) begin $fwrite(fo, "%s\n", lbuf); in_l = 0; end
            $fwrite(fo, "R %0d %0d %0d %0d %0d %0d %0d\n", result, st_conf, st_dec, st_prop, st_rest,
                    st_red, st_cyc);
            mstr = "";
            ce_force = 1;
            for (int v = 1; v <= nv; v += 4) begin
                int nib;
                nib = 0;
                for (int b = 0; b < 4; b++) begin
                    if (v + b <= nv) begin
                        #1 mr_var = VW'(v + b);
                        @(posedge clk); @(posedge clk);
                        #1 if (mr_val[0]) nib |= 1 << b;
                    end
                end
                mstr = {mstr, $sformatf("%1x", nib)};
            end
            ce_force = 0;
            $fwrite(fo, "M %s\n", mstr);
            $fwrite(fo, "P %s\n", pbuf);
            $fflush(fo);
            nprob++;
        end
        $fclose(fo);
        $display("DONE %0d problems", nprob);
        $finish;
    end
endmodule
