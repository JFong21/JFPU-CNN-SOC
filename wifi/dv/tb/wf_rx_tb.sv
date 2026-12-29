// The receiver core (wf_rx) on a sample file: +in (one "i q" per line), random input gaps
// (+gap: 1 in gap+1 clocks has a sample; 0 = every clock), reports read out with random delays.
// +out gets for every report:  REP <status> <mbps> <len> <npk> <cfo> <signal hex> <psdu hex>
// and at the end:              CNT <samples> <det> <false> <clocks>
`timescale 1ns/1ps
module wf_rx_tb;
    import wf_pkg::*;
    logic clk = 0, rst_n = 0;
    always #10 clk = !clk;
    logic in_valid = 0, in_ready, rep_valid, rep_take = 0, busy;
    logic signed [7:0] in_i = 0, in_q = 0;
    logic [1:0] rep_status; logic [5:0] rep_mbps; logic [11:0] rep_len, ob_raddr = 0;
    logic [31:0] rep_npk, n_samples, n_det, n_false; logic signed [23:0] rep_cfo; logic [23:0] rep_signal;
    logic [7:0] ob_rdata;
    wf_rx dut (.*);

    int fi, fo, ns = 0, gap = 0, slow = 0;
    longint cyc = 0;
    logic signed [7:0] si [];
    logic signed [7:0] sq [];
    always @(posedge clk) cyc <= cyc + 1;
    initial begin
        string fin, fout; int a, b;
        if (!$value$plusargs("in=%s", fin) || !$value$plusargs("out=%s", fout)) $fatal(1, "args");
        void'($value$plusargs("gap=%d", gap));
        void'($value$plusargs("slow=%d", slow));
        fi = $fopen(fin, "r"); fo = $fopen(fout, "w");
        si = new[8000000]; sq = new[8000000];
        while ($fscanf(fi, "%d %d", a, b) == 2) begin si[ns] = 8'(a); sq[ns] = 8'(b); ns++; end
        repeat (3) @(posedge clk);
        rst_n = 1;
    end
    // +trace: state changes of the front end, engine and decoder
    bit trace_on;
    initial trace_on = $test$plusargs("trace");
    logic [15:0] tq = 0, tn;
    assign tn = {4'(dut.u_front.st), 3'(dut.u_eng.fst), 4'(dut.u_eng.est), 2'(dut.u_dec.mode), 3'(0)};
    always @(posedge clk) begin
        if (trace_on && tn != tq)
            $display("%0d n_acc %0d fe %0d feed %0d eq %0d dec %0d t %0d o %0d done_to %0d pend %0d sfree %0d yfree %0d qn %0d",
                     cyc, dut.n_acc, dut.u_front.st, dut.u_eng.fst, dut.u_eng.est, dut.u_dec.mode, dut.u_dec.t,
                     dut.u_dec.o, dut.u_dec.done_to, dut.u_dec.pend, dut.u_eng.s_free, dut.u_eng.y_free, dut.u_eng.q_n);
        tq <= tn;
        if (trace_on && cyc % 2000 == 0) $display("%0d heartbeat n_acc %0d ip %0d in_ready %0d fe %0d", cyc, dut.n_acc, ip, in_ready, dut.u_front.st);
    end
    bit dump_on;
    initial dump_on = $test$plusargs("dump");
    always @(posedge clk) if (dump_on && rst_n) begin
        if (dut.u_eng.q6_v) $display("S %0d %0d %09x", dut.u_eng.s_wbank, dut.u_eng.q6_d, dut.u_eng.q6_w);
        if (dut.u_dec.bit_we) $display("B %0d %0d %0d", dut.u_dec.bit_wa, dut.u_dec.bit_wd, dut.u_dec.mode);
        if (dut.u_dec.o_go && dut.u_dec.mode == 2) $display("R %0d %0d %0d %0d", dut.u_dec.o, dut.u_dec.ob, dut.u_dec.done_to, dut.u_dec.xbit);
        if (dut.u_dec.ob_we) $display("O %0d %02x", dut.u_dec.ob_addr, dut.u_dec.ob_data);
    end
    int ip = 0;
    always @(posedge clk) if (rst_n) begin
        automatic int nx = ip + ((in_valid && in_ready) ? 1 : 0);
        ip <= nx;
        if (!(in_valid && !in_ready)) begin
            if (nx < ns && (gap == 0 || $urandom_range(0, gap) == 0)) begin
                in_valid <= 1; in_i <= si[nx]; in_q <= sq[nx];
            end else in_valid <= 0;
        end
    end
    initial begin
        @(posedge rst_n);
        forever begin
            @(posedge clk);
            if (rep_valid) begin
                string hx;
                repeat ($urandom_range(0, slow)) @(posedge clk);
                hx = "";
                for (int k = 0; k < rep_len; k++) begin
                    ob_raddr <= 12'(k); @(posedge clk); @(posedge clk);
                    hx = {hx, $sformatf("%02x", ob_rdata)};
                end
                $fdisplay(fo, "REP %0d %0d %0d %0d %0d %06x %s", rep_status, rep_mbps, rep_len, rep_npk, rep_cfo, rep_signal, hx == "" ? "-" : hx);
                rep_take <= 1; @(posedge clk); rep_take <= 0;
            end
        end
    end
    initial begin
        int idle;
        idle = 0;
        @(posedge rst_n);
        while (idle < 5000) begin @(posedge clk); idle = (ip >= ns && !busy) ? idle + 1 : 0; end
        $fdisplay(fo, "CNT %0d %0d %0d %0d", n_samples, n_det, n_false, cyc);
        $fclose(fo);
        $finish;
    end
endmodule
