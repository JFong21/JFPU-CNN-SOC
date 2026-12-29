// wf_front against the model: samples from +in (one "i q" per line), the engine's side played
// from +ends (one packet end index per line, in order). Samples arrive with random gaps, the
// packet is accepted and its end given after random delays. Writes to +out:
//   PKT <npk> <cfo>      for each packet offered
//   CNT <det> <false> <n_acc>
`timescale 1ns/1ps
module wf_front_tb;
    import wf_pkg::*;
    logic clk = 0, rst_n = 0;
    always #10 clk = !clk;
    logic in_valid = 0, in_ready;
    logic signed [7:0] in_i = 0, in_q = 0;
    logic ring_we; logic [9:0] ring_waddr; logic [15:0] ring_wdata;
    logic [31:0] n_acc, pkt_npk, n_det, n_false;
    logic pkt_valid, pkt_ready = 0, end_valid = 0, low_valid = 0;
    logic signed [23:0] pkt_cfo;
    logic [31:0] end_idx = 0, eng_low = 0;
    wf_front dut (.*);

    int fi, fe, fo, ns = 0, seed = 1, gap = 3;
    logic signed [7:0] si [];
    logic signed [7:0] sq [];
    initial begin
        string fin, fen, fout;
        int a, b, k;
        if (!$value$plusargs("in=%s", fin) || !$value$plusargs("ends=%s", fen) || !$value$plusargs("out=%s", fout)) $fatal(1, "args");
        void'($value$plusargs("seed=%d", seed));
        void'($value$plusargs("gap=%d", gap));
        fi = $fopen(fin, "r"); fe = $fopen(fen, "r"); fo = $fopen(fout, "w");
        si = new[4000000]; sq = new[4000000];
        while ($fscanf(fi, "%d %d", a, b) == 2) begin si[ns] = 8'(a); sq[ns] = 8'(b); ns++; end
        repeat (3) @(posedge clk);
        rst_n = 1;
    end
    // samples
    int ip = 0;
    always @(posedge clk) if (rst_n) begin
        if (in_valid && in_ready) ip <= ip + 1;
        if (!(in_valid && !in_ready)) begin
            if (ip + (in_valid && in_ready) < ns && $urandom_range(0, gap) == 0) begin
                in_valid <= 1; in_i <= si[ip + (in_valid && in_ready)]; in_q <= sq[ip + (in_valid && in_ready)];
            end else in_valid <= 0;
        end
    end
    // the engine
    initial begin
        int e;
        @(posedge rst_n);
        forever begin
            @(posedge clk);
            if (pkt_valid) begin
                $fdisplay(fo, "PKT %0d %0d", pkt_npk, pkt_cfo);
                repeat ($urandom_range(0, 40)) @(posedge clk);
                pkt_ready <= 1; low_valid <= 1; eng_low <= pkt_npk - 130;
                @(posedge clk); pkt_ready <= 0;
                repeat ($urandom_range(0, 300)) @(posedge clk);
                if ($fscanf(fe, "%d", e) != 1) $fatal(1, "more packets than ends");
                end_valid <= 1; end_idx <= e;
                @(posedge clk); end_valid <= 0;
                // the engine reads the packet's samples as they come
                while (n_acc <= e) begin eng_low <= (n_acc > 600 + eng_low) ? n_acc - 600 : eng_low; @(posedge clk); end
                low_valid <= 0;
            end
        end
    end
    initial begin
        int idle;
        idle = 0;
        @(posedge rst_n);
        while (idle < 2000) begin @(posedge clk); idle = (ip >= ns) ? idle + 1 : 0; end
        $fdisplay(fo, "CNT %0d %0d %0d", n_det, n_false, n_acc);
        $fclose(fo);
        $finish;
    end
endmodule
