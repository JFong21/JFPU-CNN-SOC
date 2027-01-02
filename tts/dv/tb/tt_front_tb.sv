// tt_front alone: bytes from a file; the queue is popped (and its tokens released) SLOW clocks after a
// descriptor appears, so a small SLOW keeps the ring empty and a large one fills it.
// Logs: "W <src>" per word, "P <start> <len> <bt>" per descriptor with "T <token>" for its tokens.
module tt_front_tb;
    logic clk = 0, rst_n = 0;
    always #5 clk = ~clk;
    logic in_v, in_take, abort = 0, q_v, q_pop = 0, rel = 0, w_v, w_src;
    logic [7:0] in_d, q_len, rel_len = 0;
    logic [8:0] ra = 0, ra2 = 0, q_start;
    logic [10:0] rd, rd2;
    logic [1:0] q_bt;
    logic [15:0] n_words, n_rules;
    tt_front dut (.*, .pros_busy (1'b0), .pros_abq (1'b0));

    byte unsigned text [65536];
    int n = 0, pos = 0, fd, c, slow, idle = 0;
    string fn;
    initial begin
        if (!$value$plusargs("in=%s", fn)) fn = "text.bin";
        if (!$value$plusargs("slow=%d", slow)) slow = 2;
        fd = $fopen(fn, "rb");
        while ((c = $fgetc(fd)) != -1) text[n++] = 8'(c);
        #100 rst_n = 1;
    end
    assign in_v = rst_n && pos < n;
    assign in_d = text[pos];
    always @(posedge clk) if (rst_n && in_take) pos <= pos + 1;   // (outputs are random before the first reset edge)
    always @(posedge clk) if (rst_n && w_v) $display("W %0d", w_src);
    int maxu = 0;
    always @(posedge clk) if (rst_n && int'(dut.used) > maxu) maxu = int'(dut.used);   // (random before reset)
    // drain: wait slow clocks, then read the phrase's tokens and pop it
    initial begin
        @(posedge rst_n);
        forever begin
            @(posedge clk);
            if (q_v) begin
                repeat (slow) @(posedge clk);
                $display("P %0d %0d %0d", q_start, q_len, q_bt);
                for (int j = 0; j < q_len; j++) begin
                    ra <= 9'(q_start + j);
                    @(posedge clk); @(posedge clk);
                    $display("T %0d", rd);
                end
                q_pop <= 1; rel <= 1; rel_len <= q_len;
                @(posedge clk) q_pop <= 0; rel <= 0;
                idle = 0;
            end else if (pos >= n && dut.st == dut.S_IDLE) begin
                idle++;
                if (idle > 100) begin
                    $display("DONE words %0d rules %0d maxused %0d", n_words, n_rules, maxu);
                    $finish;
                end
            end
        end
    end
endmodule
