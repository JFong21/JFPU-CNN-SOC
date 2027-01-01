// fm_spec alone: band bytes (+in) at one pair every BPER clocks and a multiplex (+mpx, one signed
// 16-bit value a line) every MPER clocks. Prints the frames' first sample indices and, at the end,
// the level RAM (through the display port) and a seek answer for every bin step of 25.
module fm_spec_tb;
    logic clk = 0, rst_n = 0;
    always #10 clk = !clk;
    logic bv = 0, mv = 0, sk_req = 0, sk_ack, fr_v, fr_sel;
    logic [7:0] bi = 0, bq = 0;
    logic signed [15:0] mx = 0;
    logic [9:0] rd_a = 0;
    logic [12:0] rd_d, sk_d;
    logic [8:0] sk_bin = 0;
    logic [15:0] n_frames;
    fm_spec dut (.*);
    int fin, fm, nb = 0, nm = 0, bper = 20, mper = 160, frames = 6, c, v, r;
    string fn, fmn;
    int unsigned bvals [$];
    int mvals [$];
    initial begin
        if (!$value$plusargs("in=%s", fn)) $fatal(1, "+in");
        if (!$value$plusargs("mpx=%s", fmn)) $fatal(1, "+mpx");
        void'($value$plusargs("bper=%d", bper));
        void'($value$plusargs("mper=%d", mper));
        void'($value$plusargs("frames=%d", frames));
        fin = $fopen(fn, "rb");
        while (1) begin c = $fgetc(fin); if (c < 0) break; bvals.push_back(c); end
        fm = $fopen(fmn, "r");
        while ($fscanf(fm, "%d", v) == 1) mvals.push_back(v);
        repeat (3) @(posedge clk);
        rst_n = 1;
    end
    // sources
    int bc = 0, mc = 0;
    always @(posedge clk) if (rst_n) begin
        bv <= 0; mv <= 0;
        bc <= bc + 1; mc <= mc + 1;
        if (bc % bper == bper - 1 && 2 * nb + 1 < bvals.size()) begin
            bv <= 1; bi <= 8'(bvals[2 * nb]); bq <= 8'(bvals[2 * nb + 1]); nb <= nb + 1;
        end
        if (mc % mper == mper - 1 && nm < mvals.size()) begin
            mv <= 1; mx <= 16'(mvals[nm]); nm <= nm + 1;
        end
    end
    // frame starts: the sample taken in the clock where bv/mv was high
    always @(posedge clk) if (rst_n && fr_v) $display("F %0d %0d", fr_sel, fr_sel ? nm - 1 : nb - 1);
    initial begin
        wait (rst_n);
        wait (n_frames == 16'(frames));
        repeat (4) @(posedge clk);
        for (int a = 0; a < 768; a++) begin
            @(negedge clk) rd_a = 10'(a);
            @(posedge clk); #1;
            @(negedge clk) $display("P %0d %0d", a, rd_d);
        end
        for (int b = 0; b < 512; b += 25) begin
            @(negedge clk) begin sk_bin = 9'(b); sk_req = 1; end
            while (1) begin @(posedge clk); #1; if (sk_ack) break; end
            $display("K %0d %0d", b, sk_d);
            @(negedge clk) sk_req = 0;
        end
        $finish;
    end
endmodule
