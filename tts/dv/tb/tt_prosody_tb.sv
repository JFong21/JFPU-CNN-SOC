// tt_prosody alone: phrases (tokens + descriptors) from a file, all queued before frame LEAD; a step
// every 4000 clocks; optional Esc before frame ABORT. Logs "F <17 track values>" per frame,
// "R <len>" per release.
module tt_prosody_tb;
    import tt_pkg::*;
    logic clk = 0, rst_n = 0;
    always #5 clk = ~clk;
    logic fstep = 0, abort = 0, q_v, q_pop, rel, fdone, busy, ph_new, abq;
    logic [3:0] spd;
    logic [7:0] f0top, q_len, rel_len, ph_n, pi;
    logic [8:0] q_start, ra, ph_base;
    logic [1:0] q_bt;
    logic [10:0] rd;
    tt_frame_t fr;
    tt_prosody dut (.*);

    logic [10:0] ram [512];
    logic [8:0]  ds [64];
    logic [7:0]  dl [64];
    logic [1:0]  db [64];
    int nq = 0, qh = 0, lead, nfr, abort_at, fd, a, b, c, code, k = 0;
    string fn;
    always_ff @(posedge clk) rd <= ram[ra];
    assign q_v = qh < nq && nfr_done >= lead;
    assign q_start = ds[qh]; assign q_len = dl[qh]; assign q_bt = db[qh];
    always @(posedge clk) if (rst_n && q_pop) qh <= qh + 1;   // (outputs are random before the first reset edge)
    int nfr_done = 0;
    initial begin
        if (!$value$plusargs("in=%s", fn)) fn = "phr.txt";
        if (!$value$plusargs("lead=%d", lead)) lead = 4;
        if (!$value$plusargs("frames=%d", nfr)) nfr = 100;
        if (!$value$plusargs("abort=%d", abort_at)) abort_at = -1;
        if (!$value$plusargs("spd=%d", a)) a = 8; spd = 4'(a);
        if (!$value$plusargs("f0=%d", a)) a = 125; f0top = 8'(a);
        fd = $fopen(fn, "r");
        // lines: "P start len bt" then len token lines "T value"
        while (!$feof(fd)) begin
            code = $fscanf(fd, "P %d %d %d\n", a, b, c);
            if (code != 3) break;
            ds[nq] = 9'(a); dl[nq] = 8'(b); db[nq] = 2'(c);
            for (int j = 0; j < b; j++) begin
                code = $fscanf(fd, "T %d\n", ram[(a + j) % 512]);
            end
            nq++;
        end
        #100 rst_n = 1;
        repeat (200) @(posedge clk);
        for (int f = 0; f < nfr; f++) begin
            if (f == abort_at) begin
                @(posedge clk) abort <= 1;
                qh <= nq;                           // the queue is dropped
                @(posedge clk) abort <= 0;
            end
            @(posedge clk) fstep <= 1;
            @(posedge clk) fstep <= 0;
            @(posedge fdone);
            @(posedge clk);
            $display("F %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d", fr.av, fr.ah, fr.af,
                     fr.f1, fr.f2, fr.f3, fr.b1, fr.b2, fr.b3, fr.fz, fr.a2, fr.a3, fr.a4, fr.a5, fr.a6, fr.ab, fr.f0,
                     busy ? int'(pi) : -1);
            nfr_done = f + 1;
            repeat (3000) @(posedge clk);
        end
        $finish;
    end
    always @(posedge clk) if (rst_n && rel) $display("R %0d", rel_len);
endmodule
