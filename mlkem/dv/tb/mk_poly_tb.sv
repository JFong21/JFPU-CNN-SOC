// mk_poly alone (block test): +in=<file> script, +out=<file> answers.
//   L <slot> <hex 128 words of 6 digits>   load a slot (backdoor)
//   B <hex bytes>                          the hash stream's bytes (queued; taken 1 or 3 at a time)
//   M <addr> <hex bytes>                   the byte memory (the TB's)
//   O <op> <md> <sa> <sb> <sd> <d> <a0> <a1> <take3>   run a job: "O <clocks> <mod> <diff>"
//   D <slot>                               "D <hex words>"           G <addr> <n>  "G <hex bytes>"
`timescale 1ns/1ps
module mk_poly_tb;
    logic clk = 1'b0, rst_n = 1'b0;
    always #5 clk = !clk;
    logic        start = 1'b0, done, set_mod, set_diff, s_valid, s_take, pa_re, pa_we, pb_re, pb_we;
    logic [4:0]  op = '0, sa = '0, sb = '0, sd = '0;
    logic [7:0]  md = '0, pa_wdata, pb_wdata, pa_rdata, pb_rdata;
    logic [3:0]  d = '0;
    logic [14:0] a0 = '0, a1 = '0, pa_addr, pb_addr;
    logic [23:0] s_data;
    mk_poly dut (.*);
    logic [7:0] mem [32768];
    always_ff @(posedge clk) begin
        if (pa_we) mem[pa_addr] <= pa_wdata;
        pa_rdata <= mem[pa_addr];
        if (pb_we) mem[pb_addr] <= pb_wdata;
        pb_rdata <= mem[pb_addr];
    end
    // the stream: a byte queue, valid while 3 (or 1) bytes are there
    logic [7:0] q [$];
    int take3 = 0;
    assign s_valid = q.size() >= (take3 ? 3 : 1);
    assign s_data = q.size() >= 3 ? {q[2], q[1], q[0]} : (q.size() >= 1 ? {16'd0, q[0]} : 24'd0);
    always @(posedge clk) if (s_take) begin
        if (take3) begin void'(q.pop_front()); void'(q.pop_front()); void'(q.pop_front()); end
        else void'(q.pop_front());
    end
    logic [23:0] ld [128];
    int ldslot = -1, dslot = -1;
    logic [23:0] dd [128];
    for (genvar s = 0; s < 18; s++) begin : g_bd
        always @(posedge clk) begin
            if (ldslot == s) begin for (int w = 0; w < 128; w++) dut.g_slot[s].u_ram.mem[w] = ld[w]; end
            if (dslot == s) begin for (int w = 0; w < 128; w++) dd[w] = dut.g_slot[s].u_ram.mem[w]; end
        end
    end
    int cyc = 0, nmod, ndiff;
    always @(posedge clk) cyc <= cyc + 1;
    always @(posedge clk) begin if (set_mod) nmod++; if (set_diff) ndiff++; end
    initial begin
        string fn, kind, hex;
        int fi, fo, a, b, c, e, f, g, h, k, t0, m;
        if (!$value$plusargs("in=%s", fn)) $fatal(1, "+in");
        fi = $fopen(fn, "r");
        if (!$value$plusargs("out=%s", fn)) $fatal(1, "+out");
        fo = $fopen(fn, "w");
        repeat (3) @(posedge clk);
        rst_n = 1'b1;
        @(negedge clk);
        while ($fscanf(fi, "%s", kind) == 1) begin
            if (kind == "L") begin
                void'($fscanf(fi, "%d %s", a, hex));
                for (int w = 0; w < 128; w++) ld[w] = 24'(hex.substr(6 * w, 6 * w + 5).atohex());
                ldslot = a; @(negedge clk); ldslot = -1;
            end else if (kind == "B") begin
                void'($fscanf(fi, "%s", hex));
                for (int i = 0; i < hex.len() / 2; i++) q.push_back(8'(hex.substr(2 * i, 2 * i + 1).atohex()));
            end else if (kind == "M") begin
                void'($fscanf(fi, "%d %s", a, hex));
                for (int i = 0; i < hex.len() / 2; i++) mem[a + i] = 8'(hex.substr(2 * i, 2 * i + 1).atohex());
            end else if (kind == "D") begin
                void'($fscanf(fi, "%d", a));
                dslot = a; @(negedge clk); dslot = -1;
                $fwrite(fo, "D ");
                for (int w = 0; w < 128; w++) $fwrite(fo, "%06x", dd[w]);
                $fwrite(fo, "\n");
            end else if (kind == "G") begin
                void'($fscanf(fi, "%d %d", a, b));
                $fwrite(fo, "G ");
                for (int i = 0; i < b; i++) $fwrite(fo, "%02x", mem[a + i]);
                $fwrite(fo, "\n");
            end else begin
                void'($fscanf(fi, "%d %d %d %d %d %d %d %d %d", a, b, c, e, f, g, h, k, m));
                op = 5'(a); md = 8'(b); sa = 5'(c); sb = 5'(e); sd = 5'(f); d = 4'(g); a0 = 15'(h); a1 = 15'(k);
                take3 = m; nmod = 0; ndiff = 0;
                start = 1'b1; t0 = cyc; @(negedge clk); start = 1'b0;
                while (!done) begin
                    @(negedge clk);
                    if (cyc - t0 > 100000) $fatal(1, "poly job hangs");
                end
                q.delete();
                $fwrite(fo, "O %0d %0d %0d\n", cyc - t0, nmod, ndiff);
            end
        end
        $fclose(fo);
        $finish;
    end
endmodule
