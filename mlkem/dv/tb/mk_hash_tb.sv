// mk_hash alone: jobs from +in=<file> ("J mode a0 n0 a1 n1 lit nl a2 n2 take" then the 16 KB memory
// image's changed bytes "M addr byte"...), results to +out=<file>: memory writes and stream bytes.
`timescale 1ns/1ps
module mk_hash_tb;
    logic clk = 1'b0, rst_n = 1'b0;
    always #5 clk = !clk;
    logic        start = 1'b0, done, m_re, m_we, s_valid, s_take;
    logic [1:0]  mode;
    logic [14:0] a0, a1, a2, m_raddr, m_waddr;
    logic [11:0] n0, n1;
    logic [15:0] lit;
    logic [1:0]  nl;
    logic [7:0]  n2, m_rdata, m_wdata;
    logic [23:0] s_data;
    mk_hash dut (.*);
    logic [7:0] mem [32768];
    always_ff @(posedge clk) begin
        if (m_re) m_rdata <= mem[m_raddr];
        if (m_we) mem[m_waddr] <= m_wdata;
    end
    int fi, fo, ntake, want, got, pace, cyc;
    always @(posedge clk) cyc <= cyc + 1;
    initial begin
        string fn, kind;
        int a, b, c, dd, e, f, g, h, i, j, k;
        if (!$value$plusargs("in=%s", fn)) $fatal(1, "+in");
        fi = $fopen(fn, "r");
        if (!$value$plusargs("out=%s", fn)) $fatal(1, "+out");
        fo = $fopen(fn, "w");
        s_take = 1'b0;
        repeat (3) @(posedge clk);
        rst_n = 1'b1;
        while ($fscanf(fi, "%s", kind) == 1) begin
            if (kind == "M") begin
                void'($fscanf(fi, "%d %d", a, b)); mem[a] = 8'(b);
            end else begin
                void'($fscanf(fi, "%d %d %d %d %d %d %d %d %d %d %d", a, b, c, dd, e, f, g, h, i, want, pace));
                @(negedge clk);
                mode = 2'(a); a0 = 15'(b); n0 = 12'(c); a1 = 15'(dd); n1 = 12'(e); lit = 16'(f); nl = 2'(g);
                a2 = 15'(h); n2 = 8'(i);
                start = 1'b1; @(negedge clk); start = 1'b0;
                c = cyc;
                while (!done) @(negedge clk);
                $fwrite(fo, "D %0d\n", cyc - c);
                if (n2 != 0) begin
                    for (int x = 0; x < n2; x++) $fwrite(fo, "%02x", mem[a2 + x]);
                    $fwrite(fo, "\n");
                end else begin
                    got = 0;
                    while (got < want) begin
                        s_take = s_valid && ((cyc % pace) == 0);
                        if (s_take) begin
                            if (mode == 2) $fwrite(fo, "%02x%02x%02x", s_data[7:0], s_data[15:8], s_data[23:16]);
                            else $fwrite(fo, "%02x", s_data[7:0]);
                            got += (mode == 2) ? 3 : 1;
                        end
                        @(negedge clk);
                    end
                    s_take = 1'b0;
                    $fwrite(fo, "\n");
                end
            end
        end
        $fclose(fo);
        $finish;
    end
endmodule
