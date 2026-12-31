// mk_engine alone, driven by a script (+in=<file>), answers to +out=<file>:
//   W <addr> <hex bytes>     write the byte memory through the network port
//   R <addr> <n>             read it back: "R <hex>"
//   T <hex 256 bytes>        the TRNG's raw buffer          K <0|1>   trng_ok
//   J <set> <job> <det>      run a job: "J <status> <out_len> <clocks>"
`timescale 1ns/1ps
module mk_engine_tb;
    logic clk = 1'b0, rst_n = 1'b0;
    always #5 clk = !clk;
    logic        start = 1'b0, det = 1'b0, busy, done, trng_ok = 1'b1, n_we = 1'b0;
    logic [1:0]  ps = '0;
    logic [2:0]  job = '0;
    logic [3:0]  status;
    logic [11:0] out_len;
    logic [7:0]  tr_addr, tr_data, n_wdata = '0, n_rdata;
    logic [13:0] n_addr = '0;
    mk_engine dut (.*);
    logic [7:0] trng [256];
    always_ff @(posedge clk) tr_data <= trng[tr_addr];
    // +dump=<file>: every slot after each job ("S job slot word value")
    int fd = 0, njob = 0;
    event dump_ev;
    initial begin
        string dn;
        if ($value$plusargs("dump=%s", dn)) fd = $fopen(dn, "w");
    end
    for (genvar s = 0; s < 18; s++) begin : g_dump
        always @(dump_ev) if (fd != 0)
            for (int w = 0; w < 128; w++) $fwrite(fd, "S %0d %0d %0d %06x\n", njob, s, w, dut.u_poly.g_slot[s].u_ram.mem[w]);
    end
    int cyc = 0;
    always @(posedge clk) cyc <= cyc + 1;
    initial begin
        string fn, kind, hex;
        int fi, fo, a, b, c, t0;
        if (!$value$plusargs("in=%s", fn)) $fatal(1, "+in");
        fi = $fopen(fn, "r");
        if (!$value$plusargs("out=%s", fn)) $fatal(1, "+out");
        fo = $fopen(fn, "w");
        repeat (3) @(posedge clk);
        rst_n = 1'b1;
        @(negedge clk);
        while ($fscanf(fi, "%s", kind) == 1) begin
            if (kind == "W") begin
                void'($fscanf(fi, "%d %s", a, hex));
                for (int i = 0; i < hex.len() / 2; i++) begin
                    n_we = 1'b1; n_addr = 14'(a + i); n_wdata = 8'(hex.substr(2 * i, 2 * i + 1).atohex());
                    @(negedge clk);
                end
                n_we = 1'b0;
            end else if (kind == "R") begin
                void'($fscanf(fi, "%d %d", a, b));
                $fwrite(fo, "R ");
                for (int i = 0; i < b; i++) begin
                    n_addr = 14'(a + i); @(negedge clk);
                    $fwrite(fo, "%02x", n_rdata);
                end
                $fwrite(fo, "\n");
            end else if (kind == "T") begin
                void'($fscanf(fi, "%s", hex));
                for (int i = 0; i < 256; i++) trng[i] = 8'(hex.substr(2 * i, 2 * i + 1).atohex());
            end else if (kind == "K") begin
                void'($fscanf(fi, "%d", a)); trng_ok = a != 0;
            end else begin
                void'($fscanf(fi, "%d %d %d", a, b, c));
                ps = 2'(a); job = 3'(b); det = c != 0;
                start = 1'b1; t0 = cyc; @(negedge clk); start = 1'b0;
                while (!done) begin
                    @(negedge clk);
                    if (cyc - t0 > 2000000) $fatal(1, "job hangs, pc %0d", dut.pc);
                end
                $fwrite(fo, "J %0d %0d %0d\n", status, out_len, cyc - t0);
                -> dump_ev; #1; njob++;
                $fflush(fo);
            end
        end
        $fclose(fo);
        $finish;
    end
endmodule
