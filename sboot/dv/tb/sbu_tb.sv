// Bus-script testbench for sbu.sv (sboot/dv/test_sbu.py writes the script and checks the log).
// One command per line, numbers in hex:
//   w ADDR DATA [SEL]   Wishbone write (SEL defaults to f)
//   r ADDR              read; logs "r ADDR DATA"
//   p ADDR MASK VALUE   read until (data & MASK) == VALUE; logs "p CYCLES" (cycles spent polling)
//   d                   logs "d DBG_EN"
//   i N                 N idle cycles
//   x                   reset pulse
module sbu_tb;
    parameter logic [255:0] KEYHASH = 256'h000102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f;
    parameter logic [31:0]  MIN_SVN = 32'd3;
    parameter bit           DBG_OK  = 1'b1;   // test_sbu.py builds 0 too (a production board)
    logic clk = 0, rst_n = 0, stb = 0, we = 0, ack, dbg_en;
    logic [31:0] adr = 0, dat_w = 0, dat_r;
    logic [3:0]  sel = 4'hF;
    always #5 clk = ~clk;

    sbu #(.KEYHASH(KEYHASH), .MIN_SVN(MIN_SVN), .DBG_OK(DBG_OK)) dut (
        .clk, .rst_n, .stb, .we, .adr, .dat_w, .sel, .ack, .dat_r, .dbg_en);

    // one access, the way the core makes them: stb for one cycle, wait for the ack
    task automatic access(input logic w, input logic [31:0] a, input logic [31:0] d,
                          input logic [3:0] s, output logic [31:0] q);
        @(negedge clk);
        stb = 1; we = w; adr = 32'h1A00_0000 | a; dat_w = d; sel = s;
        @(negedge clk);
        stb = 0; we = 0;
        if (!ack) $fatal(1, "sbu_tb: no ack the cycle after stb");
        q = dat_r;
    endtask

    integer fd, lf, n, cyc;
    string  cmd, script, logf;
    logic [31:0] x1, x2, x3, q;
    initial begin
        if (!$value$plusargs("script=%s", script)) $fatal(1, "+script=");
        if (!$value$plusargs("log=%s", logf)) $fatal(1, "+log=");
        fd = $fopen(script, "r");
        lf = $fopen(logf, "w");
        repeat (3) @(negedge clk);
        rst_n = 1;
        while (!$feof(fd)) begin
            n = $fscanf(fd, "%s", cmd);
            if (n != 1) break;
            case (cmd)
                "w": begin
                    n = $fscanf(fd, "%h %h", x1, x2);
                    access(1, x1, x2, 4'hF, q);
                end
                "s": begin   // write with a byte select
                    n = $fscanf(fd, "%h %h %h", x1, x2, x3);
                    access(1, x1, x2, x3[3:0], q);
                end
                "r": begin
                    n = $fscanf(fd, "%h", x1);
                    access(0, x1, 0, 4'hF, q);
                    $fdisplay(lf, "r %h %h", x1, q);
                end
                "p": begin
                    n = $fscanf(fd, "%h %h %h", x1, x2, x3);
                    cyc = 0;
                    do begin
                        access(0, x1, 0, 4'hF, q);
                        cyc += 2;
                        if (cyc > 200000) $fatal(1, "sbu_tb: poll timeout");
                    end while ((q & x2) != x3);
                    $fdisplay(lf, "p %0d", cyc);
                end
                "d": $fdisplay(lf, "d %0d", dbg_en);
                "i": begin
                    n = $fscanf(fd, "%h", x1);
                    repeat (x1) @(negedge clk);
                end
                "x": begin
                    @(negedge clk); rst_n = 0;
                    @(negedge clk); rst_n = 1;
                end
                default: $fatal(1, "sbu_tb: bad command %s", cmd);
            endcase
        end
        $fclose(lf);
        $finish;
    end
endmodule
