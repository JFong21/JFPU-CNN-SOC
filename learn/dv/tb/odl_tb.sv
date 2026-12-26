// Bus-script testbench for odl.sv (learn/dv/test_odl.py writes the script and checks the log).
// One command per line, numbers in hex (addresses are offsets in the engine's window):
//   w ADDR DATA         Wishbone write, all four bytes
//   s ADDR DATA SEL     write with a byte select
//   r ADDR              read; logs "r ADDR DATA"
//   p ADDR MASK VALUE   read until (data & MASK) == VALUE; logs "p CYCLES" (cycles spent polling)
//   b                   logs "b BUSY"
//   i N                 N idle cycles
//   x                   reset pulse
module odl_tb;
    parameter int NSLOT = 64;
    logic clk = 0, rst_n = 0, stb = 0, we = 0, ack, busy;
    logic [31:0] adr = 0, dat_w = 0, dat_r;
    logic [3:0]  sel = 4'hF;
    always #5 clk = ~clk;

    odl #(.NSLOT(NSLOT)) dut (.clk, .rst_n, .stb, .we, .adr, .dat_w, .sel, .ack, .dat_r, .busy);

    // one access, the way the core makes them: stb for one cycle, the ack the next
    task automatic access(input logic w, input logic [31:0] a, input logic [31:0] d,
                          input logic [3:0] s, output logic [31:0] q);
        @(negedge clk);
        stb = 1; we = w; adr = 32'h1800_0000 | a; dat_w = d; sel = s;
        @(negedge clk);
        stb = 0; we = 0;
        if (!ack) $fatal(1, "odl_tb: no ack the cycle after stb");
        q = dat_r;
    endtask

    // the engine never acks a cycle it wasn't asked in
    logic stb_q;
    always @(posedge clk) begin
        stb_q <= stb;
        if (rst_n && ack && !stb_q) $fatal(1, "odl_tb: ack without a request");
    end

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
                "s": begin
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
                        if (cyc > 20000000) $fatal(1, "odl_tb: poll timeout");
                    end while ((q & x2) != x3);
                    $fdisplay(lf, "p %0d", cyc);
                end
                "b": $fdisplay(lf, "b %0d", busy);
                "i": begin
                    n = $fscanf(fd, "%h", x1);
                    repeat (x1) @(negedge clk);
                end
                "x": begin
                    @(negedge clk); rst_n = 0;
                    @(negedge clk); rst_n = 1;
                end
                default: $fatal(1, "odl_tb: bad command %s", cmd);
            endcase
        end
        $fclose(lf);
        $finish;
    end
endmodule
