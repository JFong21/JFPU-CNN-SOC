// sy_out alone with the board's timing (tick every 2048 clocks, a modulator step every 64).
// +IN: one sample per line (what the engine would have finished in each period);
// +OUT: "B <32 bits of a period>" per period, starting with the period before the first tick.
module sy_out_tb ();
    import sy_pkg::*;
    logic clk = 0, rst_n = 0;
    always #5 clk = !clk;
    logic [10:0] cnt = 0;
    logic signed [15:0] smp = 0, x_dbg;
    logic aud;
    wire tick = cnt == 11'd2047, ds_stb = cnt[5:0] == 6'd31;
    sy_out dut (.*);
    always @(posedge clk) if (rst_n) cnt <= cnt + 1;

    int fi, fo, v, n;
    string ifile, ofile, bits;
    initial begin
        if (!$value$plusargs("IN=%s", ifile)) $fatal(1, "IN");
        if (!$value$plusargs("OUT=%s", ofile)) $fatal(1, "OUT");
        fi = $fopen(ifile, "r");
        fo = $fopen(ofile, "w");
        #22 rst_n = 1;
        n = 0;
        // the engine's sample for period t is ready long before tick t+1
        while ($fscanf(fi, "%d", v) == 1) begin
            @(posedge clk iff tick);
            #1;
            repeat (600) @(posedge clk);
            #1 smp = 16'(v);
            n++;
        end
        @(posedge clk iff tick);
        repeat (2047) @(posedge clk);
        #3;
        $fclose(fo);
        $finish;
    end
    logic ds_q = 0;                    // the bit a step makes is on the pin the clock after
    always @(posedge clk) ds_q <= ds_stb && rst_n;
    always @(posedge clk) begin
        #2;
        if (ds_q) begin
            bits = {bits, aud ? "1" : "0"};
            if (bits.len() == 32) begin $fwrite(fo, "B %s\n", bits); bits = ""; end
        end
    end
endmodule
