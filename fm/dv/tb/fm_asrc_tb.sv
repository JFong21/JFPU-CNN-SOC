// fm_asrc driven by a schedule (fm/dv/test_asrc.py): lines "cycle w value" (a write) and "cycle t" (a
// tick), in order; every output goes to +out as "Y value run fill step".
module fm_asrc_tb;
    logic clk = 1'b0, rst_n = 1'b0;
    always #10 clk = !clk;
    string fin, fout;
    int fi, fo, cyc, c, v, r;
    logic wv, tick, ov, run;
    logic signed [15:0] wd, y;
    logic [15:0] fill, n_resync, n_under;
    logic signed [34:0] step_o;
    fm_asrc dut (.clk, .rst_n, .wv, .wd, .tick, .ov, .y, .run, .fill, .step_o, .n_resync, .n_under);
    initial begin
        string kind;
        if (!$value$plusargs("in=%s", fin)) fin = "sched.txt";
        if (!$value$plusargs("out=%s", fout)) fout = "out.txt";
        fi = $fopen(fin, "r");
        fo = $fopen(fout, "w");
        wv = 1'b0; tick = 1'b0; wd = '0;
        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        cyc = 0;
        while ($fscanf(fi, "%d %s", c, kind) == 2) begin
            if (kind == "w") r = $fscanf(fi, "%d", v);
            while (cyc < c) begin
                @(posedge clk); wv <= 1'b0; tick <= 1'b0; cyc++;
            end
            if (kind == "w") begin wv <= 1'b1; wd <= 16'(v); end
            else tick <= 1'b1;
        end
        @(posedge clk); wv <= 1'b0; tick <= 1'b0;
        repeat (200) @(posedge clk);
        $fwrite(fo, "S %0d %0d\n", n_resync, n_under);
        $fclose(fo);
        $finish;
    end
    always_ff @(posedge clk) if (rst_n && ov) $fwrite(fo, "Y %0d %0d %0d %0d %0d %0d %0d\n", y, run, step_o, dut.f, dut.mu, dut.faa, dut.integ);
endmodule
