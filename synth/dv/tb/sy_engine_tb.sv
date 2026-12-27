// sy_engine alone. Stimulus file (+STIM): first line "N <samples>", then actions sorted by
// sample:  "<sample> E <type> <key> <note>"   event, applied at that sample's tick
//          "<sample> W <sw>"                  switches from that sample on
// Log (+OUT): "S <smp>" per sample, "T <sample>" when an event was taken, and at the end
// "Z <ev_lost> <overruns> <most clocks a sample took>".
// Ticks come every TPER clocks (the engine needs < 700; the board has 2048).
module sy_engine_tb #(parameter MEM = ".", parameter int TPER = 1024)();
    import sy_pkg::*;
    logic clk = 0, rst_n = 0;
    always #5 clk = !clk;
    logic tick = 0, ev_v = 0;
    logic [15:0] sw = 0;
    logic [2:0] ev_t = 0;
    logic [5:0] ev_k = 0;
    logic [6:0] ev_n = 0;
    logic signed [15:0] smp;
    logic smp_v, clip, ev_take;
    logic [SY_NV-1:0] active;
    logic [7:0] ev_lost, overruns;
    sy_engine #(.NOTE_INIT ({MEM, "/sy_note.hex"}), .SINE_INIT ({MEM, "/sy_sine.hex"})) dut (.*);

    int fi, fo, r, na, b, c, d, nsamp, t, busy, maxbusy;
    string sfile, ofile, kind;
    task automatic step(); @(posedge clk); #1; endtask
    task automatic next_action();
        r = $fscanf(fi, "%d %s", na, kind);
        if (r != 2) na = -1;
    endtask

    initial begin
        if (!$value$plusargs("STIM=%s", sfile)) $fatal(1, "STIM");
        if (!$value$plusargs("OUT=%s", ofile)) $fatal(1, "OUT");
        fi = $fopen(sfile, "r");
        fo = $fopen(ofile, "w");
        r = $fscanf(fi, "N %d", nsamp);
        next_action();
        repeat (3) step();
        rst_n = 1;
        repeat (10) step();
        for (t = 0; t < nsamp; t++) begin
            while (na == t) begin
                if (kind == "E") begin
                    r = $fscanf(fi, "%d %d %d", b, c, d);
                    ev_v = 1; ev_t = 3'(b); ev_k = 6'(c); ev_n = 7'(d); step(); ev_v = 0;
                end else begin
                    r = $fscanf(fi, "%d", b);
                    sw = 16'(b);
                end
                next_action();
            end
            tick = 1; step(); tick = 0;
            repeat (TPER - 1) step();
        end
        $fwrite(fo, "Z %0d %0d %0d\n", ev_lost, overruns, maxbusy);
        $fclose(fo);
        $finish;
    end

    always @(posedge clk) begin
        #2;
        if (tick) busy = 0;
        else busy++;
        if (smp_v) begin
            $fwrite(fo, "S %0d\n", smp);
            if (busy > maxbusy) maxbusy = busy;
        end
        if (ev_take) $fwrite(fo, "T %0d\n", t);
    end
endmodule
