// tt_synth alone: frames come from a file (the model's trace), one per fstep, answered after a delay.
// Logs: "S <16 kHz sample>" at smp_v, "T <48.8 kHz sample>" at tick.
module tt_synth_tb;
    import tt_pkg::*;
    logic clk = 0, rst_n = 0;
    always #5 clk = ~clk;
    logic fstep, fdone = 0, smp_v, tick, ds_stb, fstart;
    tt_frame_t fr = '0;
    logic signed [15:0] smp, s48;
    logic [15:0] sat_cnt;
    logic [7:0] late;
    tt_synth dut (.*);

    int fd, nfr, nsmp, code, k;
    int v [17];
    string fn;
    initial begin
        if (!$value$plusargs("frames=%s", fn)) fn = "frames.txt";
        if (!$value$plusargs("n=%d", nsmp)) nsmp = 8000;
        fd = $fopen(fn, "r");
        #100 rst_n = 1;
    end
    // a frame per fstep, 37 clocks later
    always @(posedge clk) if (rst_n && fstep) begin   // (outputs are random before the first reset edge)
        repeat (37) @(posedge clk);
        code = $fscanf(fd, "%d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d\n",
                       v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8], v[9], v[10], v[11], v[12],
                       v[13], v[14], v[15], v[16]);
        if (code != 17) for (k = 0; k < 17; k++) v[k] = 0;
        fr.av <= 6'(v[0]); fr.ah <= 6'(v[1]); fr.af <= 6'(v[2]); fr.f1 <= 12'(v[3]); fr.f2 <= 12'(v[4]);
        fr.f3 <= 12'(v[5]); fr.b1 <= 10'(v[6]); fr.b2 <= 10'(v[7]); fr.b3 <= 10'(v[8]); fr.fz <= 12'(v[9]);
        fr.a2 <= 6'(v[10]); fr.a3 <= 6'(v[11]); fr.a4 <= 6'(v[12]); fr.a5 <= 6'(v[13]); fr.a6 <= 6'(v[14]);
        fr.ab <= 6'(v[15]); fr.f0 <= 13'(v[16]);
        fdone <= 1;
        @(posedge clk) fdone <= 0;
    end
    int ns = 0;
    always @(posedge clk) begin
        if (rst_n && smp_v) begin
            $display("S %0d", smp);
            ns++;
            if (ns == nsmp) begin
                $display("SAT %0d LATE %0d", sat_cnt, late);
                $finish;
            end
        end
        if (rst_n && tick) $display("T %0d", s48);
    end
endmodule
