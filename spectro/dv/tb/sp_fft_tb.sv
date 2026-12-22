// Unit testbench for sp_fft. dv/test_spec.py writes the input frames, runs this and compares
// every bin of every frame with model/spmodel.py (bit exact) and numpy.fft (accuracy).
//
// Plusargs: +in=<file>  one hex 16-bit sample per line, 512 per frame
//           +out=<dir>  fft.txt: per frame 512 lines "re im"; cycles.txt: clocks from the
//                       first sample to done, per frame
//           +gap=<pct>  chance (percent) of an idle clock between samples while loading
//           +back       start loading the next frame the clock after the last bin is read
`timescale 1ns/1ps
module sp_fft_tb;
    parameter TW_INIT = "sp_twiddle.hex";
    logic clk = 1'b0, rst_n = 1'b0;
    always #5 clk = !clk;

    logic               in_v = 1'b0;
    logic signed [15:0] in_x = '0;
    logic               busy, done;
    logic [8:0]         rd_addr = '0;
    logic signed [25:0] rd_re, rd_im;

    sp_fft #(.TW_INIT (TW_INIT)) dut (.*);

    // every testbench action happens 1 ns after a clock edge, when the DUT's flops have settled
    task automatic tick();
        @(posedge clk);
        #1;
    endtask

    localparam int MAXS = 512 * 256;
    logic [15:0] mem [MAXS];
    int nsamp = 0, gap = 0;
    string in_file, out_dir;

    initial begin
        int fd, r, fo, fc, t0;
        int unsigned v;
        bit back;
        if (!$value$plusargs("in=%s", in_file)) $fatal(1, "+in= missing");
        if (!$value$plusargs("out=%s", out_dir)) out_dir = ".";
        if (!$value$plusargs("gap=%d", gap)) gap = 0;
        back = $test$plusargs("back");
        fd = $fopen(in_file, "r");
        while (!$feof(fd) && nsamp < MAXS) begin
            r = $fscanf(fd, "%h\n", v);
            if (r == 1) begin mem[nsamp] = 16'(v); nsamp++; end
        end
        $fclose(fd);
        fo = $fopen({out_dir, "/fft.txt"}, "w");
        fc = $fopen({out_dir, "/cycles.txt"}, "w");
        repeat (3) tick();
        rst_n <= 1'b1;
        repeat (2) tick();
        for (int f = 0; f < nsamp / 512; f++) begin
            t0 = -1;
            for (int i = 0; i < 512; i++) begin
                while (gap > 0 && $urandom_range(99) < gap) begin
                    in_v <= 1'b0;
                    tick();
                end
                in_v <= 1'b1;
                in_x <= mem[f * 512 + i];
                tick();
                if (t0 < 0) t0 = int'($time / 10);   // the clock the first sample went in
            end
            in_v <= 1'b0;
            while (!done) tick();
            $fwrite(fc, "%0d\n", int'($time / 10) - t0 + 1);
            // read every bin: address before an edge, data just after it
            for (int k = 0; k < 512; k++) begin
                rd_addr <= 9'(k);
                tick();
                $fwrite(fo, "%0d %0d\n", rd_re, rd_im);
                assert (!busy);
            end
            if (!back) repeat (5) tick();
        end
        $fclose(fo);
        $fclose(fc);
        $finish;
    end

    initial begin
        #500ms $fatal(1, "timeout");
    end
endmodule
