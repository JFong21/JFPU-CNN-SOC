// Testbench for vd_core: mic samples from a file, register writes at given 12.2 kHz sample
// numbers, every stage's output and every frame's registers to files. Checking is in
// dv/test_vd.py, against model/vdmodel.py.
//   +mic=<hex: 8 x 4 hex digits per 48.8 kHz sample>  +wr=<lines "j addr data">  +out=<dir>
//   +gap=<clocks between 48.8 kHz samples, default 1024 (the board: 2048)>
module vd_tb;
    parameter DELAY_INIT = "vd_delay.hex";
    parameter DEC_INIT   = "vd_dec.hex";
    logic clk = 0, rst_n = 0;
    always #5 clk = ~clk;

    logic        in_v = 0;
    logic [2:0]  in_ch = 0;
    logic signed [15:0] in_y = 0;
    logic        wr = 0;
    logic [6:0]  adr = 0;
    logic [31:0] dat_w = 0, rd_dat;
    logic        frame_done, s12_done;

    vd_core #(.DELAY_INIT (DELAY_INIT), .DEC_INIT (DEC_INIT)) u (.*);

    string mic_fn, wr_fn, out;
    int    gap, fmic, fwr, fdec, fy, ffr, n12, nmic, wj, wa, done_all;
    logic [31:0] wd;
    logic [127:0] line;
    logic signed [15:0] s [8];
    int    have_wr;

    // the next scheduled write, applied before 12.2 kHz sample wj starts
    task automatic next_wr();
        have_wr = ($fscanf(fwr, "%d %h %h\n", wj, wa, wd) == 3);
    endtask
    task automatic do_writes(int j);
        while (have_wr && wj <= j) begin
            @(negedge clk); wr = 1; adr = 7'(wa); dat_w = wd;
            @(negedge clk); wr = 0;
            next_wr();
        end
    endtask

    initial begin
        if (!$value$plusargs("mic=%s", mic_fn)) $fatal(1, "+mic");
        if (!$value$plusargs("out=%s", out)) $fatal(1, "+out");
        if (!$value$plusargs("gap=%d", gap)) gap = 1024;
        fmic = $fopen(mic_fn, "r");
        have_wr = 0;
        if ($value$plusargs("wr=%s", wr_fn)) begin fwr = $fopen(wr_fn, "r"); next_wr(); end
        fdec = $fopen({out, "/dec.txt"}, "w");
        fy   = $fopen({out, "/filt.txt"}, "w");
        ffr  = $fopen({out, "/frames.txt"}, "w");
        repeat (5) @(negedge clk);
        rst_n = 1;
        repeat (5) @(negedge clk);
        do_writes(0);
        nmic = 0;
        while (!$feof(fmic)) begin
            if ($fscanf(fmic, "%h %h %h %h %h %h %h %h\n", s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7]) != 8) break;
            for (int c = 0; c < 8; c++) begin
                @(negedge clk); in_v = 1; in_ch = 3'(c); in_y = s[c];
            end
            @(negedge clk); in_v = 0;
            nmic++;
            repeat (gap - 9) @(negedge clk);
        end
        repeat (4 * gap) @(negedge clk);
        begin
            int fr = $fopen({out, "/regs.txt"}, "w");
            for (int a = 0; a < 128; a++) begin
                @(negedge clk); adr = 7'(a);
                @(posedge clk); $fwrite(fr, "%h\n", rd_dat);
            end
            $fclose(fr);
        end
        $fclose(fdec); $fclose(fy); $fclose(ffr);
        $display("vd_tb: %0d mic samples, %0d 12.2 kHz samples", nmic, n12);
        $finish;
    end

    // writes go in between 12.2 kHz samples: after sample j - 1 is done, before j starts
    initial begin
        n12 = 0;
        forever begin
            @(posedge clk);
            if (s12_done) begin
                n12++;
                if (fwr) do_writes(n12);
            end
        end
    end

    // stage monitors
    always @(posedge clk) begin
        if (u.mon_dec) $fwrite(fdec, "%0d %0d %0d\n", n12, u.b, u.xq);
        if (u.mon_y) $fwrite(fy, "%0d %0d %0d\n", n12, u.b, u.xq);
        if (frame_done) begin
            $fwrite(ffr, "F %0d %0d %0d %0d %0d %0d", u.seq, u.nframes, u.ev_det, u.ev_beam, u.ev_cnt, u.ev_lag);
            for (int b = 0; b < 9; b++)
                $fwrite(ffr, " %0d %0d %0d %0d %0d %0d %0d", u.bE[b], u.bN[b], u.bsnr[b], u.bvoi[b], u.bsp[b], u.blag[b], u.bhist[b]);
            $fwrite(ffr, "\n");
        end
    end
endmodule
