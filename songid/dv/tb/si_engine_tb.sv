// si_engine driven from a file (songid/dv/sidv.py writes it). Stimulus (+in=FILE):
//   W region addr data      a library / configuration write (hex)
//   G thr minv margin dfloor dshift nsongs win       the configuration (taken at the next clear)
//   A pace n  then n samples (hex, 16 bits)          samples, one every pace clocks (waits for room)
//   X rep mic seq           a cut (waits for cut_rdy)
// Outputs (+out=FILE): P key t1 (every pair the matcher takes), F t npk b0 b1 b2 (each frame's peaks),
// R match mic s1 c1 s2 c2 off secs frames peaks pairs hits votes cycles rep seq; at the end
// D dcol, then C <256 x 1 hex> for columns 0..319 (the spectrogram memory), B bars.
`timescale 1ns/1ps
module si_engine_tb;
    import si_pkg::*;
    logic clk = 0, rst_n = 0;
    always #10 clk = ~clk;
    cfg_t  cfg_in = CFG_DEF;
    logic  in_v = 0, in_rdy, cut_v = 0, cut_rep = 0, cut_mic = 0, cut_rdy;
    logic signed [15:0] in_x = 0;
    logic [15:0] cut_seq = 0;
    logic  lw_we = 0;
    logic [1:0] lw_region = 0;
    logic [15:0] lw_addr = 0;
    logic [22:0] lw_data = 0;
    logic  dsp_we;
    logic [16:0] dsp_wa;
    logic [3:0] dsp_wd;
    logic [8:0] dcol;
    logic  res_v, res_rep, res_any, frame_v, busy;
    logic [15:0] res_seq;
    res_t  res;
    logic [7:0] bars [SI_SONGS];
    logic [12:0] t;
    cfg_t  ccfg;
    logic [31:0] n_clips, n_match, n_frames, n_pairs;
    si_engine #(.TW_INIT ("sp_twiddle.hex")) dut (.*);

    logic [3:0] dmem [SI_NCOL * 256];
    initial for (int i = 0; i < SI_NCOL * 256; i++) dmem[i] = 0;
    always_ff @(posedge clk) if (dsp_we) dmem[dsp_wa] <= dsp_wd;

    integer fi, fo, code, a1, a2, a3, a4, a5, a6, a7, n, pace;
    initial begin
        string fin, fout, tag;
        if (!$value$plusargs("in=%s", fin)) fin = "stim.txt";
        if (!$value$plusargs("out=%s", fout)) fout = "out.txt";
        fi = $fopen(fin, "r");
        fo = $fopen(fout, "w");
        repeat (3) @(posedge clk);
        #1 rst_n = 1;
        while (1) begin
            code = $fscanf(fi, "%s", tag);
            if (code != 1) break;
            if (tag == "W") begin
                void'($fscanf(fi, "%h %h %h\n", a1, a2, a3));
                @(negedge clk);
                lw_we = 1; lw_region = 2'(a1); lw_addr = 16'(a2); lw_data = 23'(a3);
                @(negedge clk);
                lw_we = 0;
            end else if (tag == "G") begin
                void'($fscanf(fi, "%d %d %d %d %d %d %d\n", a1, a2, a3, a4, a5, a6, a7));
                cfg_in = '{thr: 9'(a1), minv: 8'(a2), margin: 8'(a3), dfloor: 9'(a4), dshift: 3'(a5),
                           nsongs: 6'(a6), win: 13'(a7)};
            end else if (tag == "A") begin
                void'($fscanf(fi, "%d %d", pace, n));
                for (int i = 0; i < n; i++) begin
                    void'($fscanf(fi, "%h", a1));
                    @(negedge clk);
                    while (!in_rdy) @(negedge clk);
                    in_v = 1; in_x = 16'(a1);
                    @(negedge clk);
                    in_v = 0;
                    repeat (pace - 1) @(negedge clk);
                end
            end else if (tag == "X") begin
                void'($fscanf(fi, "%d %d %d\n", a1, a2, a3));
                @(negedge clk);
                while (!cut_rdy) @(negedge clk);
                cut_v = 1; cut_rep = a1[0]; cut_mic = a2[0]; cut_seq = 16'(a3);
                @(negedge clk);
                cut_v = 0;
            end
        end
        // wait for the engine to finish everything it can
        repeat (20) @(negedge clk);
        while (busy || !cut_rdy || dut.st != dut.E_IDLE) @(negedge clk);
        repeat (100) @(negedge clk);
        $fwrite(fo, "D %0d\n", dcol);
        for (int c = 0; c < SI_NCOL; c++) begin
            string s = "";
            for (int b = 0; b < 256; b++) s = {s, $sformatf("%h", dmem[c * 256 + b])};
            $fwrite(fo, "C %s\n", s);
        end
        begin
            string s = "";
            for (int i = 0; i < SI_SONGS; i++) s = {s, $sformatf(" %0d", bars[i])};
            $fwrite(fo, "B%s\n", s);
        end
        $fwrite(fo, "S %0d %0d %0d %0d\n", n_clips, n_match, n_frames, n_pairs);
        $fclose(fo);
        $finish;
    end

    always @(posedge clk) if (rst_n) begin
        if (dut.pv && dut.prdy) $fwrite(fo, "P %0d %0d\n", dut.pkey, dut.pt1);
        if (dut.u_front.done) $fwrite(fo, "F %0d %0d %0d %0d %0d\n", t, dut.u_front.pk_n, dut.u_front.pk_b[0],
                                        dut.u_front.pk_b[1], dut.u_front.pk_b[2]);
        if (res_v) $fwrite(fo, "R %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d\n",
                           res.match, res.mic, res.s1, res.c1, res.s2, res.c2, res.off, res.secs, res.frames,
                           res.peaks, res.pairs, res.hits, res.votes, res.cycles, res_rep, res_seq);
    end
endmodule
