// si_core with si_udp's side of the interface driven from a file (songid/dv/sidv.py writes it) and
// the microphone pin driven from PDM bits. Stimulus (+in=FILE):
//   W region addr data      a library write (hex; region 2 titles)
//   G thr minv margin dfloor dshift nsongs win       the configuration
//   A pace n  then n samples (hex)                   network samples, one every pace clocks
//   X rep seq               a network cut (waits for cut_rdy)
//   M sel ch                the source (1 microphone) and the microphone channel
//   B n  then n hex digits  PDM bits, 2 a PDM clock: digit bit 0 the high-phase mic, bit 1 the low
//   T n                     wait n clocks
// Outputs (+out=FILE): P key t1, F t npk b0 b1 b2, R ... (as si_engine_tb), Q mic-samples overruns
// f fir_dc output on the microphone channel (+ftrace), dyn i code (the text memory, +tw); at the end D dcol, C columns, B bars, S counters, V a VGA frame off the pins (+vga).
`timescale 1ns/1ps
module si_core_tb;
    import si_pkg::*;
    logic clk = 0, rst_n = 0;
    always #10 clk = ~clk;
    logic pix_en = 0;
    always @(posedge clk) pix_en <= !pix_en;
    logic  mic_sel = 0, mic_ch = 1, pdm_clk, pdm_dat;
    cfg_t  cfg = CFG_DEF;
    logic  u_in_v = 0, u_in_rdy, u_cut_v = 0, u_cut_rep = 0, u_cut_rdy;
    logic signed [15:0] u_in_x = 0;
    logic [15:0] u_cut_seq = 0;
    logic  lw_we = 0;
    logic [1:0] lw_region = 0;
    logic [15:0] lw_addr = 0;
    logic [22:0] lw_data = 0;
    logic  res_v, res_rep, busy;
    logic [15:0] res_seq, level;
    res_t  res;
    logic [3:0] vga_r, vga_g, vga_b;
    logic  vga_hs, vga_vs;
    logic [31:0] n_mic, n_over, n_clips, n_match, n_frames, n_pairs;
    si_core dut (.*);

    // PDM: a frame of 2 bits per PDM clock, advanced at each rising edge
    logic [1:0] pbits [$];
    logic [1:0] pcur = 0;
    logic       pclk_q = 0;
    int n_stb = 0;
    bit b_first = 0;
    always @(posedge clk) begin
        pclk_q <= pdm_clk;
        if (dut.p_stb) n_stb <= n_stb + 1;
        if (pdm_clk && !pclk_q && pbits.size() > 0) begin
            // PDM frames before this one: those strobed so far and the last period's, whose
            // strobe (pdm_rx: at the next period's start) comes a clock from now
            if (b_first) begin $fwrite(fo, "b %0d\n", n_stb + 1); b_first = 0; end   // (or n_stb: see test_core.py)
            pcur <= pbits.pop_front();
        end
    end
    always_comb pdm_dat = pdm_clk ? pcur[0] : pcur[1];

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
                cfg = '{thr: 9'(a1), minv: 8'(a2), margin: 8'(a3), dfloor: 9'(a4), dshift: 3'(a5),
                        nsongs: 6'(a6), win: 13'(a7)};
            end else if (tag == "A") begin
                void'($fscanf(fi, "%d %d", pace, n));
                for (int i = 0; i < n; i++) begin
                    void'($fscanf(fi, "%h", a1));
                    @(negedge clk);
                    while (!u_in_rdy) @(negedge clk);
                    u_in_v = 1; u_in_x = 16'(a1);
                    @(negedge clk);
                    u_in_v = 0;
                    repeat (pace - 1) @(negedge clk);
                end
            end else if (tag == "X") begin
                void'($fscanf(fi, "%d %d\n", a1, a2));
                @(negedge clk);
                while (!u_cut_rdy) @(negedge clk);
                u_cut_v = 1; u_cut_rep = a1[0]; u_cut_seq = 16'(a2);
                @(negedge clk);
                u_cut_v = 0;
            end else if (tag == "M") begin
                void'($fscanf(fi, "%d %d\n", a1, a2));
                @(negedge clk);
                mic_sel = a1[0]; mic_ch = a2[0];
            end else if (tag == "B") begin
                void'($fscanf(fi, "%d", n));
                for (int i = 0; i < n; i++) begin
                    a1 = $fgetc(fi);
                    while (a1 == 32 || a1 == 10) a1 = $fgetc(fi);
                    pbits.push_back(2'(a1 - 48));
                end
                b_first = 1;
                while (pbits.size() > 0) @(negedge clk);
                repeat (64) @(negedge clk);
            end else if (tag == "T") begin
                void'($fscanf(fi, "%d\n", a1));
                repeat (a1) @(negedge clk);
            end
        end
        repeat (20) @(negedge clk);
        while (busy || !dut.e_cut_rdy || dut.u_eng.st != dut.u_eng.E_IDLE || dut.u_text.busy || dut.sw_pend)
            @(negedge clk);
        repeat (100) @(negedge clk);
        $fwrite(fo, "Q %0d %0d\n", n_mic, n_over);
        if ($test$plusargs("tw")) for (int i = 0; i < 240; i++) if (dut.u_vga.dyn[i] != 0) $fwrite(fo, "dyn %0d %0d\n", i, dut.u_vga.dyn[i]);
        $fwrite(fo, "D %0d\n", dut.dcol);
        if ($test$plusargs("cols"))
            for (int c = 0; c < SI_NCOL; c++) begin
                string s = "";
                for (int b = 0; b < 256; b++) s = {s, $sformatf("%h", dut.u_vga.u_sp.mem[c * 256 + b])};
                $fwrite(fo, "C %s\n", s);
            end
        begin
            string s = "";
            for (int i = 0; i < SI_SONGS; i++) s = {s, $sformatf(" %0d", dut.bars[i])};
            $fwrite(fo, "B%s\n", s);
        end
        $fwrite(fo, "S %0d %0d %0d %0d\n", n_clips, n_match, n_frames, n_pairs);
        if ($test$plusargs("vga")) grab_vga();
        $fclose(fo);
        $finish;
    end

    always @(posedge clk) if (rst_n) begin
        if (dut.u_eng.pv && dut.u_eng.prdy) $fwrite(fo, "P %0d %0d\n", dut.u_eng.pkey, dut.u_eng.pt1);
        if (dut.u_eng.u_front.done)
            $fwrite(fo, "F %0d %0d %0d %0d %0d\n", dut.u_eng.t, dut.u_eng.u_front.pk_n, dut.u_eng.u_front.pk_b[0],
                    dut.u_eng.u_front.pk_b[1], dut.u_eng.u_front.pk_b[2]);
        if (res_v) $fwrite(fo, "R %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d\n",
                           res.match, res.mic, res.s1, res.c1, res.s2, res.c2, res.off, res.secs, res.frames,
                           res.peaks, res.pairs, res.hits, res.votes, res.cycles, res_rep, res_seq);
        if (dut.d_v) $fwrite(fo, "m %0d\n", dut.d_y);
        if (dut.f_v && dut.f_ch == dut.mic_ch && $test$plusargs("ftrace")) $fwrite(fo, "f %0d\n", dut.f_y);
    end

    // one VGA frame: pixel x of line L is 2 (144 + x) clocks after line L-1's horizontal sync
    // starts; line L-1's is the (L + 34)th after the vertical sync starts (si_vga.sv timing)
    task automatic grab_vga();
        logic hs_q, vs_q;
        int k;
        string s;
        repeat (2) begin
            vs_q = vga_vs;
            @(negedge clk);
            while (!(vs_q && !vga_vs)) begin vs_q = vga_vs; @(negedge clk); end
        end
        k = 0;
        hs_q = vga_hs;
        while (k < 480 + 34) begin
            @(negedge clk);
            if (hs_q && !vga_hs) begin
                if (k >= 34) begin
                    s = "";
                    repeat (2 * 144) @(negedge clk);
                    for (int x = 0; x < 640; x++) begin
                        s = {s, $sformatf("%h%h%h", vga_r, vga_g, vga_b)};
                        repeat (2) @(negedge clk);
                    end
                    $fwrite(fo, "V %s\n", s);
                end
                k++;
            end
            hs_q = vga_hs;
        end
    endtask
endmodule
