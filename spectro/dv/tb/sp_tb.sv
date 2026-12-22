// Testbench for the spectrogram engine (default) or the whole board top (+define+BOARD).
// dv/test_spec.py writes the stimulus, runs this, and checks every log against
// model/spmodel.py bit for bit and pixel for pixel.
//
// Engine:  +samples=<file> one hex 16-bit audio sample per line, one every +period=<n> clocks
// Board:   +pdm=<file>     one hex digit per PDM clock: bit 0 = what the data line carries
//                          while the mic clock is high, bit 1 = while it's low
// Both:    +out=<dir>  +sw=<hex>  +sw2=<hex> +sw2_at=<n>: switch to sw2 once n samples are in
//          +noframe    skip the VGA capture at the end
// Logs:    audio.txt (board: the chosen channel's samples), fft.txt (bins 0..255 "re im" of every
//          frame), col.txt ("col bin pixel" per column RAM write), led.txt (LEDs after each hop),
//          frame.txt (one VGA frame off the pins, 480 lines of 640 RGB444 hex), status.txt
`timescale 1ns/1ps
`ifdef BOARD
 `define ENG dut.u_core.u_eng
`else
 `define ENG dut
`endif
module sp_tb;
    parameter     COEF_INIT = "fir_coef.hex";
    parameter     HANN_INIT = "sp_hann.hex";
    parameter     TW_INIT   = "sp_twiddle.hex";
    parameter     CMAP_INIT = "sp_cmap.hex";
    parameter int FPC_BASE  = 2;

    logic clk = 1'b0, rst_n = 1'b0;
    always #5 clk = !clk;

    logic [15:0] sw = '0, sw2 = '0, led;
    logic [3:0]  vr, vg, vb;
    logic        hs, vs;
    int          sw2_at = -1;
    int          nin = 0;                       // samples into the engine so far

`ifdef BOARD
    logic       m_clk, m_lrsel, m_data = 1'b0;
    logic [7:0] an;
    nexys_a7_spec_top #(.COEF_INIT (COEF_INIT), .HANN_INIT (HANN_INIT), .TW_INIT (TW_INIT),
                        .CMAP_INIT (CMAP_INIT), .FPC_BASE (FPC_BASE)) dut (
        .CLK100MHZ (clk), .CPU_RESETN (rst_n), .SW (sw), .LED (led), .AN (an),
        .M_CLK (m_clk), .M_DATA (m_data), .M_LRSEL (m_lrsel),
        .VGA_R (vr), .VGA_G (vg), .VGA_B (vb), .VGA_HS (hs), .VGA_VS (vs));
    always @(posedge clk) if (dut.rst_sr[3]) begin
        assert (m_lrsel == 1'b0);
        assert (an == 8'hFF);
    end
`else
    logic               s_v = 1'b0;
    logic signed [15:0] s_x = '0;
    logic [7:0]         ovr;
    sp_engine #(.HANN_INIT (HANN_INIT), .TW_INIT (TW_INIT), .CMAP_INIT (CMAP_INIT),
                .FPC_BASE (FPC_BASE)) dut (
        .clk, .rst_n, .s_v, .s_x, .sw (sw[10:0]), .led, .overruns (ovr),
        .vga_r (vr), .vga_g (vg), .vga_b (vb), .vga_hs (hs), .vga_vs (vs));
`endif

    task automatic tick();
        @(posedge clk);
        #1;
    endtask

    localparam int MAXS = 1 << 22;
    logic [15:0] smem [MAXS];
    int nst = 0, period = 40;
    string out_dir;
    int f_aud, f_fft, f_col, f_led;
    bit stim_done = 1'b0, noframe;

    initial begin
        string fn;
        int fd, r;
        int unsigned v;
        if (!$value$plusargs("out=%s", out_dir)) out_dir = ".";
        if (!$value$plusargs("sw=%h", sw)) sw = '0;
        if (!$value$plusargs("sw2=%h", sw2)) sw2 = '0;
        if (!$value$plusargs("sw2_at=%d", sw2_at)) sw2_at = -1;
        if (!$value$plusargs("period=%d", period)) period = 40;
        noframe = $test$plusargs("noframe");
`ifdef BOARD
        if (!$value$plusargs("pdm=%s", fn)) $fatal(1, "+pdm= missing");
`else
        if (!$value$plusargs("samples=%s", fn)) $fatal(1, "+samples= missing");
`endif
        fd = $fopen(fn, "r");
        if (fd == 0) $fatal(1, "can't open %s", fn);
        while (!$feof(fd) && nst < MAXS) begin
            r = $fscanf(fd, "%h\n", v);
            if (r == 1) begin smem[nst] = 16'(v); nst++; end
        end
        $fclose(fd);
        f_aud = $fopen({out_dir, "/audio.txt"}, "w");
        f_fft = $fopen({out_dir, "/fft.txt"}, "w");
        f_col = $fopen({out_dir, "/col.txt"}, "w");
        f_led = $fopen({out_dir, "/led.txt"}, "w");
        repeat (5) tick();
        rst_n = 1'b1;
    end

    // ---- stimulus ------------------------------------------------------------------------------
`ifdef BOARD
    // the mic drives the line 20 ns after each clock edge (a MEMS mic's output delay)
    int fi = 0;
    always @(posedge m_clk) if (dut.rst_sr[3] && fi < nst) begin
        #20;
        m_data <= smem[fi][0];
    end
    always @(negedge m_clk) if (dut.rst_sr[3] && fi < nst) begin
        #20;
        m_data <= smem[fi][1];
        fi = fi + 1;
    end
    // after the PDM file the mic keeps clocking and the engine keeps making frames from
    // whatever the line holds; FREEZE (SW9) goes on at the next sample so the picture stays
    // put for the capture, and freeze_at tells the test from which sample on it applied
    bit end_req = 1'b0;
    int freeze_at = -1;
    always @(posedge clk) if (dut.u_core.s_v && !stim_done) begin
        $fwrite(f_aud, "%0d\n", $signed(dut.u_core.s_x));
        nin++;
        if (nin == sw2_at) sw = sw2;
        if (end_req && freeze_at < 0) begin
            sw[9] = 1'b1;
            freeze_at = nin;
        end
    end
    initial begin
        wait (rst_n);
        wait (fi >= nst);
        repeat (20000) tick();
        end_req = 1'b1;
        wait (freeze_at >= 0);
        while (`ENG.st == 0) tick();                  // one more frame starts, frozen
        while (`ENG.st != 0) tick();
        stim_done = 1'b1;
    end
`else
    initial begin
        wait (rst_n);
        repeat (10) tick();
        for (int i = 0; i < nst; i++) begin
            s_v = 1'b1;
            s_x = smem[i];
            tick();
            s_v = 1'b0;
            nin++;
            if (nin == sw2_at) sw = sw2;
            repeat (period - 1) tick();
        end
        stim_done = 1'b1;
    end
`endif

    // ---- monitors ---------------------------------------------------------------------------------
    // (sampled 3 ns after the edge: after the stimulus, which moves at 1 ns)
    bit hop_end = 1'b0;
    always begin
        @(posedge clk);
        #3;
        if (`ENG.pv1) $fwrite(f_fft, "%0d %0d\n", `ENG.fre, `ENG.fim);
        if (`ENG.col_we) $fwrite(f_col, "%0d %0d %0d\n", `ENG.col_wa[16:8], `ENG.col_wa[7:0], `ENG.col_wd);
        if (hop_end) $fwrite(f_led, "%04x\n", led);
        hop_end = `ENG.s_v && &`ENG.hcnt;
    end

    // ---- VGA: sync timing always, one frame captured at the end ---------------------------------
    // Pins change on the pixel enable (div 3 -> 0). Counted in pixels: the visible part of a
    // line starts 48 pixels after HS rises, and the line after VS rises is line 493 of 525.
    int  px = 0, ln = 0, hs_low = 0, hs_per = 0, vs_low = 0, vs_per = 0, frames_seen = 0;
    bit  hs_q = 1'b1, vs_q = 1'b1, capturing = 1'b0, captured = 1'b0, synced = 1'b0;
    int  f_frm;
    always begin
        tick();
        if (rst_n && `ENG.u_vga.div == 2'd0) begin
            px++; hs_per++; vs_per++;
            if (!hs) hs_low++;
            if (!vs) vs_low++;
            if (hs && !hs_q) begin                        // HS rises
                if (synced) begin
                    assert (hs_low == 96) else $error("HS low for %0d pixels", hs_low);
                    assert (hs_per == 800) else $error("line of %0d pixels", hs_per);
                end
                hs_low = 0; hs_per = 0;
                px = -48;
                ln++;
            end
            if (vs && !vs_q) begin                        // VS rises (start of line 492)
                if (synced) begin
                    assert (vs_low == 2 * 800) else $error("VS low for %0d pixels", vs_low);
                    assert (vs_per == 525 * 800) else $error("frame of %0d pixels", vs_per);
                end
                if (hs_per > 0) synced = 1'b1;
                vs_low = 0; vs_per = 0;
                ln = -33;
                frames_seen++;
                if (capturing) begin capturing = 1'b0; captured = 1'b1; $fclose(f_frm); end
                else if (stim_done && !noframe && !captured) begin
                    capturing = 1'b1;
                    f_frm = $fopen({out_dir, "/frame.txt"}, "w");
                end
            end
            if (synced && !(ln >= 0 && ln < 480 && px >= 0 && px < 640))
                assert ({vr, vg, vb} == 12'd0) else $error("colour outside the picture at %0d,%0d", px, ln);
            if (capturing && ln >= 0 && ln < 480 && px >= 0 && px < 640) begin
                $fwrite(f_frm, "%03x", {vr, vg, vb});
                if (px == 639) $fwrite(f_frm, "\n");
            end
            hs_q = hs; vs_q = vs;
        end
    end

    // ---- end -----------------------------------------------------------------------------------------
    initial begin
        int fs;
        wait (stim_done);
        while (`ENG.st != 0) tick();
        if (!noframe) wait (captured);
`ifdef BOARD
        while (`ENG.st != 0) tick();                  // don't cut a frame's log in half
`endif
        fs = $fopen({out_dir, "/status.txt"}, "w");
        $fwrite(fs, "overruns %0d\nwcol %0d\nvga_frames %0d\nsamples %0d\n",
                `ENG.overruns, `ENG.wcol, frames_seen, nin);
`ifdef BOARD
        $fwrite(fs, "freeze_at %0d\n", freeze_at);
`endif
        $fclose(fs);
        $fclose(f_aud); $fclose(f_fft); $fclose(f_col); $fclose(f_led);
        $finish;
    end
endmodule
