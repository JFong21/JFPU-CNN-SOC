// Testbench top for bf_core. Stimulus and monitors live here in SystemVerilog so a whole
// second of audio (100 M clocks) simulates in seconds; dv/test_bf.py builds the PDM file,
// runs this, and checks every log against model/bfmodel.py bit for bit.
//
// Plusargs: +pdm=<file> one hex byte per PDM frame (bit m = mic m)
//           +out=<dir>  where the logs go     +sw=<hex> switch value
//           +swseq=<file> after the run: one hex switch value per line, each held for
//                         +swhold=<n> clocks, then the LEDs and digits logged to swseq.txt
// Logs: cic.txt, dc.txt, beam.txt, block.txt, audio.txt, eth.txt (one frame per line, hex
//       bytes from the preamble on).
//
// With +define+BOARD the DUT is the whole board top (board/nexys_a7_bf_top.sv) on the
// simulation stand-ins of dv/tb/xilinx_stubs.sv (copied from the repo's dv/tb), so the
// clocking, resets, PHY reset and pin wiring are covered by the same bit-exact checks.
`timescale 1ns/1ps
`ifdef BOARD
 `define CORE dut.u_core
`else
 `define CORE dut
`endif
module bf_tb;
    parameter int BLOCK_LOG2 = 8;
    parameter     COEF_INIT  = "fir_coef.hex";
    parameter     DELAY_INIT = "delay_tab.hex";

    logic clk = 1'b0, eth_clk = 1'b0, rst_n = 1'b0, eth_rst_n = 1'b0;
    always #5  clk = !clk;
    always #10 eth_clk = !eth_clk;

    logic        pdm_clk;
    logic [3:0]  pdm_dat = '0;
    logic [15:0] sw = '0, led;
    logic [7:0]  seg_n, an_n;
    logic        tx_en;
    logic [1:0]  txd;

`ifdef BOARD
    logic pdm_clk1, refclk, phy_rstn, mdc;
    nexys_a7_bf_top #(.COEF_INIT (COEF_INIT), .DELAY_INIT (DELAY_INIT),
                      .BLOCK_LOG2 (BLOCK_LOG2), .PHY_RST_CYCLES (100)) dut (
        .CLK100MHZ (clk), .CPU_RESETN (rst_n), .SW (sw), .LED (led),
        .CA (seg_n[0]), .CB (seg_n[1]), .CC (seg_n[2]), .CD (seg_n[3]), .CE (seg_n[4]),
        .CF (seg_n[5]), .CG (seg_n[6]), .DP (seg_n[7]), .AN (an_n),
        .PDM_CLK0 (pdm_clk), .PDM_CLK1 (pdm_clk1), .PDM_DAT (pdm_dat),
        .ETH_REFCLK (refclk), .ETH_RSTN (phy_rstn), .ETH_TXEN (tx_en), .ETH_TXD (txd),
        .ETH_MDC (mdc));
    wire core_rst_n = dut.u_core.rst_n;
    wire eth_clk_mon = dut.eth_clk;
    always @(posedge clk) if (core_rst_n) begin
        assert (pdm_clk1 == pdm_clk);
        assert (mdc == 1'b0);
    end
`else
    bf_core #(.COEF_INIT (COEF_INIT), .DELAY_INIT (DELAY_INIT), .BLOCK_LOG2 (BLOCK_LOG2),
              .REFRESH_LOG2 (6)) dut (
        .clk, .rst_n, .eth_clk, .eth_rst_n, .pdm_clk, .pdm_dat, .sw, .led, .seg_n, .an_n,
        .rmii_tx_en (tx_en), .rmii_txd (txd));
    wire core_rst_n = rst_n;
    wire eth_clk_mon = eth_clk;
`endif

    // ---- stimulus ---------------------------------------------------------------------
    localparam int MAXF = 1 << 22;
    logic [7:0] pdm_mem [MAXF];
    int nframes, fi = 0;
    string pdm_file, out_dir;
    int f_cic, f_dc, f_beam, f_blk, f_aud, f_eth;
    bit log_on = 1'b1;

    initial begin
        if (!$value$plusargs("pdm=%s", pdm_file)) $fatal(1, "+pdm= missing");
        if (!$value$plusargs("out=%s", out_dir)) out_dir = ".";
        if (!$value$plusargs("sw=%h", sw)) sw = '0;
        nframes = 0;
        begin
            int fd, r;
            int unsigned v;
            fd = $fopen(pdm_file, "r");
            if (fd == 0) $fatal(1, "can't open %s", pdm_file);
            while (!$feof(fd) && nframes < MAXF) begin
                r = $fscanf(fd, "%h\n", v);
                if (r == 1) begin pdm_mem[nframes] = 8'(v); nframes++; end
            end
            $fclose(fd);
        end
        f_cic  = $fopen({out_dir, "/cic.txt"}, "w");
        f_dblk = $fopen({out_dir, "/dispblk.txt"}, "w");
        f_dc   = $fopen({out_dir, "/dc.txt"}, "w");
        f_beam = $fopen({out_dir, "/beam.txt"}, "w");
        f_blk  = $fopen({out_dir, "/block.txt"}, "w");
        f_aud  = $fopen({out_dir, "/audio.txt"}, "w");
        f_eth  = $fopen({out_dir, "/eth.txt"}, "w");
        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        @(posedge eth_clk) eth_rst_n = 1'b1;
    end

    // mic pair p drives line p: mic 2p while pdm_clk is high, mic 2p+1 while it is low,
    // each changing 20 ns after its clock edge (a MEMS mic's output delay)
    always @(posedge pdm_clk) if (core_rst_n) begin
        #20;
        for (int p = 0; p < 4; p++) pdm_dat[p] <= pdm_mem[fi][2 * p];
    end
    always @(negedge pdm_clk) if (core_rst_n && fi < nframes) begin
        #20;
        for (int p = 0; p < 4; p++) pdm_dat[p] <= pdm_mem[fi][2 * p + 1];
        fi = fi + 1;
    end

    // run until the last frame is in and everything after it has drained
    initial begin
        wait (core_rst_n);
        wait (fi >= nframes);
        repeat (20000) @(posedge clk);
        log_on = 1'b0;                    // the monitors stop before their files close
        $fclose(f_cic); $fclose(f_dc); $fclose(f_beam); $fclose(f_blk); $fclose(f_aud);
        $fclose(f_eth);
        $fclose(f_dblk);
        begin
            int fd;
            fd = $fopen({out_dir, "/disp.txt"}, "w");
            for (int d = 7; d >= 0; d--) $fwrite(fd, "%02x ", disp[d]);
            $fwrite(fd, "\n");
            $fclose(fd);
        end
        // switches moved live, after the audio has stopped: the display and LEDs follow
        begin
            string seq_file;
            int fi2, fo, r, hold;
            int unsigned v;
            if ($value$plusargs("swseq=%s", seq_file)) begin
                if (!$value$plusargs("swhold=%d", hold)) hold = 2000;
                fi2 = $fopen(seq_file, "r");
                fo  = $fopen({out_dir, "/swseq.txt"}, "w");
                while (!$feof(fi2)) begin
                    r = $fscanf(fi2, "%h\n", v);
                    if (r != 1) break;
                    sw = 16'(v);
                    repeat (hold / 2) @(posedge clk);
                    $fwrite(fo, "%0d %0d ", `CORE.u_bf.doa_pow, `CORE.u_bf.doa);
                    repeat (hold - hold / 2) @(posedge clk);
                    $fwrite(fo, "%04x %04x %0d %0d %0d", sw, led, `CORE.audio_sel, `CORE.u_bf.doa_pow,
                            `CORE.u_bf.doa);
                    for (int d = 7; d >= 0; d--) $fwrite(fo, " %02x", disp[d]);
                    $fwrite(fo, "\n");
                end
                $fclose(fi2);
                $fclose(fo);
            end
        end
        $display("bf_tb: %0d PDM frames done at %0t", nframes, $time);
        $finish;
    end

    // ---- monitors ---------------------------------------------------------------------
    // 7-segment: remember the segments last shown on each digit (anodes active low)
    logic [7:0] disp [8];
    initial for (int d = 0; d < 8; d++) disp[d] = 8'hFF;
    always @(posedge clk)
        for (int d = 0; d < 8; d++) if (an_n == ~(8'b1 << d)) disp[d] = seg_n;

    always @(posedge clk) if (log_on) begin
        if (`CORE.u_cic.out_stb) begin
            for (int m = 0; m < 8; m++) $fwrite(f_cic, "%0d ", `CORE.u_cic.out[m]);
            $fwrite(f_cic, "\n");
        end
        if (`CORE.u_fir.out_v)  $fwrite(f_dc, "%0d %0d\n", `CORE.u_fir.out_ch, `CORE.u_fir.out_y);
        if (`CORE.u_bf.beam_v)  $fwrite(f_beam, "%0d %0d\n", `CORE.u_bf.beam_b, `CORE.u_bf.beam_y);
        if (`CORE.pk_v) $fwrite(f_aud, "%0d %0d\n", `CORE.pk_src, `CORE.pk_y);
    end
    // block results, logged 8 clocks after block_done: the powers and direction settle at
    // once, the LEDs a few registers later (the next block is thousands of clocks away)
    logic [7:0] blk_d = '0;
    always @(posedge clk) begin
        blk_d <= {blk_d[6:0], `CORE.u_bf.block_done};
        if (blk_d[7] && log_on) begin
            $fwrite(f_blk, "%0d %0d %0d %0d %h", `CORE.u_bf.doa, `CORE.u_bf.doa_pow, `CORE.quiet,
                    `CORE.manual, led);
            for (int b = 0; b < 37; b++) $fwrite(f_blk, " %0d", `CORE.u_bf.pres[b]);
            $fwrite(f_blk, "\n");
        end
    end

    // the display, read off its pins a while after each block (once every digit has been
    // refreshed: 2^REFRESH_LOG2 clocks), with what it should be showing
`ifdef BOARD
    localparam int DISP_WAIT = (1 << 18) + 4096;    // the board scans every 2^18 clocks
`else
    localparam int DISP_WAIT = 9 << 6;              // REFRESH_LOG2 = 6 here
`endif
    int f_dblk, dwait = -1;
    always @(posedge clk) begin
        if (`CORE.u_bf.block_done) dwait = DISP_WAIT;
        else if (dwait > 0) dwait = dwait - 1;
        if (dwait == 0 && log_on) begin
            dwait = -1;
            $fwrite(f_dblk, "%0d %0d %0d %0d %04x", `CORE.audio_sel, `CORE.u_bf.doa_pow, `CORE.quiet,
                    `CORE.manual, led);
            for (int d = 7; d >= 0; d--) $fwrite(f_dblk, " %02x", disp[d]);
            $fwrite(f_dblk, "\n");
        end
    end

    // RMII: collect dibits into bytes, LSB first, one line per frame
    int     nd = 0;
    logic [7:0] sh;
    logic   in_frame = 1'b0;
    always @(posedge eth_clk_mon) if (log_on) begin
        if (tx_en) begin
            sh = {txd, sh[7:2]};
            nd = nd + 1;
            if (nd == 4) begin
                $fwrite(f_eth, "%02x", sh);
                nd = 0;
            end
            in_frame = 1'b1;
        end else if (in_frame) begin
            if (nd != 0) $fwrite(f_eth, " PARTIAL");
            $fwrite(f_eth, "\n");
            in_frame = 1'b0;
            nd = 0;
        end
    end
endmodule
