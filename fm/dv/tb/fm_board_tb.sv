// Whole-board testbench: nexys_a7_fm_top (Xilinx primitives from netstack/dv/xilinx_stubs.sv) with its
// RMII pins on a cable to a PC (mde/dv/tb/net_dpi.c): a Python PC on a Unix socket (+net=unix:<path>:
// wifi/dv/wfnet.py) or a Linux TAP device (+net=tap:<name>), as adsb/dv/tb/ab_board_tb.sv. Besides:
//   a keyboard on PS2_CLK/PS2_DATA: a UDP datagram from the PC to port 29298 isn't put on the pins;
//     its payload bytes are typed instead (PS/2 frames, a bit every 2 x KB_HALF clocks)
//   a UDP datagram to port 29299 (not put on the pins either) asks for the screen: once fm_text has
//     written all its fields twice more, one VGA frame is captured from the pins (<prefix>.frame:
//     "V <640 x 3 hex>" a row) with the state the screen shows (<prefix>.state)
//   +out=<prefix>   <prefix>.dgrams: "K seq" per sample datagram fm_udp took; <prefix>.spec: "F sel n",
//                   the first sample of every spectrum frame (band: samples taken, multiplex: fm_core's
//                   multiplex outputs); <prefix>.asrc: "W cycle value" (the resampler's writes),
//                   "T cycle" (ticks), "Y value" (its outputs); <prefix>.jack: the audio pin's ones per
//                   jack sample period
//   +ifg=<clocks>   the line idle that much longer after each frame from the PC (its pace)
//   +cycles=<n>     stop after n clocks of 50 MHz (default: run until the PC closes the cable)
`timescale 1ns/1ps
module fm_board_tb;
    import "DPI-C" function int  net_open(input string spec);
    import "DPI-C" function int  net_recv(output byte unsigned b [2048]);
    import "DPI-C" function void net_send(input byte unsigned b [2048], input int n);

    logic clk100 = 1'b0;
    always #5 clk100 = !clk100;

    logic [15:0] sw = 16'h0000;
    logic [15:0] led;
    logic        ca, cb, cc, cd, ce, cf, cg, dp;
    logic [7:0]  an;
    logic        refclk, eth_rstn, crs_dv = 1'b0, tx_en, mdc;
    logic [1:0]  rxd = 2'b00, txd;
    wire         mdio;
    logic [3:0]  vga_r, vga_g, vga_b;
    logic        vga_hs, vga_vs;
    logic        ps2c = 1'b1, ps2d = 1'b1;
    wire         aud_pwm;
    logic        aud_sd;
    nexys_a7_fm_top #(.PHY_RST_CYCLES (100), .ARP_TIMEOUT (200_000), .FLASH_CYCLES (1000), .SCAN_LOG2 (4)) dut (
        .CLK100MHZ (clk100), .CPU_RESETN (1'b1), .SW (sw), .LED (led),
        .VGA_R (vga_r), .VGA_G (vga_g), .VGA_B (vga_b), .VGA_HS (vga_hs), .VGA_VS (vga_vs),
        .CA (ca), .CB (cb), .CC (cc), .CD (cd), .CE (ce), .CF (cf), .CG (cg), .DP (dp), .AN (an),
        .PS2_CLK (ps2c), .PS2_DATA (ps2d), .AUD_PWM (aud_pwm), .AUD_SD (aud_sd),
        .ETH_REFCLK (refclk), .ETH_RSTN (eth_rstn), .ETH_CRSDV (crs_dv), .ETH_RXD (rxd),
        .ETH_TXEN (tx_en), .ETH_TXD (txd), .ETH_MDC (mdc), .ETH_MDIO (mdio)
    );
    pullup (aud_pwm);                            // the board's pull-up on the open-drain audio pin
    wire eclk = dut.eth_clk;
    int  cyc = 0;
    always @(posedge eclk) cyc <= cyc + 1;

    function automatic logic [31:0] crc32(input byte unsigned b [2048], input int n);
        logic [31:0] c;
        c = '1;
        for (int i = 0; i < n; i++)
            for (int k = 0; k < 8; k++) c = (c >> 1) ^ ((c[0] ^ b[i][k]) ? 32'hEDB88320 : 32'd0);
        return ~c;
    endfunction

    // ---- the board's frames -> the PC -------------------------------------------------------------
    bit verbose = 1'b0;
    initial verbose = $test$plusargs("verbose");
    byte unsigned tbuf [2048];
    int          tn = 0, tdib = 0, n_tx = 0, n_bad = 0, n_rx = 0;
    logic [7:0]  tcur;
    logic        tx_d = 1'b0, in_frame = 1'b0, t_first = 1'b0;
    logic [31:0] t_stamp;
    always @(posedge eclk) begin
        tx_d <= tx_en;
        if (tx_en) begin
            if (t_first) begin t_stamp = dut.now; t_first = 1'b0; end   // the first byte's first dibit
            tcur = {txd, tcur[7:2]};             // LSB first
            tdib = tdib + 1;
            if (tdib == 4) begin
                tdib = 0;
                if (!in_frame) begin
                    if (tcur == 8'hD5) begin in_frame = 1'b1; t_first = 1'b1; end
                end
                else begin tbuf[tn] = tcur; tn = tn + 1; end
            end
        end else if (tx_d) begin
            if (in_frame && tn >= 18) begin
                if (crc32(tbuf, tn - 4) == {tbuf[tn-1], tbuf[tn-2], tbuf[tn-3], tbuf[tn-4]}) begin
                    net_send(tbuf, tn - 4);
                    $display("TX %0d", t_stamp);
                    n_tx++;
                    if (verbose) $display("%0d board -> pc %0d bytes, type %02x%02x", cyc, tn - 4, tbuf[12], tbuf[13]);
                end else n_bad++;
            end
            tn = 0; tdib = 0; in_frame = 1'b0;
        end else if (!tx_en) begin
            tdib = 0;
            if (!in_frame) tcur = 8'h00;
        end
    end

    // a frame the stack had no room for
    logic [15:0] drop_q = 0;
    always @(posedge eclk) begin
        if (dut.rst_n && dut.stats.rx_drop != drop_q) $display("DROP %0d eng %0d", dut.now, dut.u_net.u_engine.st);
        drop_q <= dut.stats.rx_drop;
    end

    // ---- logs for the test ------------------------------------------------------------------------------
    int fdec = 0, fspec = 0, fas = 0, fjack = 0;
    string pre = "out";
    initial begin
        if ($value$plusargs("out=%s", pre)) begin
            fdec  = $fopen({pre, ".dgrams"}, "w");
            fspec = $fopen({pre, ".spec"}, "w");
            fas   = $fopen({pre, ".asrc"}, "w");
            fjack = $fopen({pre, ".jack"}, "w");
        end
    end
    logic [31:0] ndg_q = 0;
    int          nmpx = 0, ones = 0;
    always @(posedge eclk) if (dut.rst_n === 1'b1 && cyc > 100) begin      // (not in the random state before reset)
        if (fdec != 0 && dut.u_udp.n_dgram != ndg_q) $fwrite(fdec, "K %0d\n", dut.u_udp.exp_seq - 1);
        ndg_q <= dut.u_udp.n_dgram;
        if (fspec != 0 && dut.u_spec.fr_v)
            $fwrite(fspec, "F %0d %0d\n", dut.u_spec.fr_sel, dut.u_spec.fr_sel ? nmpx - 1 : dut.n_smp - 1);
        if (dut.mv) nmpx <= nmpx + 1;
        if (fas != 0) begin
            if (dut.av)    $fwrite(fas, "W %0d %0d\n", cyc, dut.amono);
            if (dut.tick)  $fwrite(fas, "T %0d\n", cyc);
            if (dut.as_ov) $fwrite(fas, "Y %0d\n", dut.as_y);
        end
        ones <= dut.tick ? 0 : ones + (aud_pwm === 1'b1 ? 1 : 0);
        if (fjack != 0 && dut.tick && dut.as_run) $fwrite(fjack, "%0d %0d\n", ones, dut.jack);
    end

    // ---- the keyboard ------------------------------------------------------------------------------------
    int kb_half = 600;                           // 12 us: a 42 kHz PS/2 clock, as fast as sy_ps2 is sure of
    initial void'($value$plusargs("kb_half=%d", kb_half));
    byte unsigned kq [$];
    task automatic ps2_byte(input byte unsigned b);
        logic [10:0] f;
        f = {1'b1, ~^b, b, 1'b0};                // stop, odd parity, data LSB first, start
        for (int i = 0; i < 11; i++) begin
            ps2d = f[i];
            repeat (kb_half) @(posedge eclk);
            ps2c = 1'b0;                         // the keyboard's data is read on the falling edge
            repeat (kb_half) @(posedge eclk);
            ps2c = 1'b1;
        end
        ps2d = 1'b1;
        repeat (8 * kb_half) @(posedge eclk);
    endtask
    initial forever begin
        @(posedge eclk);
        if (kq.size() > 0) begin
            ps2_byte(kq.pop_front());
            if (kq.size() == 0) $display("%0d keys done", cyc);
        end
    end

    // ---- the screen ------------------------------------------------------------------------------------------
    bit shot_req = 0;
    task automatic shot();
        int f, n;
        string row;
        n = 0;
        while (n < 2) begin @(posedge eclk); if (dut.tx_pass) n++; end
        // the frame: wait for the first pixel on the pins, then 480 rows of 640
        f = $fopen({pre, ".frame"}, "w");
        while (!(dut.px_de && dut.px_x == 0 && dut.px_y == 0 && dut.u_disp.pe)) @(posedge eclk);
        for (int y = 0; y < 480; y++) begin
            row = "";
            for (int x = 0; x < 640; x++) begin
                while (!(dut.px_de && dut.px_x == 10'(x) && dut.px_y == 10'(y))) @(posedge eclk);
                if (dut.VGA_HS !== 1'b1 || dut.VGA_VS !== 1'b1) $error("sync during the picture at %0d,%0d", x, y);
                row = {row, $sformatf("%03x", {vga_r, vga_g, vga_b})};
                @(posedge eclk);
            end
            $fwrite(f, "V %s\n", row);
        end
        $fclose(f);
        // the state the screen showed
        f = $fopen({pre, ".state"}, "w");
        $fwrite(f, "centre %0d\ntune %0d\nvol %0d\npi %0d\npi_v %0d\npty %0d\ntp %0d\nta %0d\n", dut.centre,
                dut.tune, dut.vol, dut.pi, dut.pi_v, dut.pty, dut.tp, dut.ta);
        $fwrite(f, "ct_h %0d\nct_m %0d\nct_off %0d\nct_mjd %0d\nct_v %0d\n", dut.ct_h, dut.ct_m, dut.ct_off, dut.ct_mjd, dut.ct_v);
        $fwrite(f, "q_pw %0d\nq_m1 %0d\nq_var %0d\np_snr %0d\nstereo %0d\nblend %0d\nrds_q %0d\nsync %0d\n", dut.q_pw,
                dut.q_m1, dut.q_var, dut.p_snr, dut.stereo, dut.blend, dut.rds_q, dut.rds_sync);
        $fwrite(f, "n_sync %0d\nn_grp %0d\nn_dgram %0d\nn_lost %0d\nn_resync %0d\nn_asent %0d\nn_adrop %0d\nn_gdrop %0d\n",
                dut.n_sync, dut.n_grp, dut.n_dgram, dut.n_lost, dut.n_resync, dut.n_asent, dut.n_adrop, dut.n_gdrop);
        $fwrite(f, "as_step %0d\nas_fill %0d\nas_under %0d\nas_resync %0d\nas_run %0d\nmode %0d\ndeemph %0d\nmaxb %0d\n",
                dut.as_step, dut.as_fill, dut.as_under, dut.as_resync, dut.as_run, dut.mode, dut.deemph, dut.maxb);
        for (int k = 0; k < 8; k++) $fwrite(f, "ps%0d %0d\n", k, dut.u_core.u_dec.ps[k]);
        for (int k = 0; k < 64; k++) $fwrite(f, "rt%0d %0d\n", k, dut.u_core.u_dec.rt[k]);
        for (int k = 0; k < 768; k++) $fwrite(f, "lv%0d %0d\n", k, dut.u_spec.lv_ram[k]);
        $fclose(f);
        f = $fopen({pre, ".shot_done"}, "w");
        $fclose(f);
    endtask
    initial forever begin
        @(posedge eclk);
        if (shot_req) begin shot(); shot_req = 0; end
    end

    // ---- the PC's frames -> the board's pins -------------------------------------------------------
    byte unsigned rbuf [2048];
    int ifg = 0;                                 // +ifg=<clocks>: idle after each frame (the PC's pace)
    initial void'($value$plusargs("ifg=%d", ifg));
    task automatic send_frame(input int n);
        logic [31:0] c;
        int m;
        m = n < 60 ? 60 : n;                     // pad to the minimum
        for (int i = n; i < m; i++) rbuf[i] = 8'h00;
        c = crc32(rbuf, m);
        {rbuf[m+3], rbuf[m+2], rbuf[m+1], rbuf[m]} = c;
        @(negedge eclk);
        crs_dv = 1'b1;
        for (int i = 0; i < 7; i++) for (int k = 0; k < 4; k++) begin rxd = 2'b01; @(negedge eclk); end
        for (int k = 0; k < 4; k++) begin rxd = (k == 3) ? 2'b11 : 2'b01; @(negedge eclk); end
        $display("RX %0d", dut.now);             // the first byte's first dibit is on the pins
        for (int i = 0; i < m + 4; i++) for (int k = 0; k < 4; k++) begin
            rxd = rbuf[i][2*k +: 2]; @(negedge eclk);
        end
        crs_dv = 1'b0; rxd = 2'b00;
        repeat (48 + ifg) @(negedge eclk);        // the gap (12 bytes), and the PC's pace
    endtask

    // a datagram to the keyboard or screen port never reaches the pins (IPv4, UDP, IHL 5)
    function automatic int tb_port(input int n);
        if (n < 42 || rbuf[12] != 8'h08 || rbuf[13] != 8'h00 || rbuf[14] != 8'h45 || rbuf[23] != 8'd17) return 0;
        return {rbuf[36], rbuf[37]};
    endfunction

    initial begin
        string spec;
        int cycles, n, p;
        if (!$value$plusargs("net=%s", spec)) $fatal(1, "+net=");
        if (!$value$plusargs("cycles=%d", cycles)) cycles = 0;
        if ($value$plusargs("sw=%h", sw)) ;
        if (net_open(spec) != 0) $fatal(1, "can't open %s", spec);
        $display("cable up: %s", spec);
        forever begin
            n = net_recv(rbuf);
            if (n < 0) break;
            p = tb_port(n);
            if (p == 29298) begin
                for (int i = 42; i < n; i++) kq.push_back(rbuf[i]);
                $display("%0d keys: %0d bytes", cyc, n - 42);
            end else if (p == 29299) begin
                shot_req = 1;
                $display("%0d screen asked for", cyc);
            end else if (n >= 14 && n <= 1514) begin
                send_frame(n);
                n_rx++;
            end else repeat (64) @(posedge eclk);
            if (cycles != 0 && cyc >= cycles) break;
        end
        while (shot_req || kq.size() > 0) @(posedge eclk);
        $display("N %0d %0d %0d", n_rx, n_tx, n_bad);
        $display("CNT dgrams %0d lost %0d wait %0d asent %0d adrop %0d gdrop %0d cyc %0d", dut.u_udp.n_dgram,
                 dut.u_udp.n_lost, dut.u_udp.n_wait, dut.n_asent, dut.n_adrop, dut.n_gdrop, cyc);
        if (fdec != 0) begin $fclose(fdec); $fclose(fspec); $fclose(fas); $fclose(fjack); end
        $display("STACK rx_ok %0d rx_drop %0d udp_rx %0d udp_tx %0d udp_drop %0d", dut.stats.rx_ok,
                 dut.stats.rx_drop, dut.stats.udp_rx, dut.stats.udp_tx, dut.stats.udp_drop);
        $finish;
    end
endmodule
