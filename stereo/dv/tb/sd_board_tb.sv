// Whole-board testbench: nexys_a7_sd_top (Xilinx primitives from netstack/dv/xilinx_stubs.sv) with its
// RMII pins on a cable to a PC (mde/dv/tb/net_dpi.c): a Python PC on a Unix socket
// (+net=unix:<path>: wifi/dv/wfnet.py) or a Linux TAP device (+net=tap:<name>). Frames from the PC
// get the preamble, SFD and FCS here and go onto the pins as dibits; frames on the board's TX pins
// have their FCS checked and stripped and go to the PC.
//   +net=<spec>      the cable (required)
//   +cycles=<n>      stop after n clocks of 50 MHz (default: run until the PC says it's done)
//   +sw=<hex>        the switches (+sw2=<hex> +sw2_at=<clock>: they change then)
//   +btnc_at=<clock> +btnc_len=<clocks>  BTNC held then (the 7-segment shows the engine's clocks)
//   +out=<prefix>    <prefix>.dsp / .ev as stereo/dv/tb/sd_core_tb.sv, with the PC's frame numbers;
//                    +vga: <prefix>.vga, the VGA pins (every frame once a depth frame is shown)
`timescale 1ns/1ps
module sd_board_tb;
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
    logic        btnc = 1'b0;
    nexys_a7_sd_top #(.PHY_RST_CYCLES (100), .ARP_TIMEOUT (200_000), .FLASH_CYCLES (1000),
                      .SCAN_LOG2 (4), .SEC_CYCLES (1_000_000), .TIMEOUT (400_000)) dut (
        .CLK100MHZ (clk100), .CPU_RESETN (1'b1), .SW (sw), .LED (led),
        .VGA_R (vga_r), .VGA_G (vga_g), .VGA_B (vga_b), .VGA_HS (vga_hs), .VGA_VS (vga_vs),
        .CA (ca), .CB (cb), .CC (cc), .CD (cd), .CE (ce), .CF (cf), .CG (cg), .DP (dp), .AN (an),
        .ETH_REFCLK (refclk), .ETH_RSTN (eth_rstn), .ETH_CRSDV (crs_dv), .ETH_RXD (rxd),
        .ETH_TXEN (tx_en), .ETH_TXD (txd), .ETH_MDC (mdc), .ETH_MDIO (mdio),
        .BTNC (btnc)
    );
    wire eclk = dut.eth_clk;
    int  cyc = 0;
    always @(posedge eclk) cyc <= cyc + 1;

    // +sw2=<hex> +sw2_at=<clock>: the switches change to sw2 at that clock (e.g. a pause ends)
    logic [15:0] sw2;
    int          sw2_at = -1;
    initial if (!($value$plusargs("sw2=%h", sw2) && $value$plusargs("sw2_at=%d", sw2_at))) sw2_at = -1;
    always @(posedge eclk) if (cyc == sw2_at) begin
        sw <= sw2;
        $display("%0d switches -> %04x", cyc, sw2);
    end

    // ---- BTNC ------------------------------------------------------------------------------------
    int btnc_at = -1, btnc_len = 200;
    initial begin void'($value$plusargs("btnc_at=%d", btnc_at)); void'($value$plusargs("btnc_len=%d", btnc_len)); end
    always @(posedge eclk) if (btnc_at >= 0) btnc <= cyc >= btnc_at && cyc < btnc_at + btnc_len;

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
        if (dut.stats.rx_drop != drop_q) $display("DROP %0d eng %0d", dut.now, dut.u_net.u_engine.st);
        drop_q <= dut.stats.rx_drop;
    end

    // ---- the depth camera's results (as stereo/dv/tb/sd_core_tb.sv, with the PC's frame numbers) ----
    import sd_pkg::*;
    int fdsp = 0, fev = 0, fvga = 0;
    bit do_vga = 1'b0;
    initial begin
        string pre;
        if ($value$plusargs("out=%s", pre)) begin
            fdsp = $fopen({pre, ".dsp"}, "w");
            fev  = $fopen({pre, ".ev"}, "w");
            if ($test$plusargs("vga")) begin fvga = $fopen({pre, ".vga"}, "w"); do_vga = 1'b1; end
        end
    end
    int seq_frame [256];
    int buf_frame [3];
    int eng_frame = -1;
    logic [7:0] seq_q = '0;
    logic       wo_q = 1'b0;
    logic [9:0] img [NPIX];
    always @(posedge eclk) if (dut.rst_n && cyc > 16) begin
        seq_q <= dut.u_core.cur_seq;
        wo_q  <= dut.u_core.wr_open;
        if (dut.u_core.cur_seq != seq_q) seq_frame[dut.u_core.cur_seq] = int'(dut.u_udp.last_f);
        if (dut.u_core.f_start) begin
            eng_frame = seq_frame[dut.u_core.u_eng.seq];
            if (fev != 0) begin $fwrite(fev, "S %0d\n", eng_frame); $fflush(fev); end
        end
        if (dut.u_core.f_abort && fev != 0) begin $fwrite(fev, "A %0d\n", eng_frame); $fflush(fev); end
        if (wo_q) begin
            buf_frame[dut.u_core.wr_buf] = eng_frame;
            if (fev != 0) $fwrite(fev, "W %0d %0d\n", eng_frame, dut.u_core.wr_buf);
            for (int i = 0; i < NPIX; i++) img[i] = 10'h200;
        end
        if (dut.u_core.w_we) img[dut.u_core.w_addr] = {1'b0, dut.u_core.w_wd};
        if (dut.u_core.wr_done) begin
            if (fev != 0) begin $fwrite(fev, "D %0d\n", eng_frame); $fflush(fev); end
            if (fdsp != 0) begin
                $fwrite(fdsp, "F %0d %0d %0d %0d %0d %0d\n", eng_frame, dut.u_core.wr_buf, dut.u_core.u_eng.cyc,
                        dut.u_core.u_eng.p1 == P1S[0] ? 0 : dut.u_core.u_eng.p1 == P1S[1] ? 1 :
                        dut.u_core.u_eng.p1 == P1S[2] ? 2 : 3, dut.u_core.u_eng.lr_on, dut.u_core.u_post.med);
                for (int y = 0; y < H; y++) begin
                    for (int x = 0; x < W; x++) $fwrite(fdsp, "%03h", img[y * W + x]);
                    $fwrite(fdsp, "\n");
                end
                $fflush(fdsp);
            end
        end
    end
    // the VGA pins (a frame is captured whole once it starts, while a depth frame is on the screen)
    logic vs_q = 1'b1;
    int   t_fall = -1;
    always @(posedge eclk) begin
        vs_q <= vga_vs;
        if (dut.rst_n && vs_q && !vga_vs) begin
            t_fall = cyc;
            if (do_vga && dut.u_core.u_disp.on) begin
                $fwrite(fvga, "V %0d %0d %0d %0d %0d %0d\n", buf_frame[dut.u_core.ds_buf], dut.u_core.u_disp.view,
                        dut.u_core.u_disp.scale, dut.u_core.u_disp.on, eng_frame, cyc);
                $fflush(fvga);
            end else t_fall = -1;
        end
    end
    always @(posedge eclk) if (do_vga && t_fall >= 0) begin
        automatic int d = cyc - t_fall;
        if (d >= 35 * 1600 && d < (35 + 480) * 1600) begin
            automatic int px = d % 1600;
            if (px < 1280 && px[0] == 1'b1) begin
                $fwrite(fvga, "%h%h%h", vga_r, vga_g, vga_b);
                if (px == 1279) begin $fwrite(fvga, "\n"); $fflush(fvga); end
            end
        end
    end

    // ---- the PC's frames -> the board's pins -------------------------------------------------------
    byte unsigned rbuf [2048];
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
        repeat (48) @(negedge eclk);              // the gap (12 bytes)
    endtask

    initial begin
        string spec;
        int cycles, n;
        if (!$value$plusargs("net=%s", spec)) $fatal(1, "+net=");
        if (!$value$plusargs("cycles=%d", cycles)) cycles = 0;
        if ($value$plusargs("sw=%h", sw)) ;
        if (net_open(spec) != 0) $fatal(1, "can't open %s", spec);
        $display("cable up: %s", spec);
        forever begin
            n = net_recv(rbuf);
            if (n < 0) break;
            if (n >= 14 && n <= 1514) begin
                if (verbose) $display("%0d pc -> board %0d bytes, type %02x%02x", cyc, n, rbuf[12], rbuf[13]);
                send_frame(n);
                n_rx++;
            end else repeat (64) @(posedge eclk);
            if (cycles != 0 && cyc >= cycles) break;
        end
        $display("N %0d %0d %0d", n_rx, n_tx, n_bad);
        $display("CNT frames %0d lost %0d late %0d proc %0d shown %0d abort %0d drop %0d cyc %0d",
                 dut.n_frames, dut.n_rlost, dut.n_rlate, dut.n_proc, dut.n_shown, dut.n_abort, dut.n_drop, cyc);
        if (fdsp != 0) $fclose(fdsp);
        if (fev != 0) $fclose(fev);
        if (fvga != 0) $fclose(fvga);
        $display("STACK rx_ok %0d rx_drop %0d udp_rx %0d udp_tx %0d udp_drop %0d", dut.stats.rx_ok,
                 dut.stats.rx_drop, dut.stats.udp_rx, dut.stats.udp_tx, dut.stats.udp_drop);
        $finish;
    end
endmodule
