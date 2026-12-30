// Whole-board testbench: nexys_a7_vs_top (Xilinx primitives from netstack/dv/xilinx_stubs.sv) with its
// RMII pins on a cable to a PC (mde/dv/tb/net_dpi.c): a Linux TAP device (+net=tap:<name>) or a
// Python PC on a Unix socket (+net=unix:<path>: wifi/dv/wfnet.py). Frames from the PC get the
// preamble, SFD and FCS here and go onto the pins as dibits; frames on the board's TX pins have
// their FCS checked and stripped and go to the PC.
//   +net=<spec>      the cable (required)
//   +cycles=<n>      stop after n clocks of 50 MHz (default: run until the PC says it's done)
//   +sw=<hex>        the switches (+sw2=<hex> +sw2_at=<clock>: they change then)
//   +cam=<hex> +cam_frames=<n>   an OV7670 on the camera pins sending these RGB565 frames
//                    (240 x 320 words each) once the board has set it up, as stab/dv/tb/vs_cam_tb.sv
//   +btn_at=<clock>  BTNU pressed then (the source toggles to the camera)
//   +out=<prefix>    <prefix>.me: the estimator's results per frame, as stab/dv/tb/vs_core_tb.sv,
//                    with the PC's frame numbers; +vga: <prefix>.vga, the VGA pins
`timescale 1ns/1ps
module vs_board_tb;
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
    logic        btnu = 1'b0;
    logic        cam_pclk = 1'b0, cam_href = 1'b0, cam_vsync = 1'b0;
    logic [7:0]  cam_d = '0;
    logic        cam_xclk, cam_sioc, cam_reset, cam_pwdn;
    wire         cam_siod;
    pullup (cam_siod);
    nexys_a7_vs_top #(.PHY_RST_CYCLES (100), .ARP_TIMEOUT (200_000), .FLASH_CYCLES (1000),
                      .SCAN_LOG2 (4), .CAM_STEP (4), .CAM_WAIT (2000), .BTN_LOG2 (4)) dut (
        .CLK100MHZ (clk100), .CPU_RESETN (1'b1), .SW (sw), .LED (led),
        .VGA_R (vga_r), .VGA_G (vga_g), .VGA_B (vga_b), .VGA_HS (vga_hs), .VGA_VS (vga_vs),
        .CA (ca), .CB (cb), .CC (cc), .CD (cd), .CE (ce), .CF (cf), .CG (cg), .DP (dp), .AN (an),
        .ETH_REFCLK (refclk), .ETH_RSTN (eth_rstn), .ETH_CRSDV (crs_dv), .ETH_RXD (rxd),
        .ETH_TXEN (tx_en), .ETH_TXD (txd), .ETH_MDC (mdc), .ETH_MDIO (mdio), .BTNU (btnu),
        .CAM_D (cam_d), .CAM_PCLK (cam_pclk), .CAM_HREF (cam_href), .CAM_VSYNC (cam_vsync),
        .CAM_XCLK (cam_xclk), .CAM_SIOC (cam_sioc), .CAM_SIOD (cam_siod), .CAM_RESET (cam_reset),
        .CAM_PWDN (cam_pwdn)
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

    // ---- BTNU and the camera -----------------------------------------------------------------------
    int btn_at = -1;
    initial void'($value$plusargs("btn_at=%d", btn_at));
    always @(posedge eclk) if (btn_at >= 0) btnu <= cyc >= btn_at && cyc < btn_at + 200;

    int cam_n = 0;
    logic [15:0] cam_mem [8 * 76800];
    initial begin
        string f;
        if ($value$plusargs("cam=%s", f)) begin
            void'($value$plusargs("cam_frames=%d", cam_n));
            $readmemh(f, cam_mem);
        end
    end
    int pdiv = 0, px_b = 0, ln = -1, blank = 0, cam_fr = 0;
    logic [15:0] cpx;
    always @(posedge eclk) if (cam_n > 0 && dut.cam_done && cam_fr < cam_n) begin
        pdiv <= (pdiv == 7) ? 0 : pdiv + 1;
        if (pdiv == 0) cam_pclk <= 1'b1;
        if (pdiv == 4) begin
            cam_pclk <= 1'b0;
            if (ln < 0) begin
                blank <= blank + 1;
                cam_vsync <= blank < 64;
                if (blank == 128) begin ln <= 0; px_b <= 0; blank <= 0; end
            end else if (px_b < 640) begin
                cpx = cam_mem[cam_fr * 76800 + ln * 320 + px_b / 2];
                cam_href <= 1'b1;
                cam_d <= (px_b % 2 == 0) ? cpx[15:8] : cpx[7:0];
                px_b <= px_b + 1;
            end else begin
                cam_href <= 1'b0;
                px_b <= px_b + 1;
                if (px_b == 640 + 16) begin
                    px_b <= 0;
                    if (ln == 239) begin ln <= -1; blank <= 0; cam_fr <= cam_fr + 1; end else ln <= ln + 1;
                end
            end
        end
    end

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

    // ---- the stabilizer's results (as stab/dv/tb/vs_core_tb.sv, with the PC's frame numbers) ---------
    import vs_pkg::*;
    int fme = 0, fvga = 0;
    bit do_vga = 1'b0;
    initial begin
        string pre;
        if ($value$plusargs("out=%s", pre)) begin
            fme = $fopen({pre, ".me"}, "w");
            if ($test$plusargs("vga")) begin fvga = $fopen({pre, ".vga"}, "wb"); do_vga = 1'b1; end
        end
    end
    int buf_frame [NBUF];
    int me_frame = -1, me_bufi = -1;
    always @(posedge eclk) if (dut.rst_n && cyc > 16) begin
        if (dut.u_core.u_ctl.wr_open && dut.u_core.u_ctl.wr_grant) begin
            automatic int fno = dut.use_cam ? cam_fr : int'(dut.u_udp.last_f);   // the camera's: the frame on its pins
            buf_frame[dut.u_core.u_ctl.gbuf] <= fno;
            if (fme != 0) $fwrite(fme, "W %0d %0d\n", fno, dut.u_core.u_ctl.gbuf);
        end
        if (dut.u_core.u_ctl.me_start) begin me_frame <= buf_frame[dut.u_core.me_buf]; me_bufi <= int'(dut.u_core.me_buf); end
        if (dut.u_core.u_me.me_done && fme != 0) begin
            $fwrite(fme, "F %0d %0d ok %0d match %0d inl %0d feat %0d cycles %0d news %0d buf %0d\n", dut.u_core.n_proc + 1,
                    me_frame, dut.u_core.u_me.fit_ok, dut.u_core.u_me.n_match, dut.u_core.u_me.n_inl,
                    dut.u_core.u_me.n_feat, dut.u_core.u_me.cycles, dut.u_core.u_me.news, me_bufi);
            $fwrite(fme, "M %0d %0d %0d %0d\n", dut.u_core.u_me.motion.tx, dut.u_core.u_me.motion.ty,
                    dut.u_core.u_me.motion.r, dut.u_core.u_me.motion.z);
            $fwrite(fme, "C %0d %0d %0d %0d\n", dut.u_core.u_me.corr.tx, dut.u_core.u_me.corr.ty,
                    dut.u_core.u_me.corr.r, dut.u_core.u_me.corr.z);
            for (int k = 0; k < NF; k++)
                if (dut.u_core.u_me.fl_v[k]) $fwrite(fme, "P %0d %0d %0d\n", k, dut.u_core.u_me.fl_x[k], dut.u_core.u_me.fl_y[k]);
            for (int k = 0; k < 48; k++)
                if (k < int'(dut.u_core.u_me.n_match))
                    $fwrite(fme, "Q %0d %0d %0d %0d\n", $signed(dut.u_core.u_me.ml_px[k]), $signed(dut.u_core.u_me.ml_py[k]),
                            $signed(dut.u_core.u_me.ml_qx[k]), $signed(dut.u_core.u_me.ml_qy[k]));
            $fwrite(fme, "E\n");
            $fflush(fme);
        end
    end
    // the VGA pins, as in vs_core_tb (a frame is captured whole once it starts)
    logic vs_q = 1'b1;
    int   t_fall = -1;
    always @(posedge eclk) begin
        vs_q <= vga_vs;
        if (dut.rst_n && vs_q && !vga_vs) begin
            t_fall = cyc;
            if (do_vga && dut.u_core.u_disp.on)
                $fwrite(fvga, "V %0d %0d %0d %0d %0d %0d %0d %0d %0d\n", dut.u_core.shown_id, dut.u_core.u_disp.lay,
                        dut.u_core.zoom, dut.u_core.bypass, dut.u_core.u_disp.a00, dut.u_core.u_disp.a10,
                        dut.u_core.u_disp.ttx, dut.u_core.u_disp.tty, cyc);
            else t_fall = -1;
        end
    end
    always @(posedge eclk) if (do_vga && t_fall >= 0) begin
        automatic int d = cyc - t_fall;
        if (d >= 35 * 1600 && d < (35 + 480) * 1600) begin
            automatic int px = d % 1600;
            if (px < 1280 && px[0] == 1'b1) $fwrite(fvga, "%c%c", {vga_g, vga_r}, {4'd0, vga_b});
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
        $display("CNT frames %0d dropped %0d lost %0d proc %0d shown %0d skip %0d nofit %0d cyc %0d",
                 dut.n_frames, dut.n_fdrop, dut.n_plost, dut.n_proc, dut.n_shown, dut.n_skip, dut.n_nofit, cyc);
        if (fme != 0) $fclose(fme);
        if (fvga != 0) $fclose(fvga);
        $display("STACK rx_ok %0d rx_drop %0d udp_rx %0d udp_tx %0d udp_drop %0d", dut.stats.rx_ok,
                 dut.stats.rx_drop, dut.stats.udp_rx, dut.stats.udp_tx, dut.stats.udp_drop);
        $finish;
    end
endmodule
