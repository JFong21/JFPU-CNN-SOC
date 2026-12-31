// Whole-board testbench: nexys_a7_gx_top (Xilinx primitives from netstack/dv/xilinx_stubs.sv) with
// its RMII pins on a cable to a PC (mde/dv/tb/net_dpi.c): a Python PC on a Unix socket
// (+net=unix:<path>, gx/dv/test_board.py) or a Linux TAP device (+net=tap:<name>). Frames from the PC
// get the preamble, SFD and FCS here and go onto the pins as dibits; frames on the board's TX pins
// have their FCS checked and stripped and go to the PC.
// Frames of EtherType 0x88B5 from the PC are for this testbench, not the board:
//   'K' bytes...       send the bytes on the keyboard pins (PS/2 frames, 300-clock half periods)
//   'F' name           grab the next whole VGA frame off the pins into a PPM file <name>; answered
//                      with an 0x88B5 frame 'F' when it is written
// both answered with 'k' / 'F' frames when done.
//   +net=<spec>  the cable (required)    +sw=<hex>  the switches
`timescale 1ns/1ps
module gx_board_tb;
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
    logic [3:0]  vr, vg, vb;
    logic        hs, vs;
    logic        kclk = 1'b1, kdat = 1'b1;
    nexys_a7_gx_top #(.PHY_RST_CYCLES (100), .ARP_TIMEOUT (200_000), .FLASH_CYCLES (1000), .SEG_REF (6),
                      .SEC_CYCLES (2_000_000), .P (`P)) dut (
        .CLK100MHZ (clk100), .CPU_RESETN (1'b1), .SW (sw), .LED (led),
        .CA (ca), .CB (cb), .CC (cc), .CD (cd), .CE (ce), .CF (cf), .CG (cg), .DP (dp), .AN (an),
        .VGA_R (vr), .VGA_G (vg), .VGA_B (vb), .VGA_HS (hs), .VGA_VS (vs),
        .PS2_CLK (kclk), .PS2_DATA (kdat),
        .ETH_REFCLK (refclk), .ETH_RSTN (eth_rstn), .ETH_CRSDV (crs_dv), .ETH_RXD (rxd),
        .ETH_TXEN (tx_en), .ETH_TXD (txd), .ETH_MDC (mdc), .ETH_MDIO (mdio)
    );
    wire eclk = dut.eth_clk;
    wire clk  = dut.clk;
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
    byte unsigned tbuf [2048];
    int          tn = 0, tdib = 0, n_tx = 0, n_bad = 0, n_rx = 0;
    logic [7:0]  tcur;
    logic        tx_d = 1'b0, in_frame = 1'b0;
    always @(posedge eclk) begin
        tx_d <= tx_en;
        if (tx_en) begin
            tcur = {txd, tcur[7:2]};
            tdib = tdib + 1;
            if (tdib == 4) begin
                tdib = 0;
                if (!in_frame) begin
                    if (tcur == 8'hD5) in_frame = 1'b1;
                end
                else begin tbuf[tn] = tcur; tn = tn + 1; end
            end
        end else if (tx_d) begin
            if (in_frame && tn >= 18) begin
                if (crc32(tbuf, tn - 4) == {tbuf[tn-1], tbuf[tn-2], tbuf[tn-3], tbuf[tn-4]}) begin
                    net_send(tbuf, tn - 4);
                    n_tx++;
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
        if (dut.erst_n && dut.stats.rx_drop != drop_q) $display("DROP %0d", cyc);
        drop_q <= dut.stats.rx_drop;
    end

    // ---- side frames back to the PC ---------------------------------------------------------------
    byte unsigned sbuf [2048];
    task automatic side_reply(input byte unsigned k);
        for (int i = 0; i < 6; i++) sbuf[i] = 8'h02;           // (the PC takes any destination)
        for (int i = 6; i < 12; i++) sbuf[i] = 8'h0E;
        sbuf[12] = 8'h88; sbuf[13] = 8'hB5; sbuf[14] = k;
        for (int i = 15; i < 60; i++) sbuf[i] = 8'h00;
        net_send(sbuf, 60);
    endtask

    // ---- PS/2 keyboard -----------------------------------------------------------------------------
    byte unsigned kq [$];
    task automatic ps2_byte(input logic [7:0] b);
        logic [10:0] fr;
        fr = {1'b1, ~^b, b, 1'b0};
        for (int i = 0; i < 11; i++) begin
            kdat = fr[i];
            repeat (150) @(posedge clk);
            kclk = 1'b0;
            repeat (300) @(posedge clk);
            kclk = 1'b1;
            repeat (150) @(posedge clk);
        end
        kdat = 1'b1;
        repeat (1000) @(posedge clk);
    endtask
    initial forever begin
        @(posedge clk);
        if (kq.size() != 0) begin
            while (kq.size() != 0) begin
                automatic byte unsigned b = kq.pop_front();
                if (b == 8'hFF) side_reply("k");                 // (marks the end of a 'K' frame's bytes)
                else ps2_byte(b);
            end
        end
    end

    // ---- VGA capture: from the end of a vsync pulse, 33 lines of back porch then 480 lines; each
    // line's pixels start 48 pixels after its hsync pulse ends (a pixel every 4 clocks)
    string cap_q [$];
    task automatic capture(input string file);
        integer fp, lines;
        @(posedge vs);
        fp = $fopen(file, "wb");
        $fwrite(fp, "P6\n640 480\n255\n");
        lines = 0;
        for (int l = 0; l < 33 + 480; l++) begin
            @(posedge hs);
            repeat (48 * 4 + 2) @(posedge clk);
            if (l >= 33 - 1 && lines < 480) begin
                for (int x = 0; x < 640; x++) begin
                    $fwrite(fp, "%c%c%c", {vr, vr}, {vg, vg}, {vb, vb});
                    repeat (4) @(posedge clk);
                end
                lines++;
            end
        end
        $fclose(fp);
    endtask
    initial forever begin
        @(posedge clk);
        if (cap_q.size() != 0) begin
            automatic string f = cap_q.pop_front();
            capture(f);
            side_reply("F");
        end
    end

    // ---- the PC's frames -> the board's pins -------------------------------------------------------
    byte unsigned rbuf [2048];
    task automatic send_frame(input int n);
        logic [31:0] c;
        int m;
        m = n < 60 ? 60 : n;
        for (int i = n; i < m; i++) rbuf[i] = 8'h00;
        c = crc32(rbuf, m);
        {rbuf[m+3], rbuf[m+2], rbuf[m+1], rbuf[m]} = c;
        @(negedge eclk);
        crs_dv = 1'b1;
        for (int i = 0; i < 7; i++) for (int k = 0; k < 4; k++) begin rxd = 2'b01; @(negedge eclk); end
        for (int k = 0; k < 4; k++) begin rxd = (k == 3) ? 2'b11 : 2'b01; @(negedge eclk); end
        for (int i = 0; i < m + 4; i++) for (int k = 0; k < 4; k++) begin
            rxd = rbuf[i][2*k +: 2]; @(negedge eclk);
        end
        crs_dv = 1'b0; rxd = 2'b00;
        repeat (48) @(negedge eclk);
    endtask

    initial begin
        string spec;
        int n;
        if (!$value$plusargs("net=%s", spec)) $fatal(1, "+net=");
        if ($value$plusargs("sw=%h", sw)) ;
        if (net_open(spec) != 0) $fatal(1, "can't open %s", spec);
        $display("cable up: %s", spec);
        forever begin
            n = net_recv(rbuf);
            if (n < 0) break;
            if (n >= 15 && rbuf[12] == 8'h88 && rbuf[13] == 8'hB5) begin
                if (rbuf[14] == "K") begin
                    for (int i = 15; i < n; i++) kq.push_back(rbuf[i]);
                    kq.push_back(8'hFF);
                end else if (rbuf[14] == "F") begin
                    automatic string f = "";
                    for (int i = 15; i < n && rbuf[i] != 0; i++) f = {f, string'(rbuf[i])};
                    cap_q.push_back(f);
                end
            end else if (n >= 14 && n <= 1514) begin
                send_frame(n);
                n_rx++;
            end else repeat (64) @(posedge eclk);
        end
        $display("N %0d %0d %0d", n_rx, n_tx, n_bad);
        $display("STACK rx_ok %0d rx_drop %0d udp_rx %0d udp_tx %0d udp_drop %0d", dut.stats.rx_ok,
                 dut.stats.rx_drop, dut.stats.udp_rx, dut.stats.udp_tx, dut.stats.udp_drop);
        $finish;
    end
endmodule
