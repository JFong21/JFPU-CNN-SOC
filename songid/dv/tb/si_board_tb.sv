// Whole-board testbench: nexys_a7_si_top (Xilinx primitives from netstack/dv/xilinx_stubs.sv) with its
// RMII pins on a cable to a PC (mde/dv/tb/net_dpi.c): a Python PC on a Unix socket
// (+net=unix:<path>: wifi/dv/wfnet.py). Frames from the PC get the preamble, SFD and FCS here and go
// onto the pins as dibits; frames on the board's TX pins have their FCS checked and stripped and go to
// the PC. The microphone pin reads 0 (its data line idles low).
//   +net=<spec>      the cable (required)
//   +sw=<hex>        the switches (+sw2=<hex> +sw2_at=<clock>: they change then)
`timescale 1ns/1ps
module si_board_tb;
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
    logic        m_clk, m_lrsel;

    nexys_a7_si_top #(.PHY_RST_CYCLES (100), .ARP_TIMEOUT (200_000), .FLASH_CYCLES (1000),
                      .SCAN_LOG2 (4)) dut (
        .CLK100MHZ (clk100), .CPU_RESETN (1'b1), .SW (sw), .LED (led),
        .VGA_R (vga_r), .VGA_G (vga_g), .VGA_B (vga_b), .VGA_HS (vga_hs), .VGA_VS (vga_vs),
        .CA (ca), .CB (cb), .CC (cc), .CD (cd), .CE (ce), .CF (cf), .CG (cg), .DP (dp), .AN (an),
        .ETH_REFCLK (refclk), .ETH_RSTN (eth_rstn), .ETH_CRSDV (crs_dv), .ETH_RXD (rxd),
        .ETH_TXEN (tx_en), .ETH_TXD (txd), .ETH_MDC (mdc), .ETH_MDIO (mdio),
        .M_CLK (m_clk), .M_DATA (1'b0), .M_LRSEL (m_lrsel)
    );
    wire eclk = dut.eth_clk;
    int  cyc = 0;
    always @(posedge eclk) cyc <= cyc + 1;

    logic [15:0] sw2;
    int          sw2_at = -1;
    initial if (!($value$plusargs("sw2=%h", sw2) && $value$plusargs("sw2_at=%d", sw2_at))) sw2_at = -1;
    always @(posedge eclk) if (cyc == sw2_at) begin
        sw <= sw2;
        $display("%0d switches -> %04x", cyc, sw2);
    end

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
            tcur = {txd, tcur[7:2]};             // LSB first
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

    logic [15:0] drop_q = 0;
    always @(posedge eclk) begin
        if (dut.stats.rx_drop != drop_q) $display("DROP %0d", cyc);
        drop_q <= dut.stats.rx_drop;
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
            if (n >= 14 && n <= 1514) begin
                send_frame(n);
                n_rx++;
            end else repeat (64) @(posedge eclk);
        end
        $display("N %0d %0d %0d", n_rx, n_tx, n_bad);
        $display("STACK rx_ok %0d rx_drop %0d udp_rx %0d udp_tx %0d udp_drop %0d cyc %0d", dut.stats.rx_ok,
                 dut.stats.rx_drop, dut.stats.udp_rx, dut.stats.udp_tx, dut.stats.udp_drop, cyc);
        $finish;
    end
endmodule
