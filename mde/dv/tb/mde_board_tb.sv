// Whole-board testbench: nexys_a7_mde_top (Xilinx primitives from netstack/dv/xilinx_stubs.sv)
// with its RMII pins on a cable to a PC (tb/net_dpi.c): a Linux TAP device (+net=tap:<name>) or a
// Python network on a Unix socket (+net=unix:<path>: the exchange and the PC, mde/dv/simnet.py). Frames from the PC get the preamble, SFD and FCS
// here and go onto the pins as dibits; frames on the board's TX pins have their FCS checked and
// stripped and go to the PC.
//   +net=<spec>      the cable (required)
//   +cycles=<n>      stop after n clocks of 50 MHz (default: run until the PC says it's done)
//   +sw=<hex>        the switches
// Every frame is logged with the board's own clock counter (the one its timestamps use) at its
// first byte after the SFD: "RX <now>" for a frame onto the board's pins, "TX <now>" for one
// from them, so the test measures wire-to-wire latency the way the hardware does.
// At the end: "N <frames to the board> <frames from it> <bad FCS>".
`timescale 1ns/1ps
module mde_board_tb;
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

    nexys_a7_mde_top #(.PHY_RST_CYCLES (100), .ARP_TIMEOUT (200_000), .FLASH_CYCLES (1000),
                       .SCAN_LOG2 (4), .REQ_WAIT (20_000)) dut (
        .CLK100MHZ (clk100), .CPU_RESETN (1'b1), .SW (sw), .LED (led),
        .CA (ca), .CB (cb), .CC (cc), .CD (cd), .CE (ce), .CF (cf), .CG (cg), .DP (dp), .AN (an),
        .ETH_REFCLK (refclk), .ETH_RSTN (eth_rstn), .ETH_CRSDV (crs_dv), .ETH_RXD (rxd),
        .ETH_TXEN (tx_en), .ETH_TXD (txd), .ETH_MDC (mdc), .ETH_MDIO (mdio)
    );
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

    // a frame the stack had no room for: what everything was doing
    logic [15:0] drop_q = 0;
    always @(posedge eclk) begin
        if (dut.stats.rx_drop != drop_q)
            $display("DROP %0d eng %0d md_rx %0d book %0d out %0d dirty %0d", dut.now,
                     dut.u_net.u_engine.st, dut.u_md.u_rx.st, dut.u_md.u_book.st, dut.u_md.tst, dut.u_md.dirty);
        drop_q <= dut.stats.rx_drop;
    end

    // +trace: every change of what the stack and the engine are doing
    bit trace_on = 1'b0;
    initial trace_on = $test$plusargs("trace");
    logic [15:0] tr_q = 0, tr_n;
    assign tr_n = {dut.u_net.u_engine.st, dut.u_md.u_rx.st, 2'(dut.u_md.tst), dut.u_net.pend, 4'd0};
    always @(posedge eclk) begin
        if (trace_on && tr_n != tr_q)
            $display("S %0d eng %0d rx %0d out %0d pend %b crs %b", dut.now, dut.u_net.u_engine.st,
                     dut.u_md.u_rx.st, dut.u_md.tst, dut.u_net.pend, crs_dv);
        tr_q <= tr_n;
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
        $display("STACK rx_ok %0d rx_drop %0d udp_rx %0d udp_tx %0d udp_drop %0d", dut.stats.rx_ok,
                 dut.stats.rx_drop, dut.stats.udp_rx, dut.stats.udp_tx, dut.stats.udp_drop);
        $finish;
    end
endmodule
