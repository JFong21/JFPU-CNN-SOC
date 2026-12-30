// Whole-board testbench: nexys_a7_kv_top (Xilinx primitives and the MIG from dv/tb/xilinx_stubs.sv,
// the MIG being mig_ui_model behind its user interface) with its RMII pins on a cable to a PC
// (tb/net_dpi.c): a Linux TAP device (+net=tap:<name>) or a Python network on a Unix socket
// (+net=unix:<path>, kvs/dv/simnet.py). Frames from the PC get the preamble, SFD and FCS here and
// go onto the pins as dibits; frames on the board's TX pins have their FCS checked and stripped and
// go to the PC.
//   +net=<spec>      the cable (required)
//   +cycles=<n>      stop after n clocks of 50 MHz (default: run until the PC says it's done)
//   +sw=<hex>        the switches
//   +rep=<n>         a UDP datagram from source port 41000 goes onto the pins n times, back to
//                    back (default 200): line-rate bursts the Python side can't make
// Every frame is logged with the board clock count at its first byte after the SFD: "RX <clk>" for
// a frame onto the board's pins, "TX <clk>" for one from them, so the test can measure
// wire-to-wire latency. At the end: "N <frames to the board> <frames from it> <bad FCS>".
`timescale 1ns/1ps
module kv_board_tb #(
    parameter int HB     = 10,
    parameter int PW     = 10,
    parameter int NPAGES = 16,
    parameter int CLK_HZ = 50_000_000
);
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

    wire  [15:0] ddr2_dq;
    wire  [1:0]  ddr2_dqs_p, ddr2_dqs_n;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [12:0] ddr2_addr;
    logic [2:0]  ddr2_ba;
    logic        ddr2_ras_n, ddr2_cas_n, ddr2_we_n;
    logic [0:0]  ddr2_ck_p, ddr2_ck_n, ddr2_cke, ddr2_cs_n, ddr2_odt;
    logic [1:0]  ddr2_dm;
    /* verilator lint_on UNUSEDSIGNAL */
    nexys_a7_kv_top #(.HB (HB), .PW (PW), .NPAGES (NPAGES), .CLK_HZ (CLK_HZ), .PHY_RST_CYCLES (100),
                      .ARP_TIMEOUT (200_000), .FLASH_CYCLES (1000), .SCAN_LOG2 (4)) dut (
        .CLK100MHZ (clk100), .CPU_RESETN (1'b1), .SW (sw), .LED (led),
        .CA (ca), .CB (cb), .CC (cc), .CD (cd), .CE (ce), .CF (cf), .CG (cg), .DP (dp), .AN (an),
        .ETH_REFCLK (refclk), .ETH_RSTN (eth_rstn), .ETH_CRSDV (crs_dv), .ETH_RXD (rxd),
        .ETH_TXEN (tx_en), .ETH_TXD (txd), .ETH_MDC (mdc), .ETH_MDIO (mdio),
        .ddr2_dq, .ddr2_dqs_p, .ddr2_dqs_n, .ddr2_addr, .ddr2_ba, .ddr2_ras_n, .ddr2_cas_n,
        .ddr2_we_n, .ddr2_ck_p, .ddr2_ck_n, .ddr2_cke, .ddr2_cs_n, .ddr2_dm, .ddr2_odt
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
            if (t_first) begin t_stamp = cyc; t_first = 1'b0; end   // the first byte's first dibit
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
        if (dut.nstats.rx_drop != drop_q)
            $display("DROP %0d eng %0d busy %0d", cyc, dut.u_net.u_engine.st, dut.busy);
        drop_q <= dut.nstats.rx_drop;
    end
    int trace_from = -1;
    initial void'($value$plusargs("trace_from=%d", trace_from));
    logic [15:0] tr_q = 0, tr_n;
    assign tr_n = {dut.u_net.u_engine.st, dut.s_tvalid, dut.rx_pend, dut.tx_wire, dut.m_tvalid, crs_dv, dut.u_net.pend, 4'd0};
    always @(posedge eclk) begin
        if (trace_from >= 0 && cyc >= trace_from && cyc < trace_from + 20000 && tr_n != tr_q)
            $display("S %0d eng %0d s_tvalid %0d rx_pend %0d wire %0d m_tvalid %0d crs %0d pend %b cmd_idle %0d", cyc,
                     dut.u_net.u_engine.st, dut.s_tvalid, dut.rx_pend, dut.tx_wire, dut.m_tvalid, crs_dv,
                     dut.u_net.pend, dut.u_kv.cmd_idle);
        tr_q <= tr_n;
    end
    logic ready_q = 1'b0;
    always @(posedge eclk) begin
        if (dut.ready && !ready_q) $display("READY %0d", cyc);
        ready_q <= dut.ready;
    end

    // ---- the PC's frames -> the board's pins -------------------------------------------------------
    byte unsigned rbuf [2048];
    int rep;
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
        $display("RX %0d", cyc);             // the first byte's first dibit is on the pins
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
        if (!$value$plusargs("rep=%d", rep)) rep = 200;
        if (net_open(spec) != 0) $fatal(1, "can't open %s", spec);
        $display("cable up: %s", spec);
        forever begin
            n = net_recv(rbuf);
            if (n < 0) break;
            if (n >= 14 && n <= 1514) begin
                if (verbose) $display("%0d pc -> board %0d bytes, type %02x%02x", cyc, n, rbuf[12], rbuf[13]);
                // a UDP datagram from port 41000 is a burst: sent `rep` times back to back
                for (int k = 0; k < ((n >= 42 && rbuf[12] == 8'h08 && rbuf[13] == 8'h00 && rbuf[23] == 8'd17 &&
                                      {rbuf[34], rbuf[35]} == 16'd41000) ? rep : 1); k++) begin
                    send_frame(n);
                    n_rx++;
                end
            end else repeat (64) @(posedge eclk);
            if (cycles != 0 && cyc >= cycles) break;
        end
        $display("N %0d %0d %0d", n_rx, n_tx, n_bad);
        $display("STACK rx_ok %0d rx_drop %0d udp_rx %0d udp_tx %0d udp_drop %0d", dut.nstats.rx_ok,
                 dut.nstats.rx_drop, dut.nstats.udp_rx, dut.nstats.udp_tx, dut.nstats.udp_drop);
        $display("KV requests %0d sent %0d dropped %0d", dut.n_req, dut.n_sent, dut.st[kv_pkg::C_RX_DROPPED]);
        $finish;
    end
endmodule
