// Block bench for the logic analyzer (la.sv) with two unrelated clocks. The PC's side of the
// UART is a TCP socket (la_sock.c) that la/host/la.py's SimTransport talks to; la/dv/test_la.py
// runs it. A small "design" (an echo UART, optionally chattering) shares the UART (SHARE=1).
//
//   +port=FILE     where the socket's port number goes          +log=FILE  truth log (below)
//   +en=N          sample qualifier high N/256 of clocks (256: always)
//   +chg=N         each probe group changes with probability N/256 a sample (slow groups)
//   +chatter=US    the design sends "abc" every US microseconds (0: only echoes)
//   +seed=N
// Truth log, one line per capture-clock event, sampled at the falling edge (the values la_core's
// state machine uses at the next rising edge):
//   A                      an arm reached the capture side
//   S v f h x <s2 hex>     while capturing: a stage-2 sample (v), force (f) / halt (h) events, the
//                          external trigger bit (x), and the sample
// Prints "DSG_RX n" (bytes the design received) and "DSG_BAD n" (frames it dropped) at the end.
`timescale 1ps/1ps
module la_tb #(
    parameter int W = 24, TSW = 6, AW = 6, SHARE = 1, DIV = 16,
    parameter int CS_PS = 7300,          // capture clock period
    parameter int CH_PS = 10000,         // link clock period
    parameter int TO    = 200_000        // link clocks: the analyzer's command timeout and longest release wait
);
    import "DPI-C" function int la_sock_open(input string port_file);
    import "DPI-C" function int la_sock_getc();
    import "DPI-C" function void la_sock_putc(input int b);

    logic clk_s = 1'b0, clk_h = 1'b0, rst_n = 1'b0;
    always #(CS_PS / 2) clk_s = !clk_s;
    always #(CH_PS / 2) clk_h = !clk_h;

    int en_n = 256, chg_n = 16, chatter = 0, seed = 1;
    logic [W-1:0] probe = '0;
    logic         en = 1'b1, trig_in = 1'b0;
    logic         pin_rxd = 1'b1, pin_txd, dsg_rxd, dsg_txd, owner, trig_o, armed, trged;

    la #(.W (W), .TSW (TSW), .AW (AW), .DIV (DIV), .SHARE (SHARE), .TO (TO),
         .META ("clk=137000000 sig=cnt:8,slow:8,rnd:4")) dut (
        .rst_n, .clk_s, .probe, .en, .trig_in, .trig_o, .armed, .trged, .clk_h, .pin_rxd, .pin_txd,
        .dsg_rxd, .dsg_txd, .own_sw (1'b0), .owner);

    // ---------------------------------------------------------------- probe stimulus
    // [7:0] counts samples (exact values recur), [15:8] changes rarely (compression), the rest
    // random with the same rarity; en random; the external trigger a rare pulse.
    always @(posedge clk_s) if (rst_n) begin
        en <= ($urandom % 256) < en_n;
        trig_in <= ($urandom % 4096) == 0;
        if (($urandom % 256) < chg_n) probe[7:0] <= probe[7:0] + 8'd1;
        if (($urandom % 256) < chg_n / 4 + 1) probe[15:8] <= probe[15:8] ^ (8'd1 << ($urandom % 8));
        for (int i = 16; i < W; i++) if (($urandom % 256) < chg_n / 2) probe[i] <= !probe[i];
    end

    // ---------------------------------------------------------------- truth log
    int flog = 0;
    always @(negedge clk_s) if (flog != 0 && rst_n) begin
        if (dut.u_core.arm_ev) $fwrite(flog, "A\n");
        else if ((dut.u_core.st == 2'd1 || dut.u_core.st == 2'd2) &&
                 (dut.u_core.v2 || dut.u_core.force_ev || dut.u_core.halt_ev))
            $fwrite(flog, "S %0d %0d %0d %0d %h\n", dut.u_core.v2, dut.u_core.force_ev,
                    dut.u_core.halt_ev, dut.u_core.x2, dut.u_core.s2);
    end

    // ---------------------------------------------------------------- the design: echo + chatter
    logic       d_rx_v, d_tx_v, d_tx_busy;
    logic [7:0] d_rx_d, d_tx_d;
    int         d_rx_n = 0, d_bad = 0;
    la_uart #(.DIV (DIV)) u_dsg (
        .clk (clk_h), .rst_n, .rxd (dsg_rxd), .rx_v (d_rx_v), .rx_d (d_rx_d), .tx_v (d_tx_v),
        .tx_d (d_tx_d), .tx_busy (d_tx_busy), .txd (dsg_txd));
    logic [7:0] eq [$];
    longint     next_chat = 0;
    always @(posedge clk_h) begin
        d_tx_v <= 1'b0;
        if (d_rx_v) begin eq.push_back(d_rx_d); d_rx_n++; end
        if (u_dsg.rbusy && u_dsg.rc == 0 && u_dsg.rn == 4'd9 && !(u_dsg.rs[1] && !u_dsg.rsh[0]))
            d_bad++;
        if (chatter != 0 && $time >= next_chat) begin
            eq.push_back("a"); eq.push_back("b"); eq.push_back("c");
            next_chat = $time + longint'(chatter) * 1_000_000;
        end
        if (!d_tx_busy && !d_tx_v && eq.size() != 0) begin d_tx_v <= 1'b1; d_tx_d <= eq.pop_front(); end
    end

    // ---------------------------------------------------------------- the PC's UART over TCP
    localparam longint BIT = longint'(DIV) * CH_PS;
    task automatic send_byte(input logic [7:0] b);
        pin_rxd = 1'b0; #(BIT);
        for (int i = 0; i < 8; i++) begin pin_rxd = b[i]; #(BIT); end
        pin_rxd = 1'b1; #(BIT);
    endtask
    initial begin : pc_tx
        string pf;
        int c, idle;
        if (!$value$plusargs("port=%s", pf)) pf = "la_port.txt";
        void'($value$plusargs("en=%d", en_n));
        void'($value$plusargs("chg=%d", chg_n));
        void'($value$plusargs("chatter=%d", chatter));
        if ($value$plusargs("seed=%d", seed)) void'($urandom(seed));
        begin
            string lf;
            if ($value$plusargs("log=%s", lf)) flog = $fopen(lf, "w");
        end
        if (la_sock_open(pf) < 0) $fatal(1, "socket");
        #(CH_PS * 10) rst_n = 1'b1;
        idle = 0;
        forever begin
            c = la_sock_getc();
            if (c == -2) begin
                #(BIT * 40);
                $display("DSG_RX %0d", d_rx_n);
                $display("DSG_BAD %0d", d_bad);
                if (flog != 0) $fclose(flog);
                $finish;
            end else if (c == 256) begin
                pin_rxd = 1'b0; #(BIT * 25); pin_rxd = 1'b1; #(BIT * 16);   // past the link's quiet time
            end else if (c >= 0) send_byte(8'(c));
            else #(BIT);
        end
    end
    initial begin : pc_rx
        logic [7:0] d;
        forever begin
            @(negedge pin_txd);
            #(BIT / 2);
            if (pin_txd == 1'b0) begin
                for (int i = 0; i < 8; i++) begin #(BIT); d[i] = pin_txd; end
                #(BIT);
                if (pin_txd == 1'b1) la_sock_putc(int'(d));
                else la_sock_putc(int'(d));    // framing error: pass it on, the PC sees garbage
            end
        end
    end
endmodule
