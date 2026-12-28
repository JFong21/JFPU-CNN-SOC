// The handheld console's board top built with the logic analyzer (nexys_a7_gb_top LA=1), at the
// real 100 MHz clock, the demo cartridge preloaded. The PC's end of the USB-UART is a TCP socket
// (la_sock.c) that la/host/la.py and the console's own loader protocol both use, one after the
// other, as on the board. la/dv/test_la.py::test_gb_console runs it.
//
//   +port=FILE   the socket's port number goes here
//   +log=FILE    truth log, written at the falling edge of every clock with ce high (a sample
//                tick of the analyzer), from the console's own signals, not the analyzer's wires:
//                  T cpu_addr cpu_din cpu_fetch mce pix_y pix_x pix_we frame lcd_on locked joy
//                    ser_v rom_own aud   (hex)
//                and "A" when an arm reaches the capture side (after that clock's T line).
`timescale 1ns/1ps
module gb_la_tb #(parameter int LA_AW = 12);
    import "DPI-C" function int la_sock_open(input string port_file);
    import "DPI-C" function int la_sock_getc();
    import "DPI-C" function void la_sock_putc(input int b);

    logic clk = 1'b0;
    always #5 clk = !clk;

    logic        rstn = 1'b0, urx = 1'b1;
    wire         utx, aud;
    pullup (aud);
    wire  [15:0] led;
    wire  [3:0]  r, g, b;
    wire         hs, vs, aud_sd, ca, cb, cc, cd, ce_, cf, cg, dp;
    wire  [7:0]  an;

    nexys_a7_gb_top #(.ROM_INIT ("catcher.hex"), .LA (1), .LA_AW (LA_AW)) dut (
        .CLK100MHZ (clk), .CPU_RESETN (rstn), .SW (16'h0004), .BTNC (1'b0), .BTNU (1'b0),
        .BTND (1'b0), .BTNL (1'b0), .BTNR (1'b0), .LED (led), .PS2_CLK (1'b1),
        .PS2_DATA (1'b1), .UART_TXD_IN (urx), .UART_RXD_OUT (utx), .AUD_PWM (aud),
        .AUD_SD (aud_sd), .CA (ca), .CB (cb), .CC (cc), .CD (cd), .CE (ce_), .CF (cf), .CG (cg),
        .DP (dp), .AN (an), .VGA_R (r), .VGA_G (g), .VGA_B (b), .VGA_HS (hs), .VGA_VS (vs));

    int flog = 0;
    always @(negedge clk) if (flog != 0) begin
        if (dut.ce)
            $fwrite(flog, "T %h %h %h %h %h %h %h %h %h %h %h %h %h %h\n",
                    dut.u_gb.cpu_addr, dut.u_gb.cpu_din, dut.u_gb.cpu_fetch, dut.u_gb.mce_o,
                    dut.u_gb.pix_y, dut.u_gb.pix_x, dut.u_gb.pix_we, dut.u_gb.frame, dut.u_gb.lcd_on,
                    dut.u_gb.cpu_locked, dut.u_gb.joy, dut.u_gb.ser_v, dut.u_ld.rom_own,
                    dut.u_gb.aud_mono[10:3]);
        if (dut.g_la.u_la.u_core.arm_ev) $fwrite(flog, "A\n");
    end

    localparam int BIT = 1000;              // 1 Mbaud
    task automatic send_byte(input logic [7:0] d);
        urx = 1'b0; #(BIT);
        for (int i = 0; i < 8; i++) begin urx = d[i]; #(BIT); end
        urx = 1'b1; #(BIT);
    endtask
    initial begin : pc_tx
        string pf, lf;
        int c;
        if (!$value$plusargs("port=%s", pf)) pf = "la_port.txt";
        if ($value$plusargs("log=%s", lf)) flog = $fopen(lf, "w");
        if (la_sock_open(pf) < 0) $fatal(1, "socket");
        #100 rstn = 1'b1;
        forever begin
            c = la_sock_getc();
            if (c == -2) begin
                #(BIT * 20);
                $display("LED %h", led);
                if (flog != 0) $fclose(flog);
                $finish;
            end else if (c == 256) begin
                urx = 1'b0; #(BIT * 25); urx = 1'b1; #(BIT * 16);
            end else if (c >= 0) send_byte(8'(c));
            else #(BIT);
        end
    end
    initial begin : pc_rx
        logic [7:0] d;
        forever begin
            @(negedge utx);
            #(BIT / 2);
            if (utx == 1'b0) begin
                for (int i = 0; i < 8; i++) begin #(BIT); d[i] = utx; end
                #(BIT);
                la_sock_putc(int'(d));
            end
        end
    end
endmodule
