// Board-level bench for nexys_a7_gb_top at the real 100 MHz clock: VGA frames, USB keyboard
// (PS/2 frames like the board's USB host chip sends), cartridge load over the UART, the
// console's serial port coming back on the UART, and the audio pin.
//
//   +vga=FILE      VGA frames, 640x480 bytes each (shade index 0-3 from the colour, 4 = border,
//                  5 = black); +lcd=FILE the console's own frames (160x144) for comparison
//   +nvga=N        VGA frames to capture before the keyboard / UART phases (default 3)
//   +load=FILE     cartridge to send over the UART after that (first +loadlen bytes)
//   +audio=FILE    audio pin density per 2048 clocks (uint16) during the last phase
//   +audms=N       length of the audio phase in ms (default 40)
//   +vcd=FILE      only a VCD of the first +vcdms ms (default 2), then stop; needs a --trace
//                  build with dv/tb/gb_trace.vlt (the console, the cartridge ROM and ce).
//                  dv/test_gb.py checks from it that console signals change only right after ce
// Prints: "KEY ..." after each key, "RX <bytes from the board>" (newline shown as |).
`timescale 1ns/1ps
module gb_board_tb;
    logic clk = 1'b0;
    always #5 clk = !clk;

    logic        rstn = 1'b0;
    logic [15:0] sw = 16'h0004;              // green palette, volume 2
    logic        ps2c = 1'b1, ps2d = 1'b1, urx = 1'b1;
    wire         utx, aud;
    pullup (aud);                            // the board's pull-up on the open-drain audio pin
    wire  [15:0] led;
    wire  [3:0]  r, g, b;
    wire         hs, vs;
    wire  [7:0]  an;
    wire         ca, cb, cc, cd, ce_, cf, cg, dp, aud_sd;

    nexys_a7_gb_top #(.ROM_INIT ("catcher.hex")) dut (
        .CLK100MHZ (clk), .CPU_RESETN (rstn), .SW (sw), .BTNC (1'b0), .BTNU (1'b0),
        .BTND (1'b0), .BTNL (1'b0), .BTNR (1'b0), .LED (led), .PS2_CLK (ps2c),
        .PS2_DATA (ps2d), .UART_TXD_IN (urx), .UART_RXD_OUT (utx), .AUD_PWM (aud),
        .AUD_SD (aud_sd), .CA (ca), .CB (cb), .CC (cc), .CD (cd), .CE (ce_), .CF (cf), .CG (cg),
        .DP (dp), .AN (an), .VGA_R (r), .VGA_G (g), .VGA_B (b), .VGA_HS (hs), .VGA_VS (vs));

    // ------------------------------------------------------------------ VGA capture
    integer fd_vga = 0, fd_lcd = 0, nvga_cap = 0, nvga = 3;
    logic [7:0] vf [640*480];
    logic [7:0] lf [160*144];
    integer hs_n = 0;
    function automatic logic [7:0] code(input logic [11:0] c);
        case (c)
            12'h9B1: return 8'd0;
            12'h7A1: return 8'd1;
            12'h363: return 8'd2;
            12'h031: return 8'd3;
            12'h222: return 8'd4;
            default: return 8'd5;
        endcase
    endfunction
    always @(posedge clk) begin
        if (dut.u_vid.pce && dut.u_vid.hc != 10'd0 && dut.u_vid.hc <= 10'd640 && dut.u_vid.vc < 10'd480)
            vf[dut.u_vid.vc * 640 + dut.u_vid.hc - 1] = code({r, g, b});
        if (dut.u_vid.vstart && fd_vga != 0) begin
            for (int i = 0; i < 640*480; i++) $fwrite(fd_vga, "%c", vf[i]);
            nvga_cap = nvga_cap + 1;
        end
        if (dut.pix_we) lf[dut.pix_y * 160 + dut.pix_x] = {6'd0, dut.pix_c};
        if (dut.frame && fd_lcd != 0) for (int i = 0; i < 160*144; i++) $fwrite(fd_lcd, "%c", lf[i]);
    end

    // ------------------------------------------------------------------ audio capture
    integer fd_aud = 0, aud_on = 0, ahi = 0, acnt = 0;
    always @(posedge clk) if (aud_on) begin
        ahi = ahi + (aud === 1'b1 ? 1 : 0);
        acnt = acnt + 1;
        if (acnt == 2048) begin
            $fwrite(fd_aud, "%c%c", ahi[7:0], ahi[15:8]);
            ahi = 0; acnt = 0;
        end
    end

    // ------------------------------------------------------------------ UART receive (from board)
    string rxs = "";
    initial begin
        forever begin
            logic [7:0] d;
            @(negedge utx);
            #500;                                    // half a bit (1 Mbaud = 1000 ns)
            for (int i = 0; i < 8; i++) begin #1000; d[i] = utx; end
            #1000;
            rxs = {rxs, (d == 8'h0A) ? "|" : string'(d)};
        end
    end

    // ------------------------------------------------------------------ stimulus tasks
    task automatic uart_tx(input logic [7:0] d);
        urx = 1'b0; #1000;
        for (int i = 0; i < 8; i++) begin urx = d[i]; #1000; end
        urx = 1'b1; #1000;
    endtask

    // PS/2 device -> host frame: clock ~16.7 kHz, data changes while the clock is high
    task automatic ps2_tx(input logic [7:0] d);
        logic [10:0] f;
        f = {1'b1, ~^d, d, 1'b0};
        for (int i = 0; i < 11; i++) begin
            ps2d = f[i]; #15000;
            ps2c = 1'b0;  #30000;
            ps2c = 1'b1;  #15000;
        end
        #100000;
    endtask

    initial begin
        string vf_n, lf_n, ldf, af, vcd_n;
        integer fd, n, len = 1024, ms = 40, vcd_ms = 2;
        logic [7:0] rom [65536];
        logic [7:0] sum;
        void'($value$plusargs("nvga=%d", nvga));
        void'($value$plusargs("loadlen=%d", len));
        void'($value$plusargs("audms=%d", ms));
        if ($value$plusargs("vga=%s", vf_n)) fd_vga = $fopen(vf_n, "wb");
        if ($value$plusargs("lcd=%s", lf_n)) fd_lcd = $fopen(lf_n, "wb");
        if ($value$plusargs("vcd=%s", vcd_n)) begin
            void'($value$plusargs("vcdms=%d", vcd_ms));
            $dumpfile(vcd_n);
            $dumpvars;
            fork begin #(vcd_ms * 1ms); $dumpflush; $finish; end join_none
        end
        #200 rstn = 1'b1;

        // phase 1: the demo cartridge on screen
        wait (nvga_cap >= nvga);
        if (fd_vga) $fclose(fd_vga);
        if (fd_lcd) $fclose(fd_lcd);
        fd_vga = 0; fd_lcd = 0;
        $display("LED %h", led);

        // phase 2: keyboard Enter down / up -> Start
        ps2_tx(8'h5A);
        $display("KEY start=%0d", dut.joy[7]);
        ps2_tx(8'hF0); ps2_tx(8'h5A);
        $display("KEY start=%0d", dut.joy[7]);
        ps2_tx(8'hE0); ps2_tx(8'h6B);
        $display("KEY left=%0d", dut.joy[1]);
        ps2_tx(8'hE0); ps2_tx(8'hF0); ps2_tx(8'h6B);
        $display("KEY left=%0d", dut.joy[1]);

        // phase 3: load a cartridge over the UART, read its serial text back
        if ($value$plusargs("load=%s", ldf)) begin
            fd = $fopen(ldf, "rb");
            n = $fread(rom, fd);
            $fclose(fd);
            sum = 8'h00;
            uart_tx("L");
            uart_tx(len[7:0]); uart_tx(len[15:8]); uart_tx(len[23:16]);
            for (int i = 0; i < len; i++) begin uart_tx(rom[i]); sum = sum + rom[i]; end
            uart_tx(sum);
            #40ms;
            $display("LED %h", led);
        end

        // phase 4: sound
        if ($value$plusargs("audio=%s", af)) begin
            fd_aud = $fopen(af, "wb");
            aud_on = 1;
            #(ms * 1ms);
            aud_on = 0;
            $fclose(fd_aud);
        end
        $display("RX %s", rxs);
        $display("DONE");
        $finish;
    end
endmodule
