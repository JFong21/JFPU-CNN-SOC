// The learning program (fw/learn.c) through the learning build's board top
// (board/nexys_a7_learn_top.sv), with the Xilinx primitives stubbed (dv/tb/xilinx_stubs.sv; at
// CLK_MHZ = 100 the top uses none). Only the board's pins are used: a UART at 1 Mbaud on
// UART_TXD_IN / UART_RXD_OUT, the buttons, CPU_RESETN, the LEDs and the 7-segment display.
//
// The PC's side is a script (+script=<file>, written by learn/dv/test_learn_board.py), one step a line:
//   S <hex bytes...>   send these bytes, 8N1 at 1 Mbaud
//   N <count>          wait until the board has sent this many bytes in all
//   R                  pulse CPU_RESETN
//   B <c|u>            press BTNC or BTNU for 15 ms, then 15 ms released (gpio debounces 10 ms)
//   P <ms>             wait this many milliseconds
//   D                  write the LEDs and the 7-segment digits now as one line of <out>.pins
// Every byte the board sends goes to +out=<file>; <out>.pins gets a line for every D step and one
// at the end: "led XXXX seg0..seg7" in hex. Ends after the last step, or fails after +max_ms milliseconds.
`timescale 1ns/1ps
module learn_board_tb;
    localparam int BIT_NS = 1000;          // 1 Mbaud
    logic clk = 1'b0, rst_n = 1'b0;
    always #5 clk = !clk;
    logic mmcm_unlock = 1'b0;              // xilinx_stubs' MMCM_UNLOCK hook

    logic [15:0] led;
    logic [7:0]  an;
    logic        ca, cb, cc, cd, ce, cf, cg, dp;
    logic        rxd = 1'b1, txd;           // rxd: PC -> FPGA (UART_TXD_IN)
    logic        btnc = 1'b0, btnu = 1'b0;
    nexys_a7_learn_top #(
        .FW_HEX (`FW_HEX), .WEIGHT_INIT (`WEIGHT_INIT), .BIAS_INIT (`BIAS_INIT), .IMAGE_INIT (`IMAGE_INIT)
    ) dut (
        .CLK100MHZ (clk), .CPU_RESETN (rst_n), .SW (16'd0), .BTNC (btnc), .BTNU (btnu), .BTNL (1'b0),
        .BTNR (1'b0), .BTND (1'b0), .LED (led), .CA (ca), .CB (cb), .CC (cc), .CD (cd), .CE (ce),
        .CF (cf), .CG (cg), .DP (dp), .AN (an), .UART_TXD_IN (rxd), .UART_RXD_OUT (txd),
        .JA_TCK (1'b0), .JA_TMS (1'b0), .JA_TDI (1'b0), .JA_TDO ()
    );

    // ---- the board's UART output: every byte into the out file, counted for N steps
    int   fo;
    int   n_rx = 0;
    event got_rx;
    initial begin
        forever begin
            byte b;
            @(negedge txd);
            #(BIT_NS / 2);
            if (txd) continue;                   // a glitch, not a start bit
            for (int i = 0; i < 8; i++) begin
                #(BIT_NS);
                b[i] = txd;
            end
            #(BIT_NS);
            if (!txd) $display("learn_board_tb: framing error at %0t", $time);
            $fwrite(fo, "%c", b);
            n_rx++;
            -> got_rx;
        end
    end

    task automatic send(input byte b);
        rxd = 1'b0;
        #(BIT_NS);
        for (int i = 0; i < 8; i++) begin
            rxd = b[i];
            #(BIT_NS);
        end
        rxd = 1'b1;
        #(BIT_NS);
    endtask

    // the 7-segment digits as the display multiplexes them: segments (active low) per anode
    logic [7:0] seg [8];
    always @(posedge clk)
        for (int k = 0; k < 8; k++) if (!an[k]) seg[k] <= {dp, cg, cf, ce, cd, cc, cb, ca};

    task automatic dump_pins(input int f);
        $fwrite(f, "%04x", led);
        for (int k = 0; k < 8; k++) $fwrite(f, " %02x", seg[k]);
        $fwrite(f, "\n");
    endtask

    initial begin
        string script, out, line, op;
        int    fs, fp, max_ms;
        if (!$value$plusargs("script=%s", script)) $fatal(1, "+script=<file>");
        if (!$value$plusargs("out=%s", out)) out = "learn_board.out";
        if (!$value$plusargs("max_ms=%d", max_ms)) max_ms = 2000;
        fo = $fopen(out, "wb");
        fp = $fopen({out, ".pins"}, "w");
        fs = $fopen(script, "r");
        fork
            begin
                #(longint'(max_ms) * 1_000_000);
                $fflush(fo);
                $fatal(1, "learn_board_tb: timeout after %0d ms, %0d bytes received", max_ms, n_rx);
            end
        join_none
        repeat (20) @(posedge clk);
        rst_n = 1'b1;
        while ($fgets(line, fs)) begin
            int pos;
            if (line.len() < 1) continue;
            op = line.substr(0, 0);
            if (op == "S") begin
                pos = 2;
                while (pos + 1 < line.len()) begin
                    int v;
                    void'($sscanf(line.substr(pos, pos + 1), "%h", v));
                    send(byte'(v));
                    pos += 3;
                end
            end else if (op == "N") begin
                int v;
                void'($sscanf(line.substr(2, line.len() - 1), "%d", v));
                while (n_rx < v) @(got_rx);
            end else if (op == "R") begin
                rst_n = 1'b0;
                repeat (20) @(posedge clk);
                rst_n = 1'b1;
            end else if (op == "P") begin
                int v;
                void'($sscanf(line.substr(2, line.len() - 1), "%d", v));
                #(longint'(v) * 1_000_000);
            end else if (op == "D") begin
                dump_pins(fp);
            end else if (op == "B") begin
                if (line.substr(2, 2) == "c") btnc = 1'b1; else btnu = 1'b1;
                #15_000_000;
                btnc = 1'b0;
                btnu = 1'b0;
                #15_000_000;
            end
        end
        #(20 * BIT_NS);
        $fclose(fo);
        dump_pins(fp);
        $fclose(fp);
        $display("learn_board_tb: done at %0t", $time);
        $finish;
    end
endmodule
