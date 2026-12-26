// The board chat program (fw/llmchat.c) through the language model's board top
// (board/nexys_a7_llm_top.sv), the Xilinx primitives and the MIG stubbed (dv/tb/xilinx_stubs.sv;
// the DDR2 model starts with the model image, +define+MIG_INIT). Only the board's pins are used:
// a UART at 1 Mbaud on UART_TXD_IN / UART_RXD_OUT, the LEDs and the 7-segment display.
//
// The PC's side is a script (+script=<file>, written by llm/dv/test_llm_board.py), one step a line:
//   S <hex bytes...>   send these bytes, 8N1 at UART_BAUD
//   W <hex byte>       wait until the board sends this byte
//   R                  pulse CPU_RESETN (the DDR2 contents must survive it)
// Every byte the board sends goes to +out=<file>; the LEDs and the 7-segment digits at the end
// go to <out>.pins. Ends after the last step, or fails after +max_ms milliseconds.
`timescale 1ns/1ps
module llm_board_tb;
    localparam int BIT_NS = 1000;          // 1 Mbaud
    logic clk = 1'b0, rst_n = 1'b0;
    always #5 clk = !clk;
    logic mmcm_unlock = 1'b0;              // xilinx_stubs' MMCM_UNLOCK hook

    logic [15:0] led;
    logic [7:0]  an;
    logic        ca, cb, cc, cd, ce, cf, cg, dp;
    logic        rxd = 1'b1, txd;           // rxd: PC -> FPGA (UART_TXD_IN)
    wire  [15:0] dq;
    wire  [1:0]  dqs_p, dqs_n;
    nexys_a7_llm_top #(.FW_HEX (`FW_HEX)) dut (
        .CLK100MHZ (clk), .CPU_RESETN (rst_n), .SW (16'd0), .BTNC (1'b0), .BTNU (1'b0), .BTNL (1'b0),
        .BTNR (1'b0), .BTND (1'b0), .LED (led), .CA (ca), .CB (cb), .CC (cc), .CD (cd), .CE (ce),
        .CF (cf), .CG (cg), .DP (dp), .AN (an), .UART_TXD_IN (rxd), .UART_RXD_OUT (txd),
        .JA_TCK (1'b0), .JA_TMS (1'b0), .JA_TDI (1'b0), .JA_TDO (),
        .ddr2_dq (dq), .ddr2_dqs_p (dqs_p), .ddr2_dqs_n (dqs_n), .ddr2_addr (), .ddr2_ba (),
        .ddr2_ras_n (), .ddr2_cas_n (), .ddr2_we_n (), .ddr2_ck_p (), .ddr2_ck_n (), .ddr2_cke (),
        .ddr2_cs_n (), .ddr2_dm (), .ddr2_odt ()
    );

    // ---- the board's UART output: every byte into the out file, the last one for W steps
    int   fo;
    byte  last_rx;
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
            if (!txd) $display("llm_board_tb: framing error at %0t", $time);
            $fwrite(fo, "%c", b);
            last_rx = b;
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

    initial begin
        string script, out, line, op;
        int    fs, max_ms, n;
        if (!$value$plusargs("script=%s", script)) $fatal(1, "+script=<file>");
        if (!$value$plusargs("out=%s", out)) out = "llm_board.out";
        if (!$value$plusargs("max_ms=%d", max_ms)) max_ms = 2000;
        fo = $fopen(out, "wb");
        fs = $fopen(script, "r");
        fork
            begin
                #(longint'(max_ms) * 1_000_000);
                $fflush(fo);
                $fatal(1, "llm_board_tb: timeout after %0d ms", max_ms);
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
            end else if (op == "W") begin
                int v;
                void'($sscanf(line.substr(2, 3), "%h", v));
                do @(got_rx); while (last_rx != byte'(v));
            end else if (op == "R") begin
                rst_n = 1'b0;
                repeat (20) @(posedge clk);
                rst_n = 1'b1;
            end
        end
        #(20 * BIT_NS);
        $fclose(fo);
        begin
            int fp = $fopen({out, ".pins"}, "w");
            $fwrite(fp, "led %04x\n", led);
            for (int k = 0; k < 8; k++) $fwrite(fp, "seg%0d %02x\n", k, seg[k]);
            $fclose(fp);
        end
        $display("llm_board_tb: done at %0t", $time);
        $finish;
    end
endmodule
