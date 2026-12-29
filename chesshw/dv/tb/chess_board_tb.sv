// Whole-board testbench: nexys_a7_chess_top with only its pins driven, by a script (+in=).
// Script lines:
//   K <hex>              send one byte from a PS/2 keyboard (11-bit frame, open-drain lines)
//   U <hex>              send one byte into the board's UART (1 Mbaud)
//   W <clocks>           wait
//   I                    wait until the game is idle (its own turn logic done, engine stopped)
//   S <0|1> <sw hex>     set a switch value: S 0 <value of SW>
//   B <n>                press button n (0 R, 1 L, 2 D, 3 U, 4 C) for a while
//   F <file>             capture the next whole VGA frame from the pins into a binary PPM
//   D                    dump the game state (read through the hierarchy, for checks)
// Output (+out=): "R <hex>" for each byte the board sends on its UART, "D ..." dumps,
// "F <file> <hsyncs> <lines>" after a capture.
module chess_board_tb;
    import ch_pkg::*;
    // the board top's defaults: 75 MHz, so 75 clocks a UART bit and a VGA pixel every 3 clocks
    localparam int BIT = 75, CE = 3;
    logic clk = 1'b0;
    always #5 clk = !clk;

    logic        rstn = 1'b0;
    logic [15:0] sw = 16'd0;
    logic [4:0]  btn = 5'd0;
    wire  [15:0] led;
    logic        kclk_drv = 1'b1, kdat_drv = 1'b1;
    wire         uart_to_board, uart_from_board;
    logic        utx = 1'b1;
    wire  [3:0]  vr, vg, vb;
    wire         hs, vs;
    wire  [7:0]  an;
    wire         ca, cb, cc, cd, ce_, cf, cg, dp;
    assign uart_to_board = utx;

    nexys_a7_chess_top #(.DEB (200), .THINK_Q (`THINK_Q)) dut (
        .CLK100MHZ (clk), .CPU_RESETN (rstn), .SW (sw), .BTNC (btn[4]), .BTNU (btn[3]), .BTND (btn[2]),
        .BTNL (btn[1]), .BTNR (btn[0]), .LED (led), .PS2_CLK (kclk_drv), .PS2_DATA (kdat_drv),
        .UART_TXD_IN (uart_to_board), .UART_RXD_OUT (uart_from_board), .CA (ca), .CB (cb), .CC (cc),
        .CD (cd), .CE (ce_), .CF (cf), .CG (cg), .DP (dp), .AN (an), .VGA_R (vr), .VGA_G (vg),
        .VGA_B (vb), .VGA_HS (hs), .VGA_VS (vs));

    integer fi, fo, n;
    string  op, arg;

    // ---- PS/2 keyboard: 400-clock half periods (faster than a real keyboard, still filtered)
    task automatic ps2_byte(input logic [7:0] b);
        logic [10:0] fr;
        fr = {1'b1, ~^b, b, 1'b0};
        for (int i = 0; i < 11; i++) begin
            kdat_drv = fr[i];
            repeat (200) @(posedge clk);
            kclk_drv = 1'b0;
            repeat (400) @(posedge clk);
            kclk_drv = 1'b1;
            repeat (200) @(posedge clk);
        end
        kdat_drv = 1'b1;
        repeat (2000) @(posedge clk);
    endtask

    // ---- UART into the board
    task automatic uart_byte(input logic [7:0] b);
        logic [9:0] fr;
        fr = {1'b1, b, 1'b0};
        for (int i = 0; i < 10; i++) begin
            utx = fr[i];
            repeat (BIT) @(posedge clk);
        end
    endtask

    // ---- UART from the board: sample mid-bit
    initial begin
        logic [7:0] b;
        forever begin
            @(negedge uart_from_board);
            repeat (BIT / 2) @(posedge clk);
            if (uart_from_board == 1'b0) begin
                for (int i = 0; i < 8; i++) begin
                    repeat (BIT) @(posedge clk);
                    b[i] = uart_from_board;
                end
                repeat (BIT) @(posedge clk);
                if (fo != 0) $fwrite(fo, "R %02x\n", b);
            end
        end
    end

    // ---- VGA capture: from the start of a frame (vsync rising edge), sample each pixel
    // clock (every CE clocks) for 800 x 525 positions; keep the visible 640 x 480
    task automatic capture(input string file);
        integer fp, hsn, lines;
        logic hs_q;
        @(posedge vs);                                   // vsync pulse ends
        // back porch: 33 lines, then 480 visible lines; the pixel phase comes from hsync
        fp = $fopen(file, "wb");
        $fwrite(fp, "P6\n640 480\n255\n");
        hsn = 0; lines = 0; hs_q = 1'b1;
        // wait for the end of an hsync pulse, which is 48 pixels before the visible part
        for (int l = 0; l < 33 + 480; l++) begin
            @(posedge hs);
            hsn++;
            repeat (48 * CE + 1) @(posedge clk);          // back porch; sample in the middle of a pixel
            if (l >= 33 - 1 && lines < 480) begin
                for (int x = 0; x < 640; x++) begin
                    $fwrite(fp, "%c%c%c", {vr, vr}, {vg, vg}, {vb, vb});
                    repeat (CE) @(posedge clk);
                end
                lines++;
            end
        end
        $fclose(fp);
        $fwrite(fo, "F %s %0d %0d\n", file, hsn, lines);
    endtask

    task automatic dump();
        $fwrite(fo, "D ");
        for (int s = 0; s < 64; s++) $fwrite(fo, "%x", dut.root.bd[4*s +: 4]);
        $fwrite(fo, " %0d %0d %0d %0d", dut.root.stm, dut.root.castle, dut.root.ep_v, dut.root.ep);
        $fwrite(fo, " hm=%0d drawr=%0d hval=%0d gs=%0d est=%0d ply=%0d", dut.root.hm, dut.drawr, dut.u_game.hval, dut.u_game.gs, dut.u_game.u_eng.st, dut.u_game.u_eng.ply);
        $fwrite(fo, " cur=%0d sel=%0d,%0d last=%0d,%0d,%0d,%0d human=%0d link=%0d chk=%0d over=%0d nlegal=%0d",
                dut.cursor, dut.sel_v, dut.sel, dut.last_v, dut.last.f, dut.last.t, dut.last.pr, dut.human,
                dut.link_mode, dut.chk, dut.over, dut.nlegal);
        $fwrite(fo, " res=%0d,%0d,%0d,%0d score=%0d depth=%0d nodes=%0d cycles=%0d led=%04x an=%02x tgt=%016x\n",
                dut.sr_mv_v, dut.sr_move.f, dut.sr_move.t, dut.sr_move.pr, dut.sr_score, dut.sr_depth,
                dut.sr_nodes, dut.sr_cycles, led, an, dut.tgt);
        $fflush(fo);
    endtask

    initial begin
        string fin, fout;
        int v, w;
        if (!$value$plusargs("in=%s", fin)) fin = "in.txt";
        if (!$value$plusargs("out=%s", fout)) fout = "out.txt";
        fi = $fopen(fin, "r");
        fo = $fopen(fout, "w");
        repeat (10) @(posedge clk);
        rstn = 1'b1;
        repeat (100) @(posedge clk);
        while (!$feof(fi)) begin
            n = $fscanf(fi, "%s", op);
            if (n != 1) break;
            case (op)
                "K": begin n = $fscanf(fi, "%h", v); ps2_byte(8'(v)); end
                "U": begin n = $fscanf(fi, "%h", v); uart_byte(8'(v)); end
                "W": begin n = $fscanf(fi, "%d", v); repeat (v) @(posedge clk); end
                "I": begin
                    repeat (BIT / 2) @(posedge clk);
                    while (!dut.u_game.idle) @(posedge clk);
                    repeat (20) @(posedge clk);
                end
                "S": begin n = $fscanf(fi, "%d %h", w, v); sw = 16'(v); repeat (10) @(posedge clk); end
                "B": begin n = $fscanf(fi, "%d", v); btn[v] = 1'b1; repeat (1000) @(posedge clk); btn[v] = 1'b0; repeat (1000) @(posedge clk); end
                "F": begin n = $fscanf(fi, "%s", arg); capture(arg); end
                "D": dump();
                default: ;
            endcase
        end
        repeat (30000) @(posedge clk);                    // let the UART drain
        $fclose(fo);
        fo = 0;
        $display("DONE");
        $finish;
    end
endmodule
