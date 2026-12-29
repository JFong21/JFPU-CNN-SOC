// The whole board in simulation with its UART on a pseudo-terminal (uart_pty.c): run it
// (make -C chesshw pty), then point host/ch_uci.py --port at the device it prints. The
// keyboard is idle; the VGA isn't looked at. Runs until killed (or +cycles=<n>).
module chess_pty_tb;
    import "DPI-C" function int pty_open(input string namefile);
    import "DPI-C" function int pty_getc();
    import "DPI-C" function void pty_putc(input int c);

    // the board top's defaults: 75 MHz, so 75 clocks a UART bit and a VGA pixel every 3 clocks
    localparam int BIT = 75, CE = 3;
    logic clk = 1'b0;
    always #5 clk = !clk;
    logic rstn = 1'b0;
    logic utx = 1'b1;
    wire  urx;
    wire [15:0] led;
    wire [7:0] an;
    wire [3:0] vr, vg, vb;
    wire hs, vs, ca, cb, cc, cd, ce_, cf, cg, dp;

    nexys_a7_chess_top dut (
        .CLK100MHZ (clk), .CPU_RESETN (rstn), .SW (16'd0), .BTNC (1'b0), .BTNU (1'b0), .BTND (1'b0),
        .BTNL (1'b0), .BTNR (1'b0), .LED (led), .PS2_CLK (1'b1), .PS2_DATA (1'b1),
        .UART_TXD_IN (utx), .UART_RXD_OUT (urx), .CA (ca), .CB (cb), .CC (cc), .CD (cd), .CE (ce_),
        .CF (cf), .CG (cg), .DP (dp), .AN (an), .VGA_R (vr), .VGA_G (vg), .VGA_B (vb),
        .VGA_HS (hs), .VGA_VS (vs));

    // PC -> board
    initial begin
        string nf;
        int c;
        longint lim;
        if (!$value$plusargs("ptyname=%s", nf)) nf = "pty.txt";
        if (pty_open(nf) != 0) $finish;
        repeat (10) @(posedge clk);
        rstn = 1'b1;
        forever begin
            repeat (200) @(posedge clk);
            c = pty_getc();
            while (c >= 0) begin
                logic [9:0] fr;
                fr = {1'b1, 8'(c), 1'b0};
                for (int i = 0; i < 10; i++) begin
                    utx = fr[i];
                    repeat (BIT) @(posedge clk);
                end
                c = pty_getc();
            end
        end
    end
    // board -> PC
    initial begin
        logic [7:0] b;
        forever begin
            @(negedge urx);
            repeat (BIT / 2) @(posedge clk);
            if (!urx) begin
                for (int i = 0; i < 8; i++) begin
                    repeat (BIT) @(posedge clk);
                    b[i] = urx;
                end
                repeat (BIT) @(posedge clk);
                pty_putc(int'(b));
            end
        end
    end
    initial begin
        longint lim;
        if ($value$plusargs("cycles=%d", lim)) begin
            repeat (lim) @(posedge clk);
            $finish;
        end
    end
endmodule
