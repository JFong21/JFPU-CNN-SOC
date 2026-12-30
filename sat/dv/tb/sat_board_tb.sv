// The whole board top (board/nexys_a7_sat_top.sv) on its pins, driven by a script (+in=FILE):
//   U hexbytes   the PC sends these bytes on the UART (1 Mbaud 8N1)
//   K hexbyte    the keyboard sends this scan-code byte (PS/2 frame, ~25 kHz clock)
//   B c|u|d|l|r  press and release a button          S hex   set the switches
//   Z n c|u|...  press a button n clocks from now, while the next steps go on
//   W n          wait n clocks                        Q       wait until the board is idle
//   A            wait for the next answer packet ('R') to arrive at the PC
//   F path       write the next whole VGA frame to path (PPM)
// Everything the board sends on its UART goes to +out=FILE as hex, a line per script step.
module sat_board_tb;
    logic clk = 0;
    always #5 clk = ~clk;                       // 100 MHz
    logic        rst_n = 0;
    logic [15:0] SW = '0, LED;
    logic        BTNC = 0, BTNU = 0, BTND = 0, BTNL = 0, BTNR = 0;
    logic        PS2_CLK = 1, PS2_DATA = 1, UART_TXD_IN = 1, UART_RXD_OUT;
    logic        CA, CB, CC, CD, CE, CF, CG, DP;
    logic [7:0]  AN;
    logic [3:0]  VGA_R, VGA_G, VGA_B;
    logic        VGA_HS, VGA_VS;

    nexys_a7_sat_top #(.CLK_HZ (100_000_000), .DEB (200)) dut (
        .CLK100MHZ (clk), .CPU_RESETN (rst_n), .*);

    // ---------------------------------------------------------------- UART from the board
    int fo;
    int n_done = 0, n_ans = 0;              // solves finished, answers waited for
    always @(posedge clk) if (dut.done) n_done++;
    initial begin : uart_rx
        logic [7:0] b;
        forever begin
            @(negedge UART_RXD_OUT);
            #500;                                // middle of the start bit (100 clocks / bit)
            for (int i = 0; i < 8; i++) begin #1000; b[i] = UART_RXD_OUT; end
            #1000;
            $fwrite(fo, "%02x", b);
        end
    end

    // 'Z': a button press later on, while the script goes on
    int        z_n;
    byte       z_b;
    event      z_ev;
    always begin
        @(z_ev);
        repeat (z_n) @(posedge clk);
        case (z_b)
            "c": BTNC = 1; "u": BTNU = 1; "d": BTND = 1; "l": BTNL = 1; "r": BTNR = 1;
            default: ;
        endcase
        #10000;
        BTNC = 0; BTNU = 0; BTND = 0; BTNL = 0; BTNR = 0;
    end

    task automatic uart_send(input logic [7:0] b);
        UART_TXD_IN = 0; #1000;
        for (int i = 0; i < 8; i++) begin UART_TXD_IN = b[i]; #1000; end
        UART_TXD_IN = 1; #1000;
    endtask

    task automatic ps2_send(input logic [7:0] b);
        logic [10:0] fr;
        fr = {1'b1, ~^b, b, 1'b0};
        for (int i = 0; i < 11; i++) begin
            PS2_DATA = fr[i]; #10000;
            PS2_CLK = 0; #20000;
            PS2_CLK = 1; #10000;
        end
        PS2_DATA = 1; #100000;
    endtask

    task automatic frame(input string path);
        int f, k;
        f = $fopen(path, "w");
        $fwrite(f, "P3\n640 480\n15\n");
        // wait for the pixel clock that starts pixel (0,0) into the VGA pipeline (3 pixel clocks
        // long: lookups, colour, pins): the pins show it two pixel clocks later
        do @(posedge clk); while (!(dut.pix_en && dut.u_vga.hc == 0 && dut.u_vga.vc == 0));
        k = -2;
        while (k < 800 * 480 - 1) begin
            @(posedge clk);
            if (dut.pix_en) begin
                #1;
                k++;
                if (k >= 0 && k % 800 < 640) $fwrite(f, "%0d %0d %0d\n", VGA_R, VGA_G, VGA_B);
            end
        end
        $fclose(f);
    endtask

    initial begin
        string fin, fout, cmd, arg;
        int fi, n;
        if (!$value$plusargs("in=%s", fin) || !$value$plusargs("out=%s", fout)) $fatal(1, "+in +out");
        fi = $fopen(fin, "r"); fo = $fopen(fout, "w");
        #100 rst_n = 1;
        #1000;
        while ($fscanf(fi, " %s", cmd) == 1) begin
            case (cmd)
                "U": begin
                    void'($fscanf(fi, " %s", arg));
                    for (int i = 0; i + 1 < arg.len(); i += 2) uart_send(8'(arg.substr(i, i + 1).atohex()));
                end
                "K": begin void'($fscanf(fi, " %s", arg)); ps2_send(8'(arg.atohex())); end
                "B": begin
                    void'($fscanf(fi, " %s", arg));
                    case (arg)
                        "c": BTNC = 1; "u": BTNU = 1; "d": BTND = 1; "l": BTNL = 1; "r": BTNR = 1;
                        default: ;
                    endcase
                    #10000;
                    BTNC = 0; BTNU = 0; BTND = 0; BTNL = 0; BTNR = 0;
                    #10000;
                end
                "Z": begin
                    void'($fscanf(fi, " %d %s", n, arg));
                    z_n = n; z_b = arg[0];
                    -> z_ev;
                end
                "S": begin void'($fscanf(fi, " %s", arg)); SW = 16'(arg.atohex()); end
                "W": begin void'($fscanf(fi, " %d", n)); repeat (n) @(posedge clk); end
                "Q": begin
                    do @(posedge clk); while (dut.busy || dut.sy_busy);
                end
                "A": begin                       // the next solve's answer, all sent
                    while (n_done <= n_ans) @(posedge clk);
                    n_ans++;
                    do @(posedge clk); while (dut.u_link.res_pend || dut.u_link.ts != 0 || dut.tx_busy);
                    #20000;
                end
                "F": begin void'($fscanf(fi, " %s", arg)); frame(arg); end
                default: $fatal(1, "bad script command %s", cmd);
            endcase
            $fwrite(fo, "\n");
            $fflush(fo);
        end
        #20000;
        $fclose(fo);
        $display("DONE");
        $finish;
    end
endmodule
