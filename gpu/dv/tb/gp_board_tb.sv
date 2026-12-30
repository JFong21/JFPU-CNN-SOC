// Whole-board testbench: nexys_a7_gp_top with only its pins driven, by a script (+in=).
// Script lines:
//   U <file>         send the bytes of a binary file to the board's UART (8N1, BAUD clocks a bit)
//   R <n>            receive n bytes from the board's UART; writes "R <hex bytes>"
//   W <clocks>       wait
//   V <n>            wait for n vertical syncs
//   S <sw hex>       set the switches
//   B <n> <clocks>   hold button n (0 U, 1 D, 2 L, 3 R, 4 C) down this long
//   F <file>         capture the next whole VGA frame from the pins into a binary PPM
//   G                read the 7-segment display off its pins (one full scan of the 8 digits)
// Output (+out=):
//   "F <file> <hsyncs> <lines> <t> <sw> <btn>"   after a capture: frame number, switches and
//                                               buttons the picture on the screen was drawn with
//                                               (read through the hierarchy when it started)
//   "G <d7> .. <d0> <dp>"  digit = segment pattern (hex, active high), dp = digit with the point
//   "C <frame clocks>"     after G: the core's last frame time
//   "L <led hex>"          at the end
module gp_board_tb;
    localparam int CE   = `CE;                     // clocks per VGA pixel
    localparam int BAUD = `BAUD;                   // clocks per UART bit
    logic clk = 1'b0;
    always #5 clk = !clk;

    logic        rstn = 1'b0;
    logic [15:0] sw = 16'd0;
    logic [4:0]  btn = 5'd0;
    wire  [15:0] led;
    logic        rx = 1'b1;                        // PC -> board
    wire         tx;
    wire  [3:0]  vr, vg, vb;
    wire         hs, vs;
    wire  [7:0]  an;
    wire         ca, cb, cc, cd, ce_, cf, cg, dp;

    nexys_a7_gp_top #(.CLK_HZ (`CLK_HZ), .DEB (200), .IMEM_INIT (`IMEM_INIT), .CMEM_INIT (`CMEM_INIT)) dut (
        .CLK100MHZ (clk), .CPU_RESETN (rstn), .SW (sw), .BTNC (btn[4]), .BTNU (btn[0]), .BTND (btn[1]),
        .BTNL (btn[2]), .BTNR (btn[3]), .LED (led), .UART_TXD_IN (rx), .UART_RXD_OUT (tx),
        .CA (ca), .CB (cb), .CC (cc), .CD (cd), .CE (ce_), .CF (cf), .CG (cg), .DP (dp), .AN (an),
        .VGA_R (vr), .VGA_G (vg), .VGA_B (vb), .VGA_HS (hs), .VGA_VS (vs));

    integer fi, fo, n;
    string  op, arg;

    // ---- what each frame was drawn with, and the one on the screen
    typedef struct { int t, sw, btn; } fset_t;
    fset_t drawn, shown;
    always @(posedge clk) begin
        if (dut.u_gpu.go) begin
            @(posedge clk);
            drawn = '{dut.u_gpu.u_core.t_q, dut.u_gpu.u_core.sw_q, dut.u_gpu.u_core.btn_q};
        end
    end
    always @(posedge clk) if (dut.u_gpu.swapped) shown = drawn;

    // ---- UART
    task automatic send_byte(input logic [7:0] b);
        logic [9:0] fr;
        fr = {1'b1, b, 1'b0};
        for (int i = 0; i < 10; i++) begin
            rx = fr[i];
            repeat (BAUD) @(posedge clk);
        end
    endtask
    // a receiver always listening: bytes from the board queue up until an R reads them
    logic [7:0] rxq [$];
    initial begin
        logic [7:0] b;
        forever begin
            @(negedge tx);
            repeat (BAUD + BAUD / 2) @(posedge clk);
            for (int i = 0; i < 8; i++) begin
                b[i] = tx;
                repeat (BAUD) @(posedge clk);
            end
            if (!tx) $fatal(1, "UART stop bit missing");
            rxq.push_back(b);
        end
    end
    task automatic recv_byte(output logic [7:0] b);
        int to;
        to = 0;
        while (rxq.size() == 0) begin
            @(posedge clk);
            to = to + 1;
            if (to > 50_000_000) $fatal(1, "no UART byte from the board");
        end
        b = rxq.pop_front();
    endtask

    // ---- VGA capture: from the end of a vsync pulse, 33 lines of back porch then 480 lines;
    // each line's pixels start 48 pixels after its hsync pulse ends
    task automatic capture(input string file);
        integer fp, hsn, lines;
        fset_t f;
        @(posedge vs);
        f = shown;
        fp = $fopen(file, "wb");
        $fwrite(fp, "P6\n640 480\n255\n");
        hsn = 0; lines = 0;
        for (int l = 0; l < 33 + 480; l++) begin
            @(posedge hs);
            hsn++;
            repeat (48 * CE + CE / 2) @(posedge clk);    // back porch; sample mid-pixel
            if (l >= 33 - 1 && lines < 480) begin
                for (int x = 0; x < 640; x++) begin
                    $fwrite(fp, "%c%c%c", {vr, vr}, {vg, vg}, {vb, vb});
                    repeat (CE) @(posedge clk);
                end
                lines++;
            end
        end
        $fclose(fp);
        $fwrite(fo, "F %s %0d %0d %0d %0d %0d\n", file, hsn, lines, f.t, f.sw, f.btn);
        $fflush(fo);
    endtask

    initial begin
        string fin, fout;
        int v, w, fb;
        logic [7:0] b;
        if (!$value$plusargs("in=%s", fin)) fin = "in.txt";
        if (!$value$plusargs("out=%s", fout)) fout = "out.txt";
        fi = $fopen(fin, "r");
        fo = $fopen(fout, "w");
        repeat (10) @(posedge clk);
        rstn = 1'b1;
        while (!$feof(fi)) begin
            n = $fscanf(fi, "%s", op);
            if (n != 1) break;
            case (op)
                "U": begin
                    n = $fscanf(fi, "%s", arg);
                    fb = $fopen(arg, "rb");
                    while ((v = $fgetc(fb)) != -1) send_byte(8'(v));
                    $fclose(fb);
                end
                "R": begin
                    n = $fscanf(fi, "%d", v);
                    $fwrite(fo, "R");
                    for (int i = 0; i < v; i++) begin recv_byte(b); $fwrite(fo, " %02x", b); end
                    $fwrite(fo, "\n");
                    $fflush(fo);
                end
                "W": begin n = $fscanf(fi, "%d", v); repeat (v) @(posedge clk); end
                "V": begin n = $fscanf(fi, "%d", v); repeat (v) @(negedge vs); end
                "S": begin n = $fscanf(fi, "%h", v); sw = 16'(v); repeat (10) @(posedge clk); end
                "B": begin
                    n = $fscanf(fi, "%d %d", v, w);
                    btn[v] = 1'b1; repeat (w) @(posedge clk); btn[v] = 1'b0; repeat (1000) @(posedge clk);
                end
                "F": begin n = $fscanf(fi, "%s", arg); capture(arg); end
                "G": begin
                    logic [6:0] dig [8];
                    int dpd;
                    dpd = -1;
                    for (int i = 0; i < 8; i++) dig[i] = 7'h00;
                    repeat (1 << 17) begin
                        @(posedge clk);
                        for (int i = 0; i < 8; i++)
                            if (!an[i]) begin
                                dig[i] = ~{cg, cf, ce_, cd, cc, cb, ca};
                                if (!dp) dpd = i;
                            end
                    end
                    $fwrite(fo, "G %02x %02x %02x %02x %02x %02x %02x %02x %0d\n", dig[7], dig[6], dig[5], dig[4],
                            dig[3], dig[2], dig[1], dig[0], dpd);
                    $fwrite(fo, "C %0d\n", dut.st_cycles);
                end
                default: $fatal(1, "bad script op %s", op);
            endcase
        end
        $fwrite(fo, "L %04x\n", led);
        $fclose(fo);
        fo = 0;
        $finish;
    end
endmodule
