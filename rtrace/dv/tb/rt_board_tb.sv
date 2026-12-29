// Whole-board testbench: nexys_a7_rt_top with only its pins driven, by a script (+in=).
// Script lines:
//   K <hex>          send one byte from a PS/2 keyboard (11-bit frame on the open-drain lines)
//   W <clocks>       wait
//   V <n>            wait for n vertical syncs
//   S <sw hex>       set the switches
//   B <n> <clocks>   hold button n (0 R, 1 L, 2 D, 3 U, 4 C) down this long
//   F <file>         capture the next whole VGA frame from the pins into a binary PPM
//   G                read the 7-segment display off its pins (one full scan of the 8 digits)
// Output (+out=):
//   "U keys nv phase x y z yaw pitch maxb shad"  every frame setup (read through the hierarchy)
//   "F <file> <hsyncs> <lines> x y z yaw pitch phase maxb shad"  after a capture: the setup of
//                                                the picture that was on the screen
//   "G <d7> .. <d0> <dp>"                        digit = segment pattern (hex, active high), dp = digit with the point
//   "C <frame clocks>"                           after G: rt_core's last frame time, for checks
//   "L <led hex> <an hex> <seg hex>"             at the end
module rt_board_tb;
    import rt_pkg::*;
    localparam int CE = `CE;                       // clocks per VGA pixel
    logic clk = 1'b0;
    always #5 clk = !clk;

    logic        rstn = 1'b0;
    logic [15:0] sw = 16'd0;
    logic [4:0]  btn = 5'd0;
    wire  [15:0] led;
    logic        kclk = 1'b1, kdat = 1'b1;
    wire  [3:0]  vr, vg, vb;
    wire         hs, vs;
    wire  [7:0]  an;
    wire         ca, cb, cc, cd, ce_, cf, cg, dp;

    nexys_a7_rt_top #(.CLK_HZ (`CLK_HZ), .DEB (200)) dut (
        .CLK100MHZ (clk), .CPU_RESETN (rstn), .SW (sw), .BTNC (btn[4]), .BTNU (btn[3]), .BTND (btn[2]),
        .BTNL (btn[1]), .BTNR (btn[0]), .LED (led), .PS2_CLK (kclk), .PS2_DATA (kdat),
        .CA (ca), .CB (cb), .CC (cc), .CD (cd), .CE (ce_), .CF (cf), .CG (cg), .DP (dp), .AN (an),
        .VGA_R (vr), .VGA_G (vg), .VGA_B (vb), .VGA_HS (hs), .VGA_VS (vs));

    integer fi, fo, n;
    string  op, arg;

    // ---- the setup of each frame, and of the one on the screen
    typedef struct { int x, y, z, yaw, pitch, phase, maxb, shad; } fset_t;
    fset_t rendered, shown;
    always @(posedge clk) begin
        if (dut.setup) begin
            @(posedge clk);
            while (dut.setup_busy) @(posedge clk);
            rendered = '{dut.fr.cx, dut.fr.cy, dut.fr.cz, dut.yaw, dut.pitch, dut.u_scene.ph, dut.fr.maxb, dut.fr.shad};
            $fwrite(fo, "U %0x %0d %0d %0d %0d %0d %0d %0d %0d %0d\n", dut.u_scene.kh, dut.u_scene.n, dut.u_scene.ph,
                    dut.fr.cx, dut.fr.cy, dut.fr.cz, dut.yaw, dut.pitch, dut.fr.maxb, dut.fr.shad);
        end
    end
    always @(posedge clk) if (dut.swapped) shown = rendered;

    // ---- PS/2 keyboard: 400-clock half periods (faster than a real keyboard, still filtered)
    task automatic ps2_byte(input logic [7:0] b);
        logic [10:0] fr;
        fr = {1'b1, ~^b, b, 1'b0};
        for (int i = 0; i < 11; i++) begin
            kdat = fr[i];
            repeat (200) @(posedge clk);
            kclk = 1'b0;
            repeat (400) @(posedge clk);
            kclk = 1'b1;
            repeat (200) @(posedge clk);
        end
        kdat = 1'b1;
        repeat (2000) @(posedge clk);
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
        $fwrite(fo, "F %s %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d\n", file, hsn, lines, f.x, f.y, f.z, f.yaw,
                f.pitch, f.phase, f.maxb, f.shad);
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
        while (!$feof(fi)) begin
            n = $fscanf(fi, "%s", op);
            if (n != 1) break;
            case (op)
                "K": begin n = $fscanf(fi, "%h", v); ps2_byte(8'(v)); end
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
                    $fwrite(fo, "C %0d\n", dut.frame_clk);
                end
                default: $fatal(1, "bad script op %s", op);
            endcase
        end
        $fwrite(fo, "L %04x %02x %02x\n", led, an, {dp, cg, cf, ce_, cd, cc, cb, ca});
        $fclose(fo);
        fo = 0;
        $finish;
    end
endmodule
