// The whole board top from its pins: PS/2 lines, the UART line and the switches in; the audio pin,
// LEDs and VGA out. Stimulus (+STIM), one action per line, in time order:
//   "K <byte> <half period ns>"  a PS/2 frame           "U <byte>"  a UART byte (115,200 8N1)
//   "W <sw>"  set the switches    "D <us>"  wait          "R <us>"  run this long, then the end
//   "I <us>"  wait until all typed text has been spoken (nothing queued or speaking), then <us>, the end
// At the end: one whole VGA frame off the pins (the next one to start), then stop at a sample tick.
// Logs in +OUT: log.txt  "P <frame> <spd> <f0top> <bt> <n> <tokens...>" a phrase starts,
//                        "A <frame>" an abort is applied, "W <frame> <spd> <f0top>" switches from then, "F <17 tracks>" per frame, "S <smp>" per
//                        sample, "O <byte>" per byte into the front end, "C <op> <ch>" per screen op;
//               pins.txt the audio pin at each modulator step, 32 characters per 48.8 kHz tick;
//               vga.txt  "<x> <y> <rgb hex> <chart write pointer> <x, y from the syncs>" for the 640 x 480 visible pixels; end.txt LEDs, syncs.
module tt_board_tb;
    logic clk = 0;
    always #5 clk = !clk;
    logic rst_n = 0;
    logic [15:0] sw = 0;
    logic ps2_clk = 1, ps2_dat = 1, rx = 1;
    logic [15:0] led;
    logic [7:0] an;
    logic ca, cb, cc, cd, ce, cf, cg, dp, aud_sd, hs, vs;
    logic [3:0] r, g, b;
    wire  aud_pin;
    pullup (aud_pin);

    nexys_a7_tts_top dut (
        .CLK100MHZ (clk), .CPU_RESETN (rst_n), .SW (sw), .LED (led), .PS2_CLK (ps2_clk),
        .PS2_DATA (ps2_dat), .UART_TXD_IN (rx), .AUD_PWM (aud_pin), .AUD_SD (aud_sd), .CA (ca), .CB (cb),
        .CC (cc), .CD (cd), .CE (ce), .CF (cf), .CG (cg), .DP (dp), .AN (an), .VGA_R (r), .VGA_G (g),
        .VGA_B (b), .VGA_HS (hs), .VGA_VS (vs));

    int fi, fo, fp, fv, fe, rr, a, bb, nfs = 0, npix = 0, nvs = 0, nhs = 0;
    string sdir, kind, bits;
    logic [10:0] fr;
    logic [11:0] sw_seen = '1;
    logic ds_q = 0;
    logic hs_q = 1, vs_q = 1, grab = 0, grabbing = 0;

    task automatic ps2(input logic [7:0] d, input int half);
        logic [10:0] f;
        f = {1'b1, ~(^d), d, 1'b0};
        for (int i = 0; i < 11; i++) begin
            #(half / 2 * 1ns);
            ps2_dat = f[i];
            #(half / 2 * 1ns);
            ps2_clk = 0;
            #(half * 1ns);
            ps2_clk = 1;
        end
        #(half * 1ns);
        ps2_dat = 1;
        #(half * 2 * 1ns);
    endtask

    task automatic uart(input logic [7:0] d);
        logic [9:0] f;
        f = {1'b1, d, 1'b0};
        for (int i = 0; i < 10; i++) begin
            rx = f[i];
            #(8680ns);
        end
    endtask

    initial begin
        if (!$value$plusargs("STIM=%s", kind)) $fatal(1, "STIM");
        fi = $fopen(kind, "r");
        if (!$value$plusargs("OUT=%s", sdir)) $fatal(1, "OUT");
        fo = $fopen({sdir, "/log.txt"}, "w");
        fp = $fopen({sdir, "/pins.txt"}, "w");
        #33 rst_n = 1;
        while ($fscanf(fi, "%s", kind) == 1) begin
            if (kind == "K") begin
                rr = $fscanf(fi, "%d %d", a, bb);
                ps2(8'(a), bb);
            end else if (kind == "U") begin
                rr = $fscanf(fi, "%d", a);
                uart(8'(a));
            end else if (kind == "W") begin
                rr = $fscanf(fi, "%d", a);
                sw = 16'(a);
            end else if (kind == "D") begin
                rr = $fscanf(fi, "%d", a);
                #(a * 1us);
            end else if (kind == "I") begin          // until everything typed has been said, then <us>
                rr = $fscanf(fi, "%d", a);
                #(100us);
                wait (!dut.u_core.busy && !dut.u_core.q_v && !dut.u_core.o_v &&
                      dut.u_core.u_front.st == dut.u_core.u_front.S_IDLE);
                #(a * 1us);
                break;
            end else begin
                rr = $fscanf(fi, "%d", a);
                #(a * 1us);
                break;
            end
        end
        fv = $fopen({sdir, "/vga.txt"}, "w");
        grab = 1;
        wait (grabbing);
        wait (!grabbing);
        $fclose(fv);
        @(posedge clk iff dut.u_core.tick);
        #1;
        fe = $fopen({sdir, "/end.txt"}, "w");
        $fwrite(fe, "L %0d\nV %0d %0d\nN %0d\nX %0d\n", led, nvs, nhs, nfs, vga_err);
        for (int q = 0; q < 640; q++) $fwrite(fe, "H%0d %0d\n", q, dut.u_core.u_vga.chart[q]);
        $fclose(fe);
        $fclose(fo);
        $fclose(fp);
        $finish;
    end

    // a whole frame, from pixel (0, 0). The pins change at a pixel enable (ce) and show the pixel whose
    // addresses were taken at the enable before: its chart column came from the write pointer then.
    logic ce_q = 0;
    int   w_e = 0, w_prev = 0;
    // The syncs, from the pins alone: hx counts pixels since HS fell (HS falls 656 pixels into a line:
    // 640 + 16 front porch), vl lines since VS fell (at the start of line 490). From them a monitor's
    // idea of the pixel (hx - 144, vl - 35); vga_err counts any period, pulse width or VS/HS alignment
    // that isn't 640x480 at 60 Hz (800 x 525, HS 96, VS 2 lines), a visible pixel where the syncs put
    // blanking (or the reverse), and colour during blanking.
    int   hx = -1, vl = -1, vga_err = 0, sx, sy;
    logic phs = 1, pvs = 1;
    always @(posedge clk) begin
        #3;
        if (ce_q && rst_n) begin
            if (phs && !hs) begin
                if (hx >= 0 && hx != 799) vga_err++;
                hx = 0;
            end else if (hx >= 0) hx++;
            if (!phs && hs && hx != 96) vga_err++;
            if (pvs && !vs) begin
                if (hx != 144 || (vl >= 0 && !(vl == 524 && hx == 144))) vga_err++;
                vl = 0;
            end else if (vl >= 0 && hx == 144) vl++;
            if (!pvs && vs && !(vl == 2 && hx == 144)) vga_err++;
            phs = hs; pvs = vs;
            sx = hx - 144; sy = vl - 35;
            if (hx >= 0 && vl >= 0) begin
                if ((sx >= 0 && sx < 640 && sy >= 0 && sy < 480) != dut.u_core.px_de) vga_err++;
                if (!(sx >= 0 && sx < 640 && sy >= 0 && sy < 480) && {r, g, b} != 12'd0) vga_err++;
            end
        end
        if (ce_q) begin
            if (grab && !grabbing && dut.u_core.px_de && dut.u_core.px_x == 0 && dut.u_core.px_y == 0)
                grabbing = 1;
            if (grabbing && dut.u_core.px_de) begin
                $fwrite(fv, "%0d %0d %h %0d %0d %0d\n", dut.u_core.px_x, dut.u_core.px_y, {r, g, b}, w_prev,
                        sx, sy);
                npix++;
                if (npix == 640 * 480) grabbing = 0;
            end
            w_prev = w_e;
        end
        if (dut.u_core.u_vga.ce) w_e = int'(dut.u_core.u_vga.wptr);
        ce_q = dut.u_core.u_vga.ce;
    end

    always @(posedge clk) begin
        #2;
        if (rst_n) begin                            // (outputs are random before the first reset edge)
        ds_q <= dut.u_core.ds_stb;                  // the pin changes at the clock after the step
        if (ds_q) begin
            bits = {bits, aud_pin === 1'b0 ? "0" : "1"};
            if (bits.len() == 32) begin $fwrite(fp, "%s\n", bits); bits = ""; end
        end
        if (dut.u_core.fstep) nfs++;
        if (dut.u_core.u_pros.st == dut.u_core.u_pros.P_CHK) begin
            if (dut.u_core.u_pros.abort_q) $fwrite(fo, "A %0d\n", nfs - 1);
            if ({dut.u_core.spd, dut.u_core.f0top} != sw_seen) begin
                sw_seen = {dut.u_core.spd, dut.u_core.f0top};
                $fwrite(fo, "W %0d %0d %0d\n", nfs - 1, dut.u_core.spd, dut.u_core.f0top);
            end
        end
        if (dut.u_core.u_pros.q_pop) begin
            $fwrite(fo, "P %0d %0d %0d %0d %0d", nfs - 1, dut.u_core.u_pros.spd, dut.u_core.u_pros.f0top,
                    dut.u_core.q_bt, dut.u_core.q_len);
            for (int j = 0; j < int'(dut.u_core.q_len); j++)
                $fwrite(fo, " %0d", dut.u_core.u_front.pram[9'(int'(dut.u_core.q_start) + j)]);
            $fwrite(fo, "\n");
        end
        if (dut.u_core.fdone) begin
            fr = 0;
            $fwrite(fo, "F %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d\n",
                    dut.u_core.fr.av, dut.u_core.fr.ah, dut.u_core.fr.af, dut.u_core.fr.f1, dut.u_core.fr.f2,
                    dut.u_core.fr.f3, dut.u_core.fr.b1, dut.u_core.fr.b2, dut.u_core.fr.b3, dut.u_core.fr.fz,
                    dut.u_core.fr.a2, dut.u_core.fr.a3, dut.u_core.fr.a4, dut.u_core.fr.a5, dut.u_core.fr.a6,
                    dut.u_core.fr.ab, dut.u_core.fr.f0);
        end
        if (dut.u_core.smp_v) $fwrite(fo, "S %0d\n", dut.u_core.smp);
        if (dut.u_core.o_take) $fwrite(fo, "O %0d\n", dut.u_core.o_d);
        if (dut.u_core.c_v && dut.u_core.c_rdy) $fwrite(fo, "C %0d %0d\n", dut.u_core.c_op, dut.u_core.c_ch);
        hs_q <= hs; vs_q <= vs;
        if (hs_q && !hs) nhs++;
        if (vs_q && !vs) nvs++;
        end
    end
endmodule
