// The whole board top from its pins: the keyboard's PS/2 lines and the switches in; the audio
// pin, LEDs, 7-segment display and VGA sync out.
// Stimulus (+STIM), one action per line, in time order:
//   "F <byte> <half period ns> <parity flip>"  a PS/2 frame (as sy_kbd_tb)
//   "D <us>"                                   wait
//   "W <sw>"                                   set the switches
//   "R <us>"                                   run this long after the last action, then stop
// Logs (in +OUT dir): log.txt with "W <sample> <sw>" (switches the engine latched, when they
// change), "T <sample> <type> <key> <note>" (event applied), "S <smp>" per sample;
// pins.txt: the audio pin at each modulator step, 32 characters per sample period;
// end.txt: "L <leds>", "V <vsyncs> <hsyncs>", "G <digit> <seg+dp pattern>" for the 8 digits.
module sy_board_tb #(parameter MEM = ".", parameter SPMEM = ".")();
    logic clk = 0;
    always #5 clk = !clk;
    logic rst_n = 0;
    logic [15:0] sw = 0;
    logic ps2_clk = 1, ps2_dat = 1;
    logic [15:0] led;
    logic [7:0] an;
    logic ca, cb, cc, cd, ce, cf, cg, dp, aud_sd, hs, vs;
    logic [3:0] r, g, b;
    wire  aud_pin;
    pullup (aud_pin);

    nexys_a7_synth_top #(
        .NOTE_INIT ({MEM, "/sy_note.hex"}), .SINE_INIT ({MEM, "/sy_sine.hex"}),
        .SCAN_INIT ({MEM, "/sy_scan.hex"}), .KOFS_INIT ({MEM, "/sy_kofs.hex"}),
        .HANN_INIT ({SPMEM, "/sp_hann.hex"}), .TW_INIT ({SPMEM, "/sp_twiddle.hex"}),
        .CMAP_INIT ({SPMEM, "/sp_cmap.hex"}), .SEG_REF (10)) dut (
        .CLK100MHZ (clk), .CPU_RESETN (rst_n), .SW (sw), .LED (led), .PS2_CLK (ps2_clk),
        .PS2_DATA (ps2_dat), .AUD_PWM (aud_pin), .AUD_SD (aud_sd), .CA (ca), .CB (cb), .CC (cc),
        .CD (cd), .CE (ce), .CF (cf), .CG (cg), .DP (dp), .AN (an), .VGA_R (r), .VGA_G (g),
        .VGA_B (b), .VGA_HS (hs), .VGA_VS (vs));

    int fi, fo, fp, fe, rr, a, bb, c;
    string sdir, kind, bits;
    logic [10:0] fr;
    int t = 0, nvs = 0, nhs = 0;
    logic [15:0] sw_seen = 16'hFFFF;
    logic [7:0] digit [8];
    logic hs_q = 1, vs_q = 1, ds_q = 0;

    task automatic send(input logic [10:0] f, input int half);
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
    endtask

    initial begin
        if (!$value$plusargs("STIM=%s", kind)) $fatal(1, "STIM");
        fi = $fopen(kind, "r");
        if (!$value$plusargs("OUT=%s", sdir)) $fatal(1, "OUT");
        fo = $fopen({sdir, "/log.txt"}, "w");
        fp = $fopen({sdir, "/pins.txt"}, "w");
        #33 rst_n = 1;
        while ($fscanf(fi, "%s", kind) == 1) begin
            if (kind == "F") begin
                rr = $fscanf(fi, "%d %d %d", a, bb, c);
                fr = {1'b1, ~(^a[7:0]) ^ c[0], a[7:0], 1'b0};
                send(fr, bb);
                #(bb * 2 * 1ns);
            end else if (kind == "W") begin
                rr = $fscanf(fi, "%d", a);
                sw = 16'(a);
            end else if (kind == "D") begin
                rr = $fscanf(fi, "%d", a);
                #(a * 1us);
            end else begin
                rr = $fscanf(fi, "%d", a);
                #(a * 1us);
                break;
            end
        end
        // finish at a period boundary so pins.txt has whole lines
        @(posedge clk iff dut.u_core.tick);
        #1;
        fe = $fopen({sdir, "/end.txt"}, "w");
        $fwrite(fe, "L %0d\nV %0d %0d\n", led, nvs, nhs);
        for (int i = 0; i < 8; i++) $fwrite(fe, "G %0d %0d\n", i, digit[i]);
        $fclose(fe);
        $fclose(fo);
        $fclose(fp);
        $finish;
    end

    always @(posedge clk) begin
        #2;
        ds_q <= dut.u_core.ds_stb;
        if (ds_q) begin
            bits = {bits, aud_pin === 1'b0 ? "0" : "1"};
            if (bits.len() == 32) begin $fwrite(fp, "%s\n", bits); bits = ""; end
        end
        if (dut.u_core.tick) begin
            if (dut.u_core.sw !== sw_seen) begin
                sw_seen = dut.u_core.sw;
                $fwrite(fo, "W %0d %0d\n", t, sw_seen);
            end
        end
        if (dut.u_core.u_eng.ev_take)
            $fwrite(fo, "T %0d %0d %0d %0d\n", t - 1, dut.u_core.u_eng.et, dut.u_core.u_eng.ek,
                    dut.u_core.u_eng.en);
        if (dut.u_core.smp_v) $fwrite(fo, "S %0d\n", dut.u_core.smp);
        if (dut.u_core.tick) t++;
        hs_q <= hs; vs_q <= vs;
        if (hs_q && !hs) nhs++;
        if (vs_q && !vs) nvs++;
        for (int i = 0; i < 8; i++) if (an == ~(8'd1 << i)) digit[i] = ~{dp, cg, cf, ce, cd, cc, cb, ca};
    end
endmodule
