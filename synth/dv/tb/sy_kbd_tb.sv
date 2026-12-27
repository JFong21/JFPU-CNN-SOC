// sy_ps2 + sy_keys: PS/2 line waveforms in, bytes and events out.
// Stimulus (+STIM), one action per line:
//   "F <byte> <half period ns> <parity flip>"  one frame; parity flip 1 = a bad frame
//   "T <bits> <half period ns>"               a frame cut short after <bits> bits
//   "G <ns>"                                  a low glitch of <ns> on the clock line
//   "D <us>"                                  lines idle for a while
// The keyboard changes data in the middle of the clock's high half, as a real one does.
// Log (+OUT): "Y <byte>" good byte, "X" bad frame, "E <type> <key> <note>" event, at the end
// "O <octave>".
module sy_kbd_tb #(parameter MEM = ".")();
    import sy_pkg::*;
    logic clk = 0, rst_n = 0;
    always #5 clk = !clk;
    logic ps2_clk = 1, ps2_dat = 1;
    logic byte_v, err, ev_v;
    logic [7:0] byte_d;
    logic [2:0] ev_t, octave;
    logic [5:0] ev_k;
    logic [6:0] ev_n;
    sy_ps2 u_ps2 (.clk, .rst_n, .ps2_clk, .ps2_dat, .byte_v, .byte_d, .err);
    sy_keys #(.SCAN_INIT ({MEM, "/sy_scan.hex"}), .KOFS_INIT ({MEM, "/sy_kofs.hex"})) u_keys (
        .clk, .rst_n, .byte_v, .byte_d, .err, .ev_v, .ev_t, .ev_k, .ev_n, .octave);

    int fi, fo, r, a, b, c;
    string sfile, ofile, kind;
    logic [10:0] fr;

    task automatic send(input logic [10:0] f, input int nbits, input int half);
        for (int i = 0; i < nbits; i++) begin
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
        if (!$value$plusargs("STIM=%s", sfile)) $fatal(1, "STIM");
        if (!$value$plusargs("OUT=%s", ofile)) $fatal(1, "OUT");
        fi = $fopen(sfile, "r");
        fo = $fopen(ofile, "w");
        #30 rst_n = 1;
        #1000;
        while ($fscanf(fi, "%s", kind) == 1) begin
            if (kind == "F") begin
                r = $fscanf(fi, "%d %d %d", a, b, c);
                fr = {1'b1, ~(^a[7:0]) ^ c[0], a[7:0], 1'b0};
                send(fr, 11, b);
                #(b * 2 * 1ns);
            end else if (kind == "T") begin
                r = $fscanf(fi, "%d %d", a, b);
                send(11'h7FE, a, b);
            end else if (kind == "G") begin
                r = $fscanf(fi, "%d", a);
                ps2_clk = 0; #(a * 1ns); ps2_clk = 1; #(5us);
            end else begin
                r = $fscanf(fi, "%d", a);
                #(a * 1us);
            end
        end
        #100us;
        $fwrite(fo, "O %0d\n", octave);
        $fclose(fo);
        $finish;
    end

    always @(posedge clk) begin
        if (byte_v) $fwrite(fo, "Y %0d\n", byte_d);
        if (err)    $fwrite(fo, "X\n");
        if (ev_v)   $fwrite(fo, "E %0d %0d %0d\n", ev_t, ev_k, ev_n);
    end
endmodule
