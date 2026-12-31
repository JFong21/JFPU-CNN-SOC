// rd_core with rd_udp's side of the interface driven from a file, as the stack would: each chirp
// waits its gap, then until the core can take a chirp (can_load), then its 1024 sample bytes go in
// at its pace (a byte every 1, 2 or 4 clocks). Outputs (+out=FILE):
//   T frame n total cycles       each frame's targets reply (rep_go), then n lines
//   E r d l snr                  the listed targets, read from the target list memory
//   S frames targets cut lost    at the end
//   L <256 x 4 hex>              the log map words at the end, row d = 0..127 (+lmap)
//   V line of 640 x 3 hex        one whole VGA frame off the pins, after the end (+vga)
// stimulus (+in=FILE): "G thr_d thr_r rmin notch go dfloor dshift" sets the configuration (once
// the core can take a chirp: the frame before has taken the old one);
// "C gap pace chirp frame" then the 1024 bytes as one hex number (the first byte the most significant).
`timescale 1ns/1ps
module rd_core_tb;
    import rd_pkg::*;
    logic clk = 0, rst_n = 0;
    always #10 clk = ~clk;
    logic        vin_valid = 0, vin_sop = 0, can_load;
    logic [7:0]  vin_data = 0;
    logic [6:0]  vin_chirp = 0;
    logic [15:0] vin_frame = 0;
    cfg_t        cfg = CFG_DEF;
    logic        rep_go, rep_bank, busy;
    logic [7:0]  rep_n, tl_raddr = 0;
    logic [15:0] rep_frame, rep_total, fps;
    logic [31:0] rep_cycles, n_frames, n_targets, n_cut, n_lost, last_cycles;
    det_t        tl_rd;
    logic [3:0]  vga_r, vga_g, vga_b;
    logic        vga_hs, vga_vs;
    rd_core #(.SEC_CYCLES (1 << 30)) dut (.*);

    integer fi, fo, gap, pace, ch_i, fr_i, a1, a2, a3, a4, a5, a6, a7, code, nsent;
    logic [1024*8-1:0] pl;
    bit stim_done = 0;
    initial begin
        string fin, fout, tag;
        if (!$value$plusargs("in=%s", fin)) fin = "stim.txt";
        if (!$value$plusargs("out=%s", fout)) fout = "out.txt";
        fi = $fopen(fin, "r");
        fo = $fopen(fout, "w");
        nsent = 0;
        repeat (3) @(posedge clk);
        rst_n = 1;
        while (1) begin
            code = $fscanf(fi, "%s", tag);
            if (code != 1) break;
            if (tag == "G") begin
                void'($fscanf(fi, "%d %d %d %d %d %d %d\n", a1, a2, a3, a4, a5, a6, a7));
                // (after the last frame's Doppler pass took its configuration)
                @(negedge clk);
                while (!can_load) @(negedge clk);
                cfg = '{thr_d: 16'(a1), thr_r: 16'(a2), rmin: 8'(a3), notch: 8'(a4), go: a5[0], dfloor: 16'(a6),
                        dshift: 3'(a7)};
            end else begin
                void'($fscanf(fi, "%d %d %d %d\n", gap, pace, ch_i, fr_i));
                void'($fscanf(fi, "%h\n", pl));
                repeat (gap) @(negedge clk);
                while (!can_load) @(negedge clk);
                for (int b = 0; b < 1024; b++) begin
                    vin_valid = 1; vin_data = pl[8 * (1023 - b) +: 8]; vin_sop = b == 0;
                    vin_chirp = 7'(ch_i); vin_frame = 16'(fr_i);
                    @(negedge clk);
                    vin_valid = 0; vin_sop = 0;
                    repeat (pace - 1) @(negedge clk);
                end
                nsent++;
            end
        end
        stim_done = 1;
    end

    always @(posedge clk) if (rst_n && rep_go) begin
        $fwrite(fo, "T %0d %0d %0d %0d\n", rep_frame, rep_n, rep_total, rep_cycles);
        for (int i = 0; i < int'(rep_n); i++) begin
            automatic det_t t = det_t'(dut.u_tl.mem[{rep_bank, 7'(i)}]);
            $fwrite(fo, "E %0d %0d %0d %0d\n", t.r, t.d, t.l, t.snr);
        end
    end

    initial begin
        @(posedge stim_done);
        repeat (20) @(negedge clk);
        $display("%0t stim done: busy %0d idle %0d freq %0d", $time, busy, dut.r_idle, dut.f_req);
        while (busy || !dut.r_idle || dut.f_req || dut.u_text.busy) @(negedge clk);
        $display("%0t all done", $time);
        repeat (10) @(negedge clk);
        $fwrite(fo, "S %0d %0d %0d %0d\n", n_frames, n_targets, n_cut, n_lost);
        if ($test$plusargs("lmap"))
            for (int d = 0; d < 128; d++) begin
                string s = "";
                for (int r = 0; r < 256; r++) s = {s, $sformatf("%04h", dut.u_lm.mem[{7'(d), 8'(r)}])};
                $fwrite(fo, "L %s\n", s);
            end
        if ($test$plusargs("vga")) grab_vga();
        $fclose(fo);
        $finish;
    end

    // one VGA frame: pixel x of line L is 2 (144 + x) clocks after line L-1's horizontal sync
    // starts; line L-1's is the (L + 34)th after the vertical sync starts (rd_vga.sv timing)
    task automatic grab_vga();
        logic hs_q, vs_q;
        int n;
        string s;
        repeat (2) begin
            vs_q = vga_vs;
            @(negedge clk);
            while (!(vs_q && !vga_vs)) begin vs_q = vga_vs; @(negedge clk); end
        end
        n = 0;
        hs_q = vga_hs;
        while (n < 480 + 34) begin
            @(negedge clk);
            if (hs_q && !vga_hs) begin
                if (n >= 34) begin
                    s = "";
                    repeat (2 * 144) @(negedge clk);
                    for (int x = 0; x < 640; x++) begin
                        s = {s, $sformatf("%h%h%h", vga_r, vga_g, vga_b)};
                        repeat (2) @(negedge clk);
                    end
                    $fwrite(fo, "V %s\n", s);
                end
                n++;
            end
            hs_q = vga_hs;
        end
    endtask
endmodule
