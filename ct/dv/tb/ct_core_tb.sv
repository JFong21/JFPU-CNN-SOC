// ct_core with ct_udp's side of the interface driven from a file, as ct_udp would: each view's
// header waits its gap, then until the core takes it (go), then its 512 count bytes go in at its
// pace (a byte every 1, 2 or 4 clocks). Outputs (+out=FILE):
//   D scan k cycles                  each scan's done event
//   S views air lost pairs scans     at the end
//   A <256 x 7 hex>                  the accumulator at the end, row y = 0..255 (27-bit two's complement)
//   P <256 hex>                      the display memory at the end, row y
//   N <256 hex>                      the sinogram memory at the end, row r
//   V <640 x 3 hex>                  one whole VGA frame off the pins, after the end (+vga)
// stimulus (+in=FILE):
//   "V gap pace flags view scan cs sn" then the 512 bytes as one hex number
//   "G filt g o ssh vsh w l"   a new configuration, once the core is idle
//   "C filt g o ssh vsh w l"   a new configuration now, between two views (as a 'C' datagram can
//                              arrive in the middle of a scan)
//   "P preset"                 SW[9:8], once the core is idle
//   "W"                        wait until the core is idle
`timescale 1ns/1ps
module ct_core_tb;
    import ct_pkg::*;
    logic clk = 0, rst_n = 1;
    initial #1 rst_n = 0;                // (a falling edge: the asynchronous resets act at once)
    always #10 clk = ~clk;
    logic [31:0] now = 0;
    always @(posedge clk) now <= now + 1;
    cfg_t        cfg = CFG_DEF;
    logic [1:0]  preset = 0;
    logic        hdr_v = 0, go, vin_valid = 0, rb_req = 0, rb_gnt, done_v, busy;
    vhdr_t       hdr = '0;
    logic [7:0]  vin_data = 0;
    logic [15:0] rb_addr = 0, done_scan, done_k, done_port, sps;
    logic signed [WA-1:0] rb_data;
    logic [31:0] done_cyc, done_ip, n_views, n_air, n_lost, n_pairs, n_scans, last_cycles;
    logic [11:0] k;
    logic [3:0]  vga_r, vga_g, vga_b;
    logic        vga_hs, vga_vs;
    ct_core #(.SEC_CYCLES (1 << 30)) dut (.*);

    integer fi, fo, gap, pace, a1, a2, a3, a4, a5, a6, a7, a8, code;
    logic [512*8-1:0] pl;
    bit stim_done = 0;
    task automatic wait_idle();
        int n = 0;
        @(negedge clk);
        while (n < 40) begin
            n = busy ? 0 : n + 1;
            @(negedge clk);
        end
    endtask
    initial begin
        string fin, fout, tag;
        if (!$value$plusargs("in=%s", fin)) fin = "stim.txt";
        if (!$value$plusargs("out=%s", fout)) fout = "out.txt";
        fi = $fopen(fin, "r");
        fo = $fopen(fout, "w");
        repeat (3) @(posedge clk);
        rst_n = 1;
        while (1) begin
            code = $fscanf(fi, "%s", tag);
            if (code != 1) break;
            if (tag == "G") begin
                void'($fscanf(fi, "%d %d %d %d %d %d %d\n", a1, a2, a3, a4, a5, a6, a7));
                wait_idle();
                cfg = '{filt: 2'(a1), g: 16'(a2), o: 16'(a3), ssh: 4'(a4), vsh: 3'(a5), w: 16'(a6), l: 16'(a7)};
            end else if (tag == "C") begin
                void'($fscanf(fi, "%d %d %d %d %d %d %d\n", a1, a2, a3, a4, a5, a6, a7));
                repeat (16) @(negedge clk);     // (ct_udp takes a 'C' datagram's 13 bytes first)
                cfg = '{filt: 2'(a1), g: 16'(a2), o: 16'(a3), ssh: 4'(a4), vsh: 3'(a5), w: 16'(a6), l: 16'(a7)};
            end else if (tag == "P") begin
                void'($fscanf(fi, "%d\n", a1));
                wait_idle();
                preset = 2'(a1);
            end else if (tag == "W") begin
                wait_idle();
            end else begin
                void'($fscanf(fi, "%d %d %d %d %d %d %d\n", gap, pace, a1, a2, a3, a4, a5));
                void'($fscanf(fi, "%h\n", pl));
                repeat (gap) @(negedge clk);
                hdr = '{flags: 8'(a1), view: 16'(a2), scan: 16'(a3), cs: 32'(a4), sn: 32'(a5),
                        ip: 32'hC0A80701, port: 16'd40000};
                hdr_v = 1;
                @(negedge clk);
                while (!go) @(negedge clk);
                hdr_v = 0;
                for (int b = 0; b < 512; b++) begin
                    vin_valid = 1; vin_data = pl[8 * (511 - b) +: 8];
                    @(negedge clk);
                    vin_valid = 0;
                    repeat (pace - 1) @(negedge clk);
                end
            end
        end
        stim_done = 1;
    end

    always @(posedge clk) if (rst_n && done_v)
        $fwrite(fo, "D %0d %0d %0d\n", done_scan, done_k, done_cyc);

    initial begin
        @(posedge stim_done);
        wait_idle();
        repeat (400) @(negedge clk);       // (a text round)
        $display("%0t all done", $time);
        $fwrite(fo, "S %0d %0d %0d %0d %0d\n", n_views, n_air, n_lost, n_pairs, n_scans);
        for (int y = 0; y < 256; y++) begin
            string s = "";
            for (int x = 0; x < 256; x++)
                s = {s, $sformatf("%07h", dut.u_bp.u_acc.mem[{8'(y), 4'(x >> 4)}][WA*(x & 15) +: WA])};
            $fwrite(fo, "A %s\n", s);
        end
        for (int y = 0; y < 256; y++) begin
            string s = "";
            for (int x = 0; x < 256; x++)
                s = {s, $sformatf("%h", dut.u_bp.u_dsp.mem[{8'(y), 4'(x >> 4)}][4*(x & 15) +: 4])};
            $fwrite(fo, "P %s\n", s);
        end
        for (int r = 0; r < 256; r++) begin
            string s = "";
            for (int d = 0; d < 256; d++) s = {s, $sformatf("%h", dut.u_sino.mem[{8'(r), 8'(d)}])};
            $fwrite(fo, "N %s\n", s);
        end
        if ($test$plusargs("vga")) grab_vga();
        $fclose(fo);
        $finish;
    end

    // one VGA frame: pixel x of line L is 2 (144 + x) clocks after line L-1's horizontal sync
    // starts; line L-1's is the (L + 34)th after the vertical sync starts (ct_vga.sv timing)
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
