// sl_core with sl_udp's side of the interface driven from a file, as the network side would: the
// two range buffers, the headers, the reset and map-read handshakes. Stimulus (+in=FILE), one
// command a line:
//   C k step lxy lth locc lfree lmax rmin rmax match map sx sy sth   the configuration, once the
//                                                scans before it are done (the core takes it at
//                                                the next scan or reset)
//   R                                            clear the map, restart (waits for clr_done)
//   S seq ox oy oth n a0 da r0 .. r(n-1)          a scan into the free buffer (decimal; waits for one)
//   W                                            wait until the core is idle, no scan waiting
//   M                                            read the whole map through the map-read port
//   O                                            dump the overlay layers (from the memories)
//   V                                            one VGA frame off the pins (after the text settles)
// Output (+out=FILE):
//   P seq x y th drx dry drth score dx dy k used clocks     each scan's result, as it finishes
//   M <row> <512 cells, 2 hex each>                          the map, rows 0..511
//   O <layer> <count> then the set cells' y*512+x, in order
//   V <640 x 3 hex>                                          a VGA line, 480 of them
//   Q <16 counters>                                          at the end
`timescale 1ns/1ps
module sl_core_tb;
    import sl_pkg::*;
    logic clk = 0, rst_n = 0;
    always #10 clk = ~clk;

    cfg_t         cfg = CFG_DEF;
    logic         scan_rdy = 0, scan_buf = 0, scan_take, scan_done, clr_req = 0, clr_done;
    hdr_t         scan_hdr = '0;
    res_t         res;
    logic [10:0]  rr_addr;
    logic [15:0]  rr_data;
    logic         mr_req = 0, mr_gnt;
    logic [11:0]  mr_addr = 0;
    logic [255:0] mr_rd0, mr_rd1;
    logic [31:0]  n_drop = 0;
    logic [3:0]   vga_r, vga_g, vga_b;
    logic         vga_hs, vga_vs, busy;
    logic [31:0]  stv [16];
    sl_core dut (.*);

    // the range buffers (sl_udp's RAM)
    logic [15:0] rmem [2048];
    always_ff @(posedge clk) rr_data <= rmem[rr_addr];

    integer fi, fo, code, a [16], n_scans = 0, n_done = 0;
    logic   full [2];
    hdr_t   hq [2];
    logic   qhead = 0;                   // the buffer the core takes next
    initial begin full[0] = 0; full[1] = 0; end

    always @(posedge clk) if (rst_n && scan_done) begin
        $fwrite(fo, "P %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d\n", res.seq, res.x, res.y, res.th,
                res.drx, res.dry, res.drth, res.score, $signed(res.dx), $signed(res.dy), $signed(res.k), res.used,
                res.clocks);
        n_done++;
    end

    // hand the buffers to the core in order
    logic cur = 0;                        // the buffer the core is working on
    always @(negedge clk) begin
        if (scan_take) begin scan_rdy = 0; end
        if (scan_done) full[cur] = 0;
        if (!scan_rdy && !busy && full[qhead] && !scan_take) begin
            scan_rdy = 1; scan_buf = qhead; scan_hdr = hq[qhead]; cur = qhead; qhead = !qhead;
        end
    end

    task automatic wait_idle();
        @(negedge clk);
        while (busy || scan_rdy || full[0] || full[1] || dut.u_text.run || dut.u_text.pend) @(negedge clk);
        repeat (4) @(negedge clk);
    endtask

    initial begin
        string fin, fout, tag;
        int wb;
        if (!$value$plusargs("in=%s", fin)) fin = "stim.txt";
        if (!$value$plusargs("out=%s", fout)) fout = "out.txt";
        fi = $fopen(fin, "r");
        fo = $fopen(fout, "w");
        repeat (3) @(posedge clk);
        rst_n = 1;
        @(posedge clr_done);                      // the power-up clear
        wb = 0;
        while (1) begin
            code = $fscanf(fi, "%s", tag);
            if (code != 1) break;
            if (tag == "C") begin
                wait_idle();                      // (scans already sent keep the old one)
                for (int i = 0; i < 16; i++) void'($fscanf(fi, "%d", a[i]));
                cfg = '{k: 4'(a[0]), step: 16'(a[1]), lxy: 8'(a[2]), lth: 8'(a[3]), locc: 7'(a[4]), lfree: 7'(a[5]),
                        lmax: 7'(a[6]), rmin: 16'(a[7]), rmax: 16'(a[8]), match: a[9][0], map: a[10][0],
                        sx: 17'(a[11]), sy: 17'(a[12]), sth: 16'(a[13]), gap: 8'(a[14]),
                        ldyn: 7'(a[15])};
            end else if (tag == "R") begin
                wait_idle();
                @(negedge clk); clr_req = 1; @(negedge clk); clr_req = 0;
                @(posedge clr_done);
            end else if (tag == "S") begin
                hdr_t hh;
                int n;
                for (int i = 0; i < 7; i++) void'($fscanf(fi, "%d", a[i]));
                n = a[4];
                @(negedge clk);
                while (full[wb]) @(negedge clk);
                for (int i = 0; i < n; i++) begin
                    int r;
                    void'($fscanf(fi, "%d", r));
                    rmem[{wb[0], 10'(i)}] = 16'(r);
                end
                hh = '{seq: 32'(a[0]), ox: 32'(a[1]), oy: 32'(a[2]), oth: 16'(a[3]), n: 10'(n), a0: 16'(a[5]),
                       da: 16'(a[6])};
                hq[wb] = hh;
                full[wb] = 1;
                wb = 1 - wb;
                n_scans++;
            end else if (tag == "W") begin
                wait_idle();
            end else if (tag == "M") begin
                wait_idle();
                dump_map();
            end else if (tag == "O") begin
                wait_idle();
                for (int l = 0; l < 3; l++) begin
                    int cnt = 0;
                    string s = "";
                    for (int i = 0; i < 262144; i++) begin
                        logic bit_v;
                        case (l)
                            0: bit_v = dut.g_ov[0].u_ov.mem[i][0];
                            1: bit_v = dut.g_ov[1].u_ov.mem[i][0];
                            default: bit_v = dut.g_ov[2].u_ov.mem[i][0];
                        endcase
                        if (bit_v) begin s = {s, $sformatf(" %0d", i)}; cnt++; end
                    end
                    $fwrite(fo, "O %0d %0d%s\n", l, cnt, s);
                end
            end else if (tag == "V") begin
                wait_idle();
                grab_vga();
            end
        end
        wait_idle();
        $fwrite(fo, "Q");
        for (int i = 0; i < 16; i++) $fwrite(fo, " %0d", stv[i]);
        $fwrite(fo, "\n");
        $fclose(fo);
        $finish;
    end

    // the map through the map-read port: rows of 16 words, word w in bank w[0] at {row, w[3:1]}
    task automatic dump_map();
        logic [255:0] w0, w1;
        @(negedge clk); mr_req = 1;
        while (!mr_gnt) @(negedge clk);
        for (int r = 0; r < 512; r++) begin
            string s = "";
            for (int w = 0; w < 8; w++) begin
                mr_addr = {9'(r), 3'(w)};
                @(negedge clk);
                w0 = mr_rd0; w1 = mr_rd1;
                for (int i = 0; i < 32; i++) s = {s, $sformatf("%02h", w0[8 * i +: 8])};
                for (int i = 0; i < 32; i++) s = {s, $sformatf("%02h", w1[8 * i +: 8])};
            end
            $fwrite(fo, "M %0d %s\n", r, s);
        end
        mr_req = 0;
        @(negedge clk);
    endtask

    // one VGA frame: pixel x of line L is 2 (144 + x) clocks after line L-1's horizontal sync
    // starts; line L-1's is the (L + 34)th after the vertical sync starts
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
