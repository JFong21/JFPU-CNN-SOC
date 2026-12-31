// ld_core with ld_udp's side of the interface driven from a file, as the stack would: each
// codeword waits its gap, then until a bank is free (can_load), then its 972 value bytes go in
// at its pace (a byte every 1, 2 or 4 clocks). Outputs (+out=FILE):
//   D iters conv cycles          each decoded codeword (in order)
//   S n_cw n_unconv n_iters n_fixed n_tcw n_tbits n_raw n_dec n_cwerr   at the end
//   P raw dec                    the pictures, 76,800 lines of two 12-bit hex pixels (+pics)
//   V line of 640 x 3 hex        one whole VGA frame off the pins, after the end (+vga)
// stimulus (+in=FILE): "C gap pace rate maxit test cw seq" then the 972 bytes as one hex number
// (the first byte the most significant).
`timescale 1ns/1ps
module ld_core_tb;
    import ld_pkg::*;
    logic clk = 0, rst_n = 0;
    always #10 clk = ~clk;
    logic        can_load, vin_valid = 0, vin_sop = 0, vin_test = 0;
    logic [7:0]  vin_data = 0;
    logic [1:0]  vin_rate = 0;
    logic [6:0]  vin_maxit = 1;
    logic [15:0] vin_cw = 0, vin_seq = 0;
    logic [31:0] n_bad = 32'd3;
    logic [3:0]  vga_r, vga_g, vga_b;
    logic        vga_hs, vga_vs, busy, dbg_done, dbg_conv;
    logic [6:0]  dbg_iters;
    logic [31:0] n_cw, n_unconv, n_iters, n_fixed, n_tcw, n_raw_err, n_dec_err, n_cw_err;
    logic [39:0] n_tbits;
    logic [19:0] last_cycles;
    logic [15:0] cw_sec;
    ld_core #(.SEC_CYCLES (100_000)) dut (.*);

    integer fi, fo, gap, pace, r_i, m_i, t_i, c_i, s_i, nsent;
    logic [CW_BYTES*8-1:0] pl;
    bit stim_done = 0;
    initial begin
        string fin, fout;
        if (!$value$plusargs("in=%s", fin)) fin = "stim.txt";
        if (!$value$plusargs("out=%s", fout)) fout = "out.txt";
        fi = $fopen(fin, "r");
        fo = $fopen(fout, "w");
        nsent = 0;
        repeat (3) @(posedge clk);
        rst_n = 1;
        while ($fscanf(fi, "C %d %d %d %d %d %d %d\n", gap, pace, r_i, m_i, t_i, c_i, s_i) == 7) begin
            void'($fscanf(fi, "%h\n", pl));
            repeat (gap) @(negedge clk);
            while (!can_load) @(negedge clk);
            for (int b = 0; b < CW_BYTES; b++) begin
                vin_valid = 1; vin_data = pl[8 * (CW_BYTES - 1 - b) +: 8]; vin_sop = b == 0;
                if (b == 0) begin
                    vin_rate = 2'(r_i); vin_maxit = 7'(m_i); vin_test = t_i[0]; vin_cw = 16'(c_i); vin_seq = 16'(s_i);
                end
                @(negedge clk);
                vin_valid = 0; vin_sop = 0;
                repeat (pace - 1) @(negedge clk);
            end
            nsent++;
        end
        stim_done = 1;
    end

    // decoded codewords; each second's counters (once the divider is done)
    always @(negedge clk) if (rst_n && dut.sec == 50)
        $fwrite(fo, "A %0d %0d %0d %0d\n", dut.c0, dut.i0, cw_sec, dut.avg10);
    always @(negedge clk) if (rst_n && dbg_done) $fwrite(fo, "D %0d %0d %0d\n", dbg_iters, dbg_conv, last_cycles);

    initial begin
        @(posedge stim_done);
        while (n_cw < 32'(nsent) && !(busy == 0 && !dut.u_ctl.loading && dut.u_ctl.bfull == 0 && dut.u_ctl.sfull == 0 &&
               dut.u_out.st == 0 && n_cw != 0)) @(negedge clk);
        repeat (10) @(negedge clk);
        $fwrite(fo, "S %0d %0d %0d %0d %0d %0d %0d %0d %0d\n", n_cw, n_unconv, n_iters, n_fixed, n_tcw, n_tbits,
                n_raw_err, n_dec_err, n_cw_err);
        if ($test$plusargs("pics"))
            for (int i = 0; i < 320 * 240; i++)
                $fwrite(fo, "P %h %h\n", {dut.u_fb.r0[i], dut.u_fb.r1[i]}, {dut.u_fb.d0[i], dut.u_fb.d1[i]});
        if ($test$plusargs("vga")) grab_vga();
        $fclose(fo);
        $finish;
    end

    // one VGA frame: pixel x of line L is 2 (144 + x) clocks after line L-1's horizontal sync
    // starts; line L-1's is the (L + 34)th after the vertical sync starts (ld_vga.sv timing)
    task automatic grab_vga();
        logic hs_q, vs_q;
        int n;
        string s;
        // wait for two vertical syncs (the counters' text settles)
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
