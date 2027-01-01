// ab_core with its sample input driven from a file of 8-bit I/Q pairs (+in=FILE, raw bytes), at a
// pace (+pace=P: 0 = a sample offered every clock, else on about 1 clock in P, random). The core's
// configuration comes from plusargs (+ratio= +hmin= +skip= +chase= +chk= +weak= +lat0= +lon0= +kx=
// +ky= +range=), set before the first sample. +upd=S: after S samples pause, change the map
// (+lat1= +lon1= +kx1= +ky1= +range1=) with cfg_upd, and go on. Outputs (+out=FILE):
//   M n ph corr h long bits(28 hex)     each accepted message as it goes to the tracker
//   K clocks samples                    clocks from reset to the last sample taken (the pace test)
//   S cand skip tries acc0 acc1 acc2 pos cprfail created full rate now wcount   at the end
//   R slot live <rec_t as hex>          the 64 table entries read through the d_ port, at the end
//   C row <80 x 2 hex>                  the character map (attr << 6 | code) after a whole frame
//   T row <448 bits as 112 hex>         the trail bitmap
//   V line of 640 x 3 hex               one whole VGA frame off the pins (+vga)
`timescale 1ns/1ps
module ab_core_tb #(parameter int N0M = 0);
    import ab_pkg::*;
    logic clk = 0, rst_n = 0;
    always #10 clk = ~clk;
    cfg_t          cfg = CFG_DEF;
    logic          cfg_upd = 0;
    logic          smp_valid = 0, smp_ready, smp_zero = 0;
    logic [7:0]    smp_i = 0, smp_q = 0;
    logic          r_push;
    msg_t          r_msg;
    logic          d_req = 0, d_ack, d_live;
    logic [5:0]    d_slot = 0;
    rec_t          d_rec;
    logic [TW-1:0] now;
    logic [3:0]    vga_r, vga_g, vga_b;
    logic          vga_hs, vga_vs;
    logic [NW-1:0] wcount;
    logic [31:0]   n_cand, n_skip, n_tries, n_acc0, n_acc1, n_acc2, n_pos, n_cprfail, n_created, n_full;
    logic [15:0]   rate;
    logic          busy;
    ab_core #(.N0M (N0M)) dut (.*);

    integer fi, fo, pace, v, upd, nsm;
    longint clk_n = 0;
    always @(posedge clk) if (rst_n) clk_n <= clk_n + 1;
    always @(posedge clk)
        if (rst_n && r_push)
            $fwrite(fo, "M %0d %0d %0d %0d %0d %h\n", r_msg.n, r_msg.ph, r_msg.corr, r_msg.h, r_msg.long_m, r_msg.bits);

    // +trace: every sliced bit (D qn qph k bit |v|) and every try's end state
    bit trace;
    initial trace = $test$plusargs("trace");
    always @(posedge clk)
        if (trace && rst_n && dut.u_eng.v_c && dut.u_eng.st == dut.u_eng.S_DEMOD)
            $fwrite(fo, "D %0d %0d %0d %0d %0d\n", dut.u_eng.qn, dut.u_eng.qph, dut.u_eng.k_done, dut.u_eng.bit_c,
                    dut.u_eng.abs_c);

    // +maxclk=N: give up after N clocks, showing where everything is
    initial begin
        int mx;
        if ($value$plusargs("maxclk=%d", mx)) begin
            repeat (mx) @(posedge clk);
            $display("TIMEOUT eng st %0d t %0d k %0d/%0d bn %0d wcount %0d pi %0d fstep %0d trk st %0d cand %0d tries %0d smp_valid %0d ready %0d",
                     dut.u_eng.st, dut.u_eng.t, dut.u_eng.k_done, dut.u_eng.target, dut.u_eng.bn, wcount, dut.u_eng.pi,
                     dut.u_eng.fstep, dut.u_trk.st, n_cand, n_tries, smp_valid, smp_ready);
            $finish;
        end
    end

    function automatic int arg(string name, int def);
        int x;
        if ($value$plusargs({name, "=%d"}, x)) return x;
        return def;
    endfunction

    initial begin
        string fin, fout;
        int ci, cq;
        if (!$value$plusargs("in=%s", fin)) fin = "in.bin";
        if (!$value$plusargs("out=%s", fout)) fout = "out.txt";
        fi = $fopen(fin, "rb");
        fo = $fopen(fout, "w");
        pace = arg("pace", 0);
        upd = arg("upd", -1);
        cfg.ratio = 8'(arg("ratio", 14)); cfg.hmin = 16'(arg("hmin", 240)); cfg.skip_sh = 8'(arg("skip", 1));
        cfg.chase = arg("chase", 1) != 0; cfg.chase_known = arg("chk", 1) != 0; cfg.fix_weak = arg("weak", 1) != 0;
        cfg.lat0 = 32'(arg("lat0", 0)); cfg.lon0 = 32'(arg("lon0", 0));
        cfg.kx = 16'(arg("kx", 0)); cfg.ky = 16'(arg("ky", 0)); cfg.range_nm = 16'(arg("range", 200));
        repeat (3) @(posedge clk);
        rst_n = 1;
        nsm = 0;
        while (1) begin
            if (nsm == upd) begin
                // the map moves: wait for the core to finish what it has, as the model applies
                // set_cfg between two messages
                smp_valid = 0;
                wait_quiet();
                cfg.lat0 = 32'(arg("lat1", 0)); cfg.lon0 = 32'(arg("lon1", 0));
                cfg.kx = 16'(arg("kx1", 0)); cfg.ky = 16'(arg("ky1", 0)); cfg.range_nm = 16'(arg("range1", 200));
                cfg_upd = 1; @(negedge clk); cfg_upd = 0;
            end
            ci = $fgetc(fi);
            if (ci < 0) break;
            cq = $fgetc(fi);
            // offer the sample (on about 1 clock in pace)
            if (pace > 0) while (($urandom % pace) != 0) begin smp_valid = 0; @(negedge clk); end
            smp_valid = 1; smp_i = 8'(ci); smp_q = 8'(cq);
            while (1) begin
                logic rdy;
                #1 rdy = smp_ready;
                @(negedge clk);
                if (rdy) break;
            end
            smp_valid = 0;
            nsm++;
        end
        smp_valid = 0;
        $fwrite(fo, "K %0d %0d\n", clk_n, nsm);
        // the end: the engine may wait for samples that never come (busy then stays up)
        wait_quiet();
        repeat (2000) @(negedge clk);
        $fwrite(fo, "S %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d\n", n_cand, n_skip, n_tries, n_acc0,
                n_acc1, n_acc2, n_pos, n_cprfail, n_created, n_full, rate, now, wcount);
        for (int s = 0; s < NAC; s++) begin
            @(negedge clk); d_slot = 6'(s); d_req = 1;
            while (!d_ack) @(negedge clk);
            $fwrite(fo, "R %0d %0d %h\n", s, d_live, d_rec);
            d_req = 0;
            @(negedge clk);
        end
        // a whole drawer pass after the trail's clear and the last message
        while (dut.t_busy) @(negedge clk);
        while (!(dut.u_disp.vc == 10'd481)) @(negedge clk);
        while (dut.drawing) @(negedge clk);
        for (int r = 0; r < 60; r++) begin
            string s = "";
            for (int c = 0; c < 80; c++) s = {s, $sformatf("%h", dut.u_disp.cm[r * 80 + c])};
            $fwrite(fo, "C %0d %s\n", r, s);
        end
        for (int y = 0; y < MAP_H; y++) begin
            string s = "";
            for (int x = 0; x < MAP_W; x += 4)
                s = {s, $sformatf("%h", {dut.u_disp.tr[y * MAP_W + x], dut.u_disp.tr[y * MAP_W + x + 1],
                                         dut.u_disp.tr[y * MAP_W + x + 2], dut.u_disp.tr[y * MAP_W + x + 3]})};
            $fwrite(fo, "T %0d %s\n", y, s);
        end
        if ($test$plusargs("vga")) grab_vga();
        $fclose(fo);
        $finish;
    end

    // until the engine has done what it can with the samples it has: not busy, or no try started
    // for a while (it waits for samples) and nothing for the tracker
    task automatic wait_quiet();
        int same = 0;
        logic [31:0] last = n_tries;
        while (same < 20000 && (busy || dut.u_trk.st != dut.u_trk.T_IDLE)) begin
            @(negedge clk);
            if (n_tries == last && !dut.a_valid) same++; else begin same = 0; last = n_tries; end
        end
    endtask

    // one VGA frame: pixel x of line L is 2 (144 + x) clocks after line L-1's horizontal sync
    // starts; line L-1's is the (L + 35)th after the vertical sync starts
    task automatic grab_vga();
        logic vs_q, hs_q;
        int nh;
        @(negedge clk);
        vs_q = vga_vs;
        while (!(vs_q && !vga_vs)) begin vs_q = vga_vs; @(negedge clk); end
        nh = 0;
        hs_q = vga_hs;
        while (nh < 34 + 480) begin
            if (hs_q && !vga_hs) begin
                nh++;
                if (nh >= 35) begin
                    string s = "";
                    repeat (2 * 144) @(negedge clk);
                    for (int x = 0; x < 640; x++) begin
                        s = {s, $sformatf("%h%h%h", vga_r, vga_g, vga_b)};
                        @(negedge clk); @(negedge clk);
                    end
                    $fwrite(fo, "V %s\n", s);
                end
            end
            hs_q = vga_hs;
            @(negedge clk);
        end
    endtask
endmodule
