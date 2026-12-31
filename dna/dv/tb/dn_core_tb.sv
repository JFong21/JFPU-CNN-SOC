// dn_core alone (the engine clock domain): datagrams from a file in, answers to a file out,
// and the VGA picture at the end.
//   +in=<file>   lines "D <pace> <hex>": a datagram as dn_udp delivers it (sender IP, port, then
//                the payload), one byte every <pace> clocks; "Q": wait until the engine is idle,
//                its answers are out and the FIFO is empty
//   +out=<file>  "R <hex>" for each answer (destination IP, port, payload); at the end "K <cps>"
//                (the cells-per-second value on the screen) and the picture: 480 lines "V <hex>",
//                640 pixels of 3 hex digits
//   +frame       capture the picture (two frames' time)
`timescale 1ns/1ps
module dn_core_tb;
    parameter int REF_AW = 16;
    logic clk = 1'b0, rst_n = 1'b0;
    always #5 clk = !clk;
    logic       r_valid, r_pop, w_push, w_full, done_t, vga_hs, vga_vs, busy;
    logic [9:0] r_data;
    logic [8:0] w_data;
    logic [3:0] vga_r, vga_g, vga_b;
    logic [31:0] n_query, n_good, last_clocks;
    logic [11:0] last_score;
    dn_core #(.REF_AW (REF_AW), .SEC_CYCLES (1_000_000)) dut (
        .clk, .rst_n, .r_valid, .r_data, .r_pop, .w_push, .w_data, .w_full, .done_t,
        .ext_wait (32'h1234), .ext_stack (32'h00050006), .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs,
        .busy, .n_query, .n_good, .last_clocks, .last_score
    );
    int cyc = 0;
    always @(posedge clk) cyc <= cyc + 1;

    // ---- the receive FIFO: entries the test feeds, shown ahead ------------------------------------------
    logic [9:0] fifo [$];
    assign r_valid = fifo.size() != 0 && gate;
    assign r_data  = fifo.size() != 0 ? fifo[0] : 10'd0;
    logic gate = 1'b1;
    always @(posedge clk) if (r_pop && fifo.size() != 0) void'(fifo.pop_front());

    // ---- answers ------------------------------------------------------------------------------------------
    int fo;
    byte unsigned ob [$];
    assign w_full = 1'b0;
    logic dt_q = 1'b0;
    int n_ans = 0, n_tog = 0;
    always @(posedge clk) begin
        if (w_push) begin
            ob.push_back(w_data[7:0]);
            if (w_data[8]) begin
                string s = "R ";
                foreach (ob[i]) s = {s, $sformatf("%02x", ob[i])};
                $fdisplay(fo, "%s", s);
                ob.delete();
                n_ans++;
            end
        end
        dt_q <= done_t;
        if (done_t != dt_q) n_tog++;
    end

    // ---- the picture ----------------------------------------------------------------------------------------
    logic [11:0] frame [480][640];
    logic [9:0]  hp = 0, vp = 0;
    int          cap = 0, n_sync = 0;
    always @(posedge clk) if (dut.u_vga.pix_en) begin hp <= dut.u_vga.hc; vp <= dut.u_vga.vc; end
    always @(negedge clk) if (rst_n && dut.u_vga.pc == 2'd0) begin
        if (vga_hs != !(hp >= 656 && hp < 752) || vga_vs != !(vp >= 490 && vp < 492)) n_sync++;
        if (cap == 1 && hp == 0 && vp == 0) cap = 2;
        else if (cap == 2 && hp == 0 && vp == 0) cap = 3;
        if (cap == 2 && hp < 640 && vp < 480) frame[vp][hp] = {vga_r, vga_g, vga_b};
    end

    task automatic quiet();
        int n = 0;
        while (n < 200) begin
            @(posedge clk);
            if (fifo.size() == 0 && !busy && !dut.q_pend && dut.u_tx.st == 0 && !dut.ack_v && !dut.st_v &&
                !dut.res_v) n++;
            else n = 0;
        end
    endtask

    initial begin
        string fin, fout, line, hx;
        int f, pace;
        if (!$value$plusargs("in=%s", fin)) $fatal(1, "+in=");
        if (!$value$plusargs("out=%s", fout)) $fatal(1, "+out=");
        fo = $fopen(fout, "w");
        f = $fopen(fin, "r");
        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        repeat (5) @(posedge clk);
        while ($fgets(line, f)) begin
            if (line.len() < 1) continue;
            if (line[0] == "Q") begin quiet(); continue; end
            if ($sscanf(line, "D %d %s", pace, hx) != 2) continue;
            for (int i = 0; i < hx.len() / 2; i++) begin
                automatic logic [7:0] by = hx.substr(2 * i, 2 * i + 1).atohex();
                if (pace > 1) begin
                    while (fifo.size() > 48) @(posedge clk);
                    repeat (pace - 1) @(posedge clk);
                end
                fifo.push_back({i == 0, i == hx.len() / 2 - 1, by});
                if (pace > 1) @(posedge clk);
            end
        end
        quiet();
        if ($test$plusargs("frame")) begin
            // a frame during which the cells-per-second value didn't change
            logic [47:0] k0;
            do begin
                cap = 1;
                while (cap != 2) @(posedge clk);
                k0 = dut.cps;
                while (cap != 3) @(posedge clk);
            end while (dut.cps != k0);
            $fdisplay(fo, "K %0d", dut.cps);
            for (int y = 0; y < 480; y++) begin
                string s = "V ";
                for (int x = 0; x < 640; x++) s = {s, $sformatf("%03x", frame[y][x])};
                $fdisplay(fo, "%s", s);
            end
        end
        $fdisplay(fo, "N %0d %0d %0d", n_ans, n_tog, n_sync);
        $fclose(fo);
        $display("done at %0d: %0d answers", cyc, n_ans);
        $finish;
    end
endmodule
