// am_rx alone: one sample every 2048 clocks from a file, everything it reports to a log.
//   +IN=<file of decimal samples> +OUT=<log>
// Log lines: D n s | C ok c a (frame check) | Y j sh zs | W addr val | H ok len mode |
//            M ok len <hex bytes>
module am_rx_tb #(parameter MEM = ".", parameter SPMEM = ".")();
    logic clk = 0, rst_n = 0;
    always #5 clk = !clk;
    logic s_v = 0;
    logic signed [15:0] s_x = 0;
    logic hdr_v, hdr_ok, msg_v, msg_ok, in_frame, det_v, sym_v, soft_we;
    logic [7:0] hdr_len, msg_len, sym_j, ob_q;
    logic [1:0] hdr_mode;
    logic [6:0] ob_addr = 0;
    logic [15:0] det_n, det_s;
    logic [3:0] sym_sh;
    logic [5:0] sym_zs;
    logic [11:0] soft_wa;
    logic signed [6:0] soft_wd;
    logic ver_v, ver_ok;
    logic signed [38:0] ver_c;
    logic [38:0] ver_a;
    am_rx #(.TW_INIT ({SPMEM, "/sp_twiddle.hex"}), .COMB_INIT ({MEM, "/am_comb.hex"}),
            .VDL_INIT ({MEM, "/am_vdl.hex"})) dut (.*);

    int fi, fo, v, nsmp;
    string ifile, ofile;
    task automatic tick(); @(posedge clk); #1; endtask

    initial begin
        if (!$value$plusargs("IN=%s", ifile)) $fatal(1, "IN");
        if (!$value$plusargs("OUT=%s", ofile)) $fatal(1, "OUT");
        fi = $fopen(ifile, "r");
        fo = $fopen(ofile, "w");
        repeat (3) tick();
        rst_n = 1;
        repeat (100) tick();
        nsmp = 0;
        while ($fscanf(fi, "%d", v) == 1) begin
            s_x = 16'(v); s_v = 1; tick(); s_v = 0;
            repeat (2047) tick();
            nsmp++;
        end
        repeat (100000) tick();          // let the last decode finish
        $fclose(fo);
        $finish;
    end

    // message bytes: read the output buffer when a message is reported
    logic [7:0] bytes_q [$];
    always @(posedge clk) begin
        #2;
        if (det_v)   $fwrite(fo, "D %0d %0d\n", det_n, det_s);
        if (sym_v)   $fwrite(fo, "Y %0d %0d %0d\n", sym_j, sym_sh, sym_zs);
        if (ver_v)   $fwrite(fo, "C %0d %0d %0d\n", ver_ok, ver_c, ver_a);
        if (soft_we) $fwrite(fo, "W %0d %0d\n", soft_wa, soft_wd);
        if (hdr_v)   $fwrite(fo, "H %0d %0d %0d\n", hdr_ok, hdr_len, hdr_mode);
        if (dut.vit_bwe && dut.vit_hdr) $fwrite(fo, "V %0d %0d\n", dut.vit_ba, dut.vit_bd);
        if (msg_v) begin
            automatic int l = msg_len;
            automatic logic ok = msg_ok;
            fork begin
                $fwrite(fo, "M %0d %0d ", ok, l);
                for (int i = 0; i < l; i++) begin
                    ob_addr = 7'(i);
                    @(posedge clk); @(posedge clk); #1;
                    $fwrite(fo, "%02x", ob_q);
                end
                $fwrite(fo, "\n");
            end join_none
        end
    end
endmodule
