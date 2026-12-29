// Block testbench for dfl_gzip: compresses each file named in +list=<file> (one path a line)
// one after the other, writing <path>.gz.out, the match finder's symbols to <path>.sym and a
// line per file to +log=<file>: "<path> <in bytes> <out bytes> <clocks> <candidates> <stored>
// <fixed> <dynamic>". Random gaps in the input (IN_GAP percent of clocks) and stalls on the
// output (STALL percent) shake the handshakes; +seed=<n> picks the randomness.
`timescale 1ns/1ps
module dfl_gzip_tb #(
    parameter int WB       = 15,
    parameter int HB       = 15,
    parameter int MAXCHAIN = 16,
    parameter int NICE     = 258,
    parameter int SYMMAX   = 8192,
    parameter int RAWLIM   = 16384,
    parameter int IN_GAP   = 0,
    parameter int STALL    = 0
);
    logic clk = 1'b0, rst_n = 1'b0;
    always #5 clk = !clk;

    logic        start, busy, s_valid, s_ready, s_eof, m_valid, m_ready, m_last;
    logic [7:0]  s_data, m_data;
    logic [31:0] n_in, n_cand;
    logic [15:0] n_stored, n_fixed, n_dyn;

    dfl_gzip #(.WB (WB), .HB (HB), .MAXCHAIN (MAXCHAIN), .NICE (NICE), .SYMMAX (SYMMAX),
               .RAWLIM (RAWLIM)) dut (
        .clk, .rst_n, .start, .busy, .s_valid, .s_ready, .s_data, .s_eof, .m_valid, .m_ready,
        .m_data, .m_last, .n_in, .n_cand, .n_stored, .n_fixed, .n_dyn
    );

    // symbols, for comparing with the model's when the bytes differ
    int fsym = 0;
    always @(posedge clk) if (fsym != 0 && dut.sym_valid && dut.sym_ready) begin
        if (dut.sym_eof) $fwrite(fsym, "E\n");
        else if (dut.sym_lit) $fwrite(fsym, "L %0d\n", dut.sym_data);
        else $fwrite(fsym, "M %0d %0d\n", dut.sym_data + 3, dut.sym_dist + 1);
    end

    logic [7:0] buffer [];
    int  nbytes, idx, fout, nout, seed;
    logic sent_eof;
    int   ndone = 0;              // files finished (m_last seen); only the output process writes it
    int   nfile;

    always @(posedge clk) begin
        if (m_valid && m_ready) begin
            $fwrite(fout, "%c", m_data);
            nout <= nout + 1;
            if (m_last) ndone <= ndone + 1;
`ifdef DBG
            $display("%0t out %02x last %0d lp %0d cnt %0d", $time, m_data, m_last, dut.u_block.u_bits.last_pend, dut.u_block.u_bits.cnt);
`endif
        end
        m_ready <= ($urandom % 100) >= STALL;
    end

    // input driver
    always @(posedge clk) begin
        if (s_valid && s_ready) begin
            if (s_eof) sent_eof <= 1'b1;
            else idx <= idx + 1;
        end
    end
    logic gap;
    always @(posedge clk) gap <= ($urandom % 100) < IN_GAP;
    always_comb begin
        s_valid = !sent_eof && running && !gap;
        s_eof   = idx >= nbytes;
        s_data  = idx < nbytes ? buffer[idx] : 8'h00;
    end
    logic running = 1'b0;

    initial begin
        string list, logf, path;
        int fl, flog, fin, r, t0;
        if (!$value$plusargs("seed=%d", seed)) seed = 1;
        void'($urandom(seed));
        if (!$value$plusargs("list=%s", list)) $fatal(1, "+list=");
        if (!$value$plusargs("log=%s", logf)) logf = "dfl.log";
        start = 1'b0; m_ready = 1'b1; idx = 0; nbytes = 0; sent_eof = 1'b0; nfile = 0;
        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        fl = $fopen(list, "r");
        flog = $fopen(logf, "w");
        while ($fgets(path, fl)) begin
            path = path.substr(0, path.len() - 2);           // drop the newline
            fin = $fopen(path, "rb");
            buffer = new [1 << 22];
            nbytes = 0;
            while (nbytes < (1 << 22)) begin
                r = $fgetc(fin);
                if (r < 0) break;
                buffer[nbytes] = 8'(r);
                nbytes++;
            end
            $fclose(fin);
            fout = $fopen({path, ".gz.out"}, "wb");
            fsym = $fopen({path, ".sym"}, "w");
            @(posedge clk);
            while (busy) @(posedge clk);
            idx <= 0; sent_eof <= 1'b0; nout <= 0; nfile++;
            start <= 1'b1;
            t0 = $time;
            @(posedge clk);
            start <= 1'b0;
            running <= 1'b1;
            while (ndone != nfile) @(posedge clk);
`ifdef DBG
            $display("file done");
`endif
            running <= 1'b0;
            @(posedge clk);
            $fclose(fout);
            $fclose(fsym);
            fsym = 0;
            $fwrite(flog, "%s %0d %0d %0d %0d %0d %0d %0d\n", path, nbytes, nout,
                    ($time - t0) / 10, n_cand, n_stored, n_fixed, n_dyn);
            $fflush(flog);
        end
        $fclose(flog);
        $finish;
    end

`ifdef DBG
    always @(posedge clk) if (dut.u_block.st == dut.u_block.B_CHOOSE) begin
        $write("PLAN hlit %0d hdist %0d hclen %0d nr %0d fix %0d dyn %0d sto %0d LENS", dut.u_block.hlit,
            dut.u_block.hdist, dut.u_block.hclen, dut.u_block.nr, dut.u_block.c_fix, dut.u_block.c_dyn,
            dut.u_block.c_sto);
        for (int k = 0; k < 339; k++) $write(" %0d", dut.u_block.lens[k]);
        $write(" RLE");
        for (int k = 0; k < dut.u_block.nr; k++) $write(" %0d:%0d", dut.u_block.rle[k][11:7], dut.u_block.rle[k][6:0]);
        $write("\n");
    end
`endif
`ifdef PROF
    longint lzh [16];
    longint bkh [64];
    always @(posedge clk) begin lzh[dut.u_lz77.st]++; bkh[dut.u_block.st]++; end
    final begin
        $write("LZ"); for (int k = 0; k < 10; k++) $write(" %0d", lzh[k]); $write("\nBK");
        for (int k = 0; k < 35; k++) $write(" %0d", bkh[k]); $write("\n");
    end
`endif
    task automatic show();
`ifdef DBG
        $display("lz st %0d wr %0d pos %0d eof %0d | blk st %0d nsym %0d hold %0d | hufb %0d | out %0d",
        dut.u_lz77.st, dut.u_lz77.wr, dut.u_lz77.pos, dut.u_lz77.eof_seen, dut.u_block.st,
        dut.u_block.nsym, dut.u_block.hold, dut.u_block.u_hufb.st, nout);
`endif
    endtask
    // a watchdog
    initial begin
        int lim;
        if (!$value$plusargs("timeout=%d", lim)) lim = 200_000_000;
        repeat (lim) @(posedge clk);
        show();
        $fatal(1, "timeout");
    end
endmodule
