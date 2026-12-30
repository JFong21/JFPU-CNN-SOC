// Testbench of gp_core alone. Reads commands from +in=<file>, writes results to +out=<file>:
//   I <addr> <word>          instruction memory write          (hex)
//   C <addr> <word>          constant memory write, between frames
//   F <t> <sw> <btn>         draw a frame; writes "S cycles instrs laneops pops err" and the
//                            picture as H lines of W 3-digit hex pixels
//   L <t> <sw> <btn> <n> <a> <d>   draw a frame while writing constant memory word a = d at
//                            clock n of it (a live update), result as F
//   X <t> <n>                start a frame, stop it after n clocks, wait, write "X"
`ifndef W
`define W 64
`endif
`ifndef H
`define H 8
`endif
module gp_tb;
    import gp_pkg::*;
    localparam int W = `W, H = `H, NBLK = W * H / NL;
    logic clk = 1'b0, rst_n = 1'b0;
    always #5 clk = !clk;

    logic        go = 1'b0, stop = 1'b0, busy, done, fb_we;
    logic [31:0] t = '0;
    logic [15:0] sw = '0;
    logic [3:0]  btn = '0;
    logic [(NBLK > 1 ? $clog2(NBLK) : 1)-1:0] fb_addr;
    logic [NL*12-1:0] fb_d;
    logic        iw = 1'b0, cw = 1'b0;
    logic [10:0] iwa = '0;
    logic [9:0]  cwa = '0;
    logic [31:0] iwd = '0, cwd = '0;
    logic [31:0] st_cycles, st_instrs, st_laneops, st_pops;
    logic [1:0]  err;

    gp_core #(.W (W), .H (H)) dut (.*);

    logic [NL*12-1:0] fb [NBLK];
    int nwr [NBLK];
    always @(posedge clk) if (fb_we) begin fb[fb_addr] <= fb_d; nwr[fb_addr] <= nwr[fb_addr] + 1; end

    int fi, fo, n, a, d, tv, swv, bv, cyc, ln, la, ld;
    string cmd;
    task automatic frame(input int lclk, input int laddr, input int ldat);
        for (int i = 0; i < NBLK; i++) nwr[i] = 0;
        t <= tv; sw <= swv; btn <= bv;
        @(posedge clk) go <= 1'b1;
        @(posedge clk) go <= 1'b0;
        cyc = 0;
        while (!done) begin
            @(posedge clk);
            cyc++;
            if (lclk >= 0 && cyc == lclk) begin cw <= 1'b1; cwa <= laddr; cwd <= ldat; end
            else cw <= 1'b0;
            if (cyc > 50_000_000) $fatal(1, "frame did not finish");
        end
        cw <= 1'b0;
        @(posedge clk);
        @(posedge clk);
        for (int i = 0; i < NBLK; i++) if (nwr[i] != 1) $fatal(1, "block %0d written %0d times", i, nwr[i]);
        $fwrite(fo, "S %0d %0d %0d %0d %0d\n", st_cycles, st_instrs, st_laneops, st_pops, err);
        for (int y = 0; y < H; y++) begin
            for (int x = 0; x < W; x++) $fwrite(fo, "%03x", fb[(y * W + x) / NL][12 * (x % NL) +: 12]);
            $fwrite(fo, "\n");
        end
    endtask

    initial begin
        string fin, fout;
        if (!$value$plusargs("in=%s", fin)) fin = "in.txt";
        if (!$value$plusargs("out=%s", fout)) fout = "out.txt";
        fi = $fopen(fin, "r");
        fo = $fopen(fout, "w");
        repeat (3) @(posedge clk);
        rst_n <= 1'b1;
        repeat (2) @(posedge clk);
        while ($fscanf(fi, "%s", cmd) == 1) begin
            case (cmd)
                "I": begin
                    n = $fscanf(fi, "%h %h", a, d);
                    @(posedge clk) begin iw <= 1'b1; iwa <= a; iwd <= d; end
                    @(posedge clk) iw <= 1'b0;
                end
                "C": begin
                    n = $fscanf(fi, "%h %h", a, d);
                    @(posedge clk) begin cw <= 1'b1; cwa <= a; cwd <= d; end
                    @(posedge clk) cw <= 1'b0;
                end
                "F": begin
                    n = $fscanf(fi, "%h %h %h", tv, swv, bv);
                    frame(-1, 0, 0);
                end
                "L": begin
                    n = $fscanf(fi, "%h %h %h %h %h %h", tv, swv, bv, ln, la, ld);
                    frame(ln, la, ld);
                end
                "X": begin
                    n = $fscanf(fi, "%h %h", tv, ln);
                    t <= tv;
                    @(posedge clk) go <= 1'b1;
                    @(posedge clk) go <= 1'b0;
                    repeat (ln) @(posedge clk);
                    stop <= 1'b1;
                    @(posedge clk) stop <= 1'b0;
                    repeat (20) @(posedge clk);
                    if (busy || fb_we) $fatal(1, "still busy after stop");
                    $fwrite(fo, "X\n");
                end
                default: $fatal(1, "bad command %s", cmd);
            endcase
        end
        $fclose(fo);
        $finish;
    end
endmodule
