// Testbench for the microSD controller: sd_spi + the card model (sd/model/sd_card.sv), driven by a
// command file that sd/dv/test_sd.py writes; the test checks the log.
//   +cmd=<file>  one command per line (numbers hex unless noted):
//       W <addr> <data> [<sel>]   bus write (addr = byte offset in the slot)
//       R <addr>                  bus read, log "R <addr> <data>"
//       P <addr> <mask> <value>   read until (data & mask) == value
//       C <n>                     wait n clocks (decimal)
//       K <idx> <arg> <rt> <dt>   one SD command (idx, rt, dt decimal): ARG, CMD, wait for DONE, log
//                                 "K <idx> <status> <resp0> <resp1> <token> <crc> <clocks>"
//       A <arg> <tries>           CMD55 + ACMD41(arg) until R1 = 0 or <tries> (decimal) goes:
//                                 log "A <tries used> <last r1> <last status>"
//       I <name> <value>          card model control (decimal): noresp rd_crc rd_err rd_notok wr_flip
//                                 wr_err busy_us cut cut_stop present cmd_flip
//       S                         log the card's counters: "S n_cmd n_rd n_wr n_wr_crc n_cmd_crc
//                                 violations dead n_ignored"
//       G <blk>                   log the card's block <blk> (decimal): "G <blk> <1024 hex digits>"
//       Q                         end
//   +out=<dir>
`timescale 1ns/1ps
module sd_tb;
    parameter bit SDHC    = 1'b1;
    parameter int BLOCKS  = 2048;
    parameter int INIT_US = 300;
    parameter int PROG_US = 40;

    import "DPI-C" function int sd_img_get(input int blk, input int off);

    logic clk = 1'b0, rst_n = 1'b0;
    always #5 clk = !clk;

    logic        stb = 1'b0, we = 1'b0, ack, irq;
    logic [31:0] adr = '0, dat_w = '0, dat_r;
    logic [3:0]  sel = 4'hF;
    logic        sck, cs_n, mosi, miso, pwr_n, cd_n;

    sd_spi dut (
        .clk, .rst_n, .stb, .we, .adr, .dat_w, .sel, .ack, .dat_r, .irq,
        .sd_sck (sck), .sd_cs_n (cs_n), .sd_mosi (mosi), .sd_miso (miso),
        .sd_pwr_n (pwr_n), .sd_cd_n (cd_n)
    );
    sd_card #(.SDHC (SDHC), .BLOCKS (BLOCKS), .INIT_US (INIT_US), .PROG_US (PROG_US)) card (
        .clk, .pwr_n, .sck, .cs_n, .mosi, .miso, .cd_n
    );

    // the bus: one access, acked the next cycle (soc_bus's rule for this slot)
    task automatic bus(input logic w, input logic [31:0] a, input logic [31:0] d,
                       input logic [3:0] s, output logic [31:0] q);
        @(posedge clk); #1;
        stb = 1'b1; we = w; adr = 32'h1900_0000 | a; dat_w = d; sel = s;
        @(posedge clk); #1;
        stb = 1'b0;
        if (!ack) $fatal(1, "sd_tb: no ack");
        q = dat_r;
    endtask

    // the interrupt must follow DONE && IE exactly
    always @(posedge clk)
        if (rst_n && irq != (dut.ie && dut.done)) $fatal(1, "sd_tb: irq wrong");

    int fd, log_fd;
    string out, cmdf, line, op, name;
    logic [31:0] a, d, m, v, q, s;
    int n, k, idx, rt, dt, tries;
    longint t0;

    task automatic sd_cmd(input int ix, input logic [31:0] ar, input int r, input int dd,
                          output logic [31:0] st);
        logic [31:0] q2;
        bus(1, 32'h00C, ar, 4'hF, q2);
        bus(1, 32'h010, 32'(ix) | (32'(r) << 6) | (32'(dd) << 8), 4'hF, q2);
        do bus(0, 32'h014, 0, 4'hF, st); while (!st[1]);
    endtask

    initial begin
        if (!$value$plusargs("out=%s", out)) out = ".";
        if (!$value$plusargs("cmd=%s", cmdf)) $fatal(1, "sd_tb: no +cmd");
        fd = $fopen(cmdf, "r");
        log_fd = $fopen({out, "/log.txt"}, "w");
        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        while ($fgets(line, fd)) begin
            n = $sscanf(line, "%s", op);
            if (n < 1) continue;
            case (op)
                "W": begin
                    s = 4'hF;
                    n = $sscanf(line, "%s %h %h %h", op, a, d, s);
                    bus(1, a, d, s, q);
                end
                "R": begin
                    n = $sscanf(line, "%s %h", op, a);
                    bus(0, a, 0, 4'hF, q);
                    $fdisplay(log_fd, "R %0x %08x", a, q);
                end
                "P": begin
                    n = $sscanf(line, "%s %h %h %h", op, a, m, v);
                    do bus(0, a, 0, 4'hF, q); while ((q & m) != v);
                end
                "C": begin
                    n = $sscanf(line, "%s %d", op, k);
                    repeat (k) @(posedge clk);
                end
                "K": begin
                    n = $sscanf(line, "%s %d %h %d %d", op, idx, a, rt, dt);
                    t0 = card.cyc;
                    sd_cmd(idx, a, rt, dt, s);
                    bus(0, 32'h018, 0, 4'hF, m);
                    bus(0, 32'h01C, 0, 4'hF, v);
                    bus(0, 32'h028, 0, 4'hF, d);
                    bus(0, 32'h02C, 0, 4'hF, q);
                    $fdisplay(log_fd, "K %0d %08x %08x %08x %02x %08x %0d", idx, s, m, v, d[7:0], q, card.cyc - t0);
                    bus(1, 32'h014, 32'h2, 4'hF, q);
                end
                "A": begin
                    n = $sscanf(line, "%s %h %d", op, a, tries);
                    k = 0;
                    do begin
                        sd_cmd(55, 0, 0, 0, s);
                        sd_cmd(41, a, 0, 0, s);
                        bus(0, 32'h018, 0, 4'hF, m);
                        k++;
                    end while (m[7:0] != 8'h00 && k < tries && !s[2]);
                    $fdisplay(log_fd, "A %0d %02x %08x", k, m[7:0], s);
                    bus(1, 32'h014, 32'h2, 4'hF, q);
                end
                "I": begin
                    n = $sscanf(line, "%s %s %d", op, name, k);
                    case (name)
                        "noresp":   card.inj_noresp   = k;
                        "cmd_flip": card.inj_cmd_flip = k;
                        "rd_crc":   card.inj_rd_crc   = k;
                        "rd_err":   card.inj_rd_err   = k;
                        "rd_notok": card.inj_rd_notok = k;
                        "wr_flip":  card.inj_wr_flip  = k;
                        "wr_err":   card.inj_wr_err   = k;
                        "busy_us":  card.inj_busy_us  = k;
                        "cut":      card.sd_cut       = k;
                        "cut_stop": card.cut_stop     = k[0];
                        "present":  card.present      = k[0];
                        default: $fatal(1, "sd_tb: unknown model control %s", name);
                    endcase
                end
                "S": $fdisplay(log_fd, "S %0d %0d %0d %0d %0d %0d %0d %0d", card.n_cmd, card.n_rd, card.n_wr,
                               card.n_wr_crc, card.n_cmd_crc, card.violations, card.dead, card.n_ignored);
                "G": begin
                    n = $sscanf(line, "%s %d", op, k);
                    $fwrite(log_fd, "G %0d ", k);
                    for (int i = 0; i < 512; i++) $fwrite(log_fd, "%02x", sd_img_get(k, i) & 255);
                    $fwrite(log_fd, "\n");
                end
                "Q": break;
                default: $fatal(1, "sd_tb: bad command %s", line);
            endcase
        end
        $fclose(log_fd);
        $finish;
    end
endmodule
