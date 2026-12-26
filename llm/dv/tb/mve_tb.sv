// Testbench for the matrix-vector engine: mve + ddr_bridge + the MIG model, driven by a command
// file that llm/dv/test_mve.py writes; the test checks every log against its own model.
//   +cmd=<file>  one command per line:
//       W <addr> <data> [<sel>]  bus write (hex, addr = byte offset in the slot; byte lanes, default F)
//       P <addr> <mask> <value>  read until (data & mask) == value
//       L <addr>                 read once, log "L <addr> <data>" to <out>/log.txt
//       D <word> <count>         dump DDR2 words from the model: <out>/ddr.txt, 32 hex digits each
//       C <n>                    wait n clocks
//       R                        pulse the engine's reset (not the bridge's) for 3 clocks
//       Q                        end
//   +out=<dir>  +ddr_image=<hex>: the DDR2 model's starting contents (MIG model plusarg)
//   STALL_PCT: the MIG model refuses commands at random that often; MAXF: reads in flight
`timescale 1ns/1ps
module mve_tb;
    parameter int STALL_PCT = 0;
    parameter int SEED      = 1;
    parameter int MAXF      = 48;
    parameter int MEM_AW    = 16;

    logic clk = 1'b0, ui_clk = 1'b0, rst_n = 1'b0, eng_rst_n = 1'b1;
    always #5 clk = !clk;
    always #6.154 ui_clk = !ui_clk;         // 81.25 MHz

    logic        stb = 1'b0, we = 1'b0, ack, busy;
    logic [31:0] adr = '0, dat_w = '0, dat_r;
    logic [3:0]  sel = 4'hF;

    logic         link_rst_n, calib, c_valid, c_ready, c_we, r_valid;
    logic [22:0]  c_addr;
    logic [127:0] c_wdata, r_data;
    logic [15:0]  c_wbe;
    mve #(.MAXF (MAXF)) dut (
        .clk, .rst_n (rst_n && eng_rst_n), .stb, .we, .adr, .dat_w, .sel, .ack, .dat_r,
        .ddr_link_rst_n (link_rst_n), .ddr_calib (calib),
        .ddr_c_valid (c_valid), .ddr_c_ready (c_ready), .ddr_c_we (c_we), .ddr_c_addr (c_addr),
        .ddr_c_wdata (c_wdata), .ddr_c_wbe (c_wbe), .ddr_r_valid (r_valid), .ddr_r_data (r_data),
        .busy
    );

    logic         ui_rst, ui_calib, app_en, app_rdy, app_wdf_wren, app_wdf_end, app_wdf_rdy;
    logic         app_rd_data_valid;
    logic [26:0]  app_addr;
    logic [2:0]   app_cmd;
    logic [127:0] app_wdf_data, app_rd_data;
    logic [15:0]  app_wdf_mask;
    ddr_bridge #(.RSP_DEPTH (64)) u_bridge (
        .clk, .rst_n, .c_valid, .c_ready, .c_we, .c_addr, .c_wdata, .c_wbe, .r_valid, .r_data,
        .calib, .link_rst_n,
        .ui_clk, .ui_rst, .init_calib_complete (ui_calib),
        .app_addr, .app_cmd, .app_en, .app_rdy, .app_wdf_data, .app_wdf_mask, .app_wdf_wren,
        .app_wdf_end, .app_wdf_rdy, .app_rd_data, .app_rd_data_valid
    );
    logic [3:0] por = '0;
    always_ff @(posedge ui_clk) if (!(&por)) por <= por + 4'd1;
    mig_ui_model #(.STALL_PCT (STALL_PCT), .SEED (SEED), .MEM_AW (MEM_AW)) u_mig (
        .ui_clk, .sys_rst_n (&por), .ui_clk_sync_rst (ui_rst), .init_calib_complete (ui_calib),
        .app_addr, .app_cmd, .app_en, .app_rdy, .app_wdf_data, .app_wdf_mask, .app_wdf_wren,
        .app_wdf_end, .app_wdf_rdy, .app_rd_data, .app_rd_data_valid,
        .n_reads (), .n_writes (), .n_row_miss (), .n_refresh ()
    );

    // the bridge must never see a command withdrawn or changed before it is taken
    logic         held = 1'b0;
    logic [167:0] held_cmd;
    always_ff @(posedge clk) begin
        if (rst_n && eng_rst_n && held && !(c_valid && {c_we, c_addr, c_wbe, c_wdata} == held_cmd))
            $fatal(1, "mve: command withdrawn or changed before the bridge took it (valid %0d we %0d addr %h, was we %0d addr %h; st %0d)", c_valid, c_we, c_addr, held_cmd[167], held_cmd[166:144], dut.st);
        held     <= c_valid && !c_ready;
        held_cmd <= {c_we, c_addr, c_wbe, c_wdata};
    end

    task automatic bus(input logic w, input logic [31:0] a, input logic [31:0] d,
                       output logic [31:0] q);
        @(posedge clk); #1;
        stb = 1'b1; we = w; adr = 32'h1800_0000 | a; dat_w = d;
        @(posedge clk); #1;
        stb = 1'b0;
        if (!ack) $fatal(1, "no ack");
        q = dat_r;
    endtask

    string out;
    initial if (!$value$plusargs("out=%s", out)) out = ".";

    initial begin
        string cmdf, line;
        int fd, lf, n, timeout;
        logic [31:0] a, m, v, q;
        byte c;
        if (!$value$plusargs("cmd=%s", cmdf)) $fatal(1, "+cmd=");
        fd = $fopen(cmdf, "r");
        lf = $fopen({out, "/log.txt"}, "w");
        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        while (!$feof(fd)) begin
            if ($fgets(line, fd) == 0) break;
            c = line.getc(0);
            case (c)
                "W": begin
                    m = 32'hF;
                    void'($sscanf(line, "W %h %h %h", a, v, m));
                    sel = m[3:0];
                    bus(1'b1, a, v, q);
                    sel = 4'hF;
                end
                "P": begin
                    void'($sscanf(line, "P %h %h %h", a, m, v));
                    timeout = 0;
                    do begin
                        bus(1'b0, a, 0, q);
                        if (++timeout > 5_000_000) $fatal(1, "poll %h timed out: %h", a, q);
                    end while ((q & m) != v);
                end
                "L": begin
                    void'($sscanf(line, "L %h", a));
                    bus(1'b0, a, 0, q);
                    $fwrite(lf, "L %h %h\n", a, q);
                end
                "D": begin
                    int dd;
                    void'($sscanf(line, "D %h %d", a, n));
                    dd = $fopen({out, "/ddr.txt"}, "w");
                    for (int i = 0; i < n; i++) $fwrite(dd, "%h\n", u_mig.mem[a + i]);
                    $fclose(dd);
                end
                "C": begin
                    void'($sscanf(line, "C %d", n));
                    repeat (n) @(posedge clk);
                end
                "R": begin
                    @(posedge clk); #1;
                    eng_rst_n = 1'b0;
                    repeat (3) @(posedge clk);
                    #1 eng_rst_n = 1'b1;
                end
                "Q": break;
                default: ;
            endcase
        end
        $fclose(lf);
        $finish;
    end
endmodule
