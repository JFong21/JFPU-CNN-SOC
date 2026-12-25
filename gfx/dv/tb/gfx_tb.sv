// Testbench for the graphics unit: gfx_unit + ddr_bridge + the MIG model, driven by a command
// file that gfx/dv/test_gfx.py writes; the test checks every log against gfx/model/gfxmodel.py.
//   +cmd=<file>  one command per line:
//       W <addr> <data> [<sel>]  bus write (hex, addr = byte offset in the slot; byte lanes, default F)
//       P <addr> <mask> <value>  read until (data & mask) == value
//       L <addr>                 read once, log "L <addr> <data>" to <out>/log.txt
//       F <n>                    grab the next n VGA frames off the pins: <out>/frame<k>.txt,
//                                480 lines of 640 RGB444 hex pixels
//       D <word> <count>         dump DDR2 words from the model: <out>/ddr.txt, 32 hex digits each
//       C <n>                    wait n clocks (words the unit has handed to the bridge may still
//                                be on their way into the model's memory)
//       Q                        end
//   +out=<dir>  +stall=<pct>: the MIG model refuses commands at random that often
`timescale 1ns/1ps
module gfx_tb;
    parameter int STALL_PCT = 0;
    parameter int SEED      = 1;
    parameter int MEM_AW    = 16;           // DDR2 words modelled (23: all 128 MB)

    logic clk = 1'b0, ui_clk = 1'b0, rst_n = 1'b0;
    always #5 clk = !clk;
    always #6.154 ui_clk = !ui_clk;         // 81.25 MHz

    logic        stb = 1'b0, we = 1'b0, ack;
    logic [31:0] adr = '0, dat_w = '0, dat_r;
    logic [3:0]  sel = 4'hF;
    logic [3:0]  vr, vg, vb;
    logic        hs, vs, sof;

    logic         link_rst_n, calib, c_valid, c_ready, c_we, r_valid;
    logic [22:0]  c_addr;
    logic [127:0] c_wdata, r_data;
    logic [15:0]  c_wbe;
    gfx_unit dut (
        .clk, .rst_n, .stb, .we, .adr, .dat_w, .sel, .ack, .dat_r,
        .ddr_link_rst_n (link_rst_n), .ddr_calib (calib),
        .ddr_c_valid (c_valid), .ddr_c_ready (c_ready), .ddr_c_we (c_we), .ddr_c_addr (c_addr),
        .ddr_c_wdata (c_wdata), .ddr_c_wbe (c_wbe), .ddr_r_valid (r_valid), .ddr_r_data (r_data),
        .vga_r (vr), .vga_g (vg), .vga_b (vb), .vga_hs (hs), .vga_vs (vs), .vga_sof (sof)
    );

    logic         ui_rst, ui_calib, app_en, app_rdy, app_wdf_wren, app_wdf_end, app_wdf_rdy;
    logic         app_rd_data_valid;
    logic [26:0]  app_addr;
    logic [2:0]   app_cmd;
    logic [127:0] app_wdf_data, app_rd_data;
    logic [15:0]  app_wdf_mask;
    ddr_bridge u_bridge (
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

    // ---- bus ----------------------------------------------------------------------------------
    task automatic bus(input logic w, input logic [31:0] a, input logic [31:0] d,
                       output logic [31:0] q);
        @(posedge clk); #1;
        stb = 1'b1; we = w; adr = 32'h1800_0000 | a; dat_w = d;
        @(posedge clk); #1;
        stb = 1'b0;
        if (!ack) $fatal(1, "no ack");
        q = dat_r;
    endtask

    // ---- VGA monitor --------------------------------------------------------------------------
    int     grab = 0, fno = 0, sync_err = 0;
    logic   sof_q = 1'b0;
    string  out;
    initial begin
        if (!$value$plusargs("out=%s", out)) out = ".";
    end
    always @(posedge clk) begin
        sof_q <= sof;
        if (grab > 0 && sof && !sof_q) begin
            int fd;
            fd = $fopen($sformatf("%s/frame%0d.txt", out, fno), "w");
            for (int y = 0; y < 525; y++) begin
                for (int x = 0; x < 800; x++) begin
                    // pixel (x, y) is on the pins for 4 clocks; sample the second
                    if (!(x == 0 && y == 0)) repeat (4) @(posedge clk);
                    #1;
                    if (y < 480 && x < 640) begin
                        $fwrite(fd, "%h%h%h", vr, vg, vb);
                        if (x == 639) $fwrite(fd, "\n");
                    end
                    else if (vr != 0 || vg != 0 || vb != 0) sync_err++;
                    if (hs != !(x >= 656 && x < 752)) sync_err++;
                    if (vs != !(y >= 490 && y < 492)) sync_err++;
                end
            end
            $fclose(fd);
            fno++;
            grab--;
        end
    end

    // ---- commands -----------------------------------------------------------------------------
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
                        if (++timeout > 20_000_000) $fatal(1, "poll %h timed out: %h", a, q);
                    end while ((q & m) != v);
                end
                "L": begin
                    void'($sscanf(line, "L %h", a));
                    bus(1'b0, a, 0, q);
                    $fwrite(lf, "L %h %h\n", a, q);
                end
                "F": begin
                    void'($sscanf(line, "F %d", n));
                    grab = n;
                    wait (grab == 0);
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
                "Q": break;
                default: ;
            endcase
        end
        $fwrite(lf, "SYNC_ERR %0d\n", sync_err);
        $fclose(lf);
        $finish;
    end
endmodule
