// Testbench for jpeg_enc, driven by a command file that jpeg/dv/test_jpeg.py writes:
//   C <w16> <h16> <q>      settings for frames that start from now on
//   P <rgb565 hex> <flags> one pixel; flags bit 0 = first of the frame, bit 1 = first of a line
//   G <n>                  n idle clocks
// Pixels go in one every PXGAP + 1 clocks. The output's ready drops at random STALL_PCT % of
// clocks. Everything that comes out goes to the output file:
//   I <ts> <q> <w16> <h16>  a frame's info (popped, like the output, when ready isn't stalled)
//   B <hex>                 a byte, "B <hex> L" for a frame's last byte
//   N <frames> <skipped> <stale>   the counters, at the end
// The run ends IDLE clocks after the last output.
module jpeg_enc_tb #(
    parameter int MAX_W = 640,
    parameter int MAX_H = 480,
    parameter int PXGAP = 0,
    parameter int STALL_PCT = 0,
    parameter int IDLE = 30000
);
    localparam int W16B = $clog2(MAX_W / 16 + 1);
    localparam int H16B = $clog2(MAX_H / 16 + 1);
    logic clk = 1'b0, rst_n = 1'b0;
    always #10 clk = !clk;

    logic [W16B-1:0] cfg_w16 = '0;
    logic [H16B-1:0] cfg_h16 = '0;
    logic [6:0]      cfg_q = 7'd50;
    logic [31:0]     ts = '0;
    logic            px_valid = 1'b0, px_sof = 1'b0, px_sol = 1'b0;
    logic [15:0]     px_data = '0;
    logic            o_valid, o_ready, o_last, info_valid, info_ready;
    logic [7:0]      o_data;
    logic [31:0]     info_ts;
    logic [6:0]      info_q;
    logic [W16B-1:0] info_w16;
    logic [H16B-1:0] info_h16;
    logic [15:0]     n_frames, n_skipped, n_stale;
    logic            building;

    jpeg_enc #(.MAX_W (MAX_W), .MAX_H (MAX_H)) dut (
        .clk, .rst_n, .cfg_w16, .cfg_h16, .cfg_q, .ts_in (ts),
        .px_valid, .px_sof, .px_sol, .px_data,
        .o_valid, .o_ready, .o_data, .o_last,
        .info_valid, .info_ready (info_ready), .info_ts, .info_q, .info_w16, .info_h16,
        .n_frames, .n_skipped, .n_stale, .building
    );

    always_ff @(posedge clk) ts <= ts + 1;
`ifdef DBG
    always_ff @(posedge clk) begin
        if (dut.u_strip.q_wr) $display("%0d push slot %0d stale %0d count %0d first %0d last %0d busy %b", cyc, dut.u_strip.q_din.slot, dut.u_strip.q_din.stale, dut.u_strip.q_din.count, dut.u_strip.q_din.first, dut.u_strip.q_din.last, dut.u_strip.busy);
        if (dut.u_strip.busy_clr) $display("%0d clr %0d", cyc, dut.u_strip.busy_clr_slot);
        if (dut.u_strip.blk_start) $display("%0d blk", cyc);
        if (dut.u_quant.cf_done) $display("%0d qdone", cyc);
    end
`endif
    always_ff @(posedge clk) o_ready <= ($urandom % 100) >= STALL_PCT;
    logic hold_info = 1'b0;                     // "H 1": the packetizer takes no frame info
    always_ff @(posedge clk) info_ready <= !hold_info && ($urandom % 100) >= STALL_PCT;   // its pace

    int fo, idle_cnt = 0, cyc = 0;
    logic feeding = 1'b1;
    always_ff @(posedge clk) begin
        cyc <= cyc + 1;
        if (info_valid && info_ready) begin
            $fdisplay(fo, "I %0d %0d %0d %0d", info_ts, info_q, info_w16, info_h16);
        end
        if (o_valid && o_ready) begin
            if (o_last) $fdisplay(fo, "B %02x L", o_data);
            else        $fdisplay(fo, "B %02x", o_data);
        end
        idle_cnt <= (feeding || info_valid || o_valid) ? 0 : idle_cnt + 1;
    end

    initial begin
        string fin_name, fout_name, cmd;
        int fi, a, b, c, n;
        if (!$value$plusargs("in=%s", fin_name))   fin_name = "cmds.txt";
        if (!$value$plusargs("out=%s", fout_name)) fout_name = "out.txt";
        fi = $fopen(fin_name, "r");
        fo = $fopen(fout_name, "w");
        repeat (5) @(negedge clk);
        rst_n <= 1'b1;
        repeat (5) @(negedge clk);
        while (building) @(negedge clk);       // the reset Q's table
        while ($fscanf(fi, "%s", cmd) == 1) begin
            if (cmd == "C") begin
                n = $fscanf(fi, "%d %d %d", a, b, c);
                cfg_w16 <= W16B'(a); cfg_h16 <= H16B'(b); cfg_q <= 7'(c);
            end else if (cmd == "H") begin
                n = $fscanf(fi, "%d", a);
                hold_info = a != 0;
            end else if (cmd == "G") begin
                n = $fscanf(fi, "%d", a);
                repeat (a) @(negedge clk);
            end else if (cmd == "P") begin
                n = $fscanf(fi, "%h %d", a, b);
                px_valid <= 1'b1; px_data <= 16'(a); px_sof <= b[0]; px_sol <= b[1];
                @(negedge clk);
                px_valid <= 1'b0; px_sof <= 1'b0; px_sol <= 1'b0;
                repeat (PXGAP) @(negedge clk);
            end
        end
        feeding = 1'b0;
        while (idle_cnt < IDLE || building) @(negedge clk);
        $fdisplay(fo, "N %0d %0d %0d", n_frames, n_skipped, n_stale);
        $fclose(fo);
        $finish;
    end
endmodule
