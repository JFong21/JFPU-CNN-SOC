// Unit testbench for udp_tx on its own (dv/test_bf.py::test_udp_tx_unit). In bf_core a packet
// starts every 5 ms and takes 60 us to send, so the sender is never asked to start while it
// is busy; here it is. A RAM model answers rd_addr one clock later, like bf_pkt's TX RAM.
//
// Plusargs: +out=<dir>. The payload of half h, byte k is (k * 7 + h * 101 + 3) & 255. The test
// starts a packet from half 0, toggles start twice more while it is being sent (one toggle in
// the first byte, one in the FCS), then sends from half 1, then half 0 with the next start
// the moment it is idle again. Logs: eth.txt (one frame per line, hex bytes from the preamble on) and
// drops.txt (dropped after each phase).
`timescale 1ns/1ps
module udp_tx_tb;
    localparam int PAY_LEN = 40;
    logic eth_clk = 1'b0, rst_n = 1'b0;
    always #10 eth_clk = !eth_clk;

    logic        start_tgl = 1'b0, half = 1'b0;
    logic [6:0]  rd_addr;
    logic [7:0]  rd_data;
    logic        tx_en, busy;
    logic [1:0]  txd;
    logic [15:0] dropped;
    udp_tx #(.PAY_LEN (PAY_LEN), .AW (6)) dut (.*);

    always_ff @(posedge eth_clk) rd_data <= 8'((int'(rd_addr[5:0]) * 7 + int'(rd_addr[6]) * 101 + 3));

    string out_dir;
    int f_eth, f_drop;
    task automatic kick(input logic h);
        @(negedge eth_clk);
        half = h;
        start_tgl = !start_tgl;
    endtask
    task automatic wait_idle();             // the packet a kick started has gone out
        wait (busy);
        while (busy || tx_en) @(posedge eth_clk);
        repeat (50) @(posedge eth_clk);
    endtask

    initial begin
        if (!$value$plusargs("out=%s", out_dir)) out_dir = ".";
        f_eth  = $fopen({out_dir, "/eth.txt"}, "w");
        f_drop = $fopen({out_dir, "/drops.txt"}, "w");
        repeat (3) @(posedge eth_clk);
        rst_n = 1'b1;
        repeat (3) @(posedge eth_clk);
        // 1: a packet from half 0, and two starts while it is going out
        kick(1'b0);
        wait (busy);
        repeat (5) @(posedge eth_clk);
        kick(1'b1);
        wait (dut.bi == 8 + 42 + PAY_LEN);             // the FCS
        kick(1'b1);
        wait_idle();
        $fwrite(f_drop, "%0d\n", dropped);
        // 2: half 1, nothing else
        kick(1'b1);
        wait_idle();
        $fwrite(f_drop, "%0d\n", dropped);
        // 3: half 0 again, and the next start (half 1) on the clock busy falls: not a drop
        kick(1'b0);
        wait (busy);
        wait (!busy);
        kick(1'b1);
        wait_idle();
        $fwrite(f_drop, "%0d\n", dropped);
        $fclose(f_eth);
        $fclose(f_drop);
        $finish;
    end

    // the RAM address is always the next payload byte, and 0 outside the payload
    int n_out_of_payload = 0;
    always @(posedge eth_clk) if (busy) begin
        int nxt;
        nxt = int'(dut.bi) + 1 - (8 + 42);
        if (nxt < 0 || nxt >= PAY_LEN) begin
            nxt = 0;
            n_out_of_payload++;
        end
        assert (rd_addr == {dut.hq, 6'(nxt)})
            else $error("rd_addr %0d at byte %0d", rd_addr, dut.bi);
    end
    final assert (n_out_of_payload > 0);

    // RMII: collect dibits into bytes, LSB first, one line per frame
    int nd = 0;
    logic [7:0] sh;
    logic in_frame = 1'b0;
    always @(posedge eth_clk) begin
        if (tx_en) begin
            sh = {txd, sh[7:2]};
            nd = nd + 1;
            if (nd == 4) begin
                $fwrite(f_eth, "%02x", sh);
                nd = 0;
            end
            in_frame = 1'b1;
        end else if (in_frame) begin
            if (nd != 0) $fwrite(f_eth, " PARTIAL");
            $fwrite(f_eth, "\n");
            in_frame = 1'b0;
            nd = 0;
        end
    end
endmodule
