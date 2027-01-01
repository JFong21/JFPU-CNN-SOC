// ab_trk alone, for what the whole-core tests can't reach in a simulation of seconds: slot reuse
// after an aircraft is gone, the scrub, and the 24-bit table time wrapping (7.95 h). Messages and
// the stream's time (s_now) are driven directly. Plusarg +out=FILE; lines:
//   V <64-bit valid hex>            the valid bits at a checkpoint
//   D slot live icao                a dump read at a checkpoint
`timescale 1ns/1ps
module ab_trk_tb;
    import ab_pkg::*;
    logic clk = 0, rst_n = 0;
    always #10 clk = ~clk;
    cfg_t          cfg = CFG_DEF;
    logic          cfg_upd = 0;
    logic [TW-1:0] s_now = '0;
    logic          m_valid = 0, m_ready;
    msg_t          m_msg = '0;
    logic          lk_req = 0, lk_ack, lk_known;
    logic [23:0]   lk_icao = '0;
    logic [TW-1:0] lk_now = '0;
    logic          d_req = 0, d_ack, d_live;
    logic [5:0]    d_slot = '0;
    logic [TW-1:0] d_now = '0;
    rec_t          d_rec, rb_data;
    logic [5:0]    rb_addr = '0;
    logic [NAC-1:0] valid_o;
    logic          tw_en, t_clr;
    logic [17:0]   tw_addr;
    logic [31:0]   n_pos, n_cprfail, n_created, n_full;
    ab_trk dut (.t_busy (1'b0), .*);

    integer fo;
    // a DF11 all-call reply from icao at table time u
    task automatic df11(input logic [23:0] icao, input logic [TW-1:0] u);
        m_msg = '0;
        m_msg.bits[111:56] = {5'd11, 3'd5, icao, 24'd0};
        m_msg.icao = icao;
        m_msg.n = NW'(u) << TSH;
        s_now = u;
        m_valid = 1;
        @(negedge clk);
        while (!m_ready) @(negedge clk);
        m_valid = 0;
        repeat (200) @(negedge clk);
    endtask
    task automatic settle(input logic [TW-1:0] u);
        s_now = u;
        repeat (200) @(negedge clk);          // > 64 scrub visits
        $fwrite(fo, "V %h\n", valid_o);
    endtask
    task automatic dump(input logic [5:0] s, input logic [TW-1:0] u);
        d_slot = s; d_now = u; d_req = 1;
        @(negedge clk);
        while (!d_ack) @(negedge clk);
        d_req = 0;
        $fwrite(fo, "D %0d %0d %h\n", s, d_live, d_rec.icao);
        repeat (4) @(negedge clk);
    endtask

    initial begin
        string fout;
        if (!$value$plusargs("out=%s", fout)) fout = "out.txt";
        fo = $fopen(fout, "w");
        repeat (3) @(posedge clk);
        rst_n = 1;
        @(negedge clk);
        df11(24'hC0FFEE, 0);                   // slot 0
        df11(24'hABCDEF, 1);                   // slot 1
        settle(1);
        // both gone; ABCDEF comes back: the first slot not live is 0, its old slot 1 is freed
        df11(24'hABCDEF, EXP_T + 10);
        settle(EXP_T + 10);
        dump(0, EXP_T + 10);
        dump(1, EXP_T + 10);
        // unheard just under GONE_T: kept; at GONE_T: scrubbed
        settle(EXP_T + 10 + GONE_T - 1);
        settle(EXP_T + 10 + GONE_T);
        // 2^24 table ticks after it was last heard: must not be live again
        dump(0, EXP_T + 10);
        $fclose(fo);
        $finish;
    end
endmodule
