// Block testbench of the threat detector (ids_engine without netstack). Reads +in=<file>:
//   F <n> <hex bytes>              a frame (no FCS) on the sniffer's tap, as rmii_rx gives it:
//                                  sof, a byte every 4 clocks, eof with a good FCS; then +gap
//                                  clocks (default 48: 12 byte times, the wire's minimum)
//   B <n> <hex bytes>              the same with a bad FCS
//   C <sip> <sport> <n> <hex>      a datagram to port 9300 on the app stream (sip hex); waits
//                                  for its reply (the next datagram out not starting 0x49 'I')
//   I                              wait until the engine is idle
// Every datagram the engine sends goes to +out=<file>: "D <dip hex> <dport> <sport> <n> <hex>".
// +stall=<percent>  s_tready low that often; +mgap=<percent> m_tvalid gaps.
`timescale 1ns/1ps
module ids_tb #(
    parameter int NPOS = 1024,
    parameter int FB   = 8,
    parameter int RL   = 14,
    parameter int AF   = 9
);
    import net_pkg::*;
    logic clk = 1'b0, rst_n = 1'b0;
    always #10 clk = !clk;
    int cyc = 0;
    always @(posedge clk) cyc <= cyc + 1;

    logic        sof = 0, bv = 0, eof = 0, fcs_ok = 0;
    logic [7:0]  bd = 0;
    logic [10:0] bn = 0, len = 0;
    logic        m_tvalid = 0, m_tready, m_tlast = 0, s_tvalid, s_tready = 1, s_tlast;
    logic [7:0]  m_tdata = 0, s_tdata;
    udp_rx_meta_t m_tuser = '0;
    udp_tx_meta_t s_tuser;
    logic [ids_pkg::NSTAT-1:0][31:0] stats;
    logic idle, alert_pulse;
    ids_engine #(.NPOS (NPOS), .FB (FB), .RL (RL), .AF (AF)) dut (
        .clk, .rst_n, .my_mac (48'h02_4A_46_50_00_0A),
        .rx_sof (sof), .rx_bv (bv), .rx_bd (bd), .rx_bn (bn), .rx_eof (eof), .rx_fcs_ok (fcs_ok), .rx_len (len),
        .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser,
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser, .stats, .idle, .alert_pulse
    );

    int stall = 0, mgap = 0, gap = 48, fo, maxcyc = 50_000_000;
    always @(posedge clk) if (cyc == maxcyc) begin
        $display("TIMEOUT at %0d parse %0d ts %0d fn %0d rp_pend %0d c_wait %0d d_v %0d m_idle %0d", cyc, dut.u_parse.st,
                 dut.u_ctl.ts, dut.u_ctl.fn, dut.u_ctl.rp_pend, dut.u_ctl.c_wait, dut.d_v, dut.m_idle);
        $finish;
    end
    // ---- datagrams out ----
    byte unsigned ob [2048];
    udp_tx_meta_t hold_u;
    int on = 0, n_replies = 0;
    // mid-clock: the DUT's outputs are settled; s_tready set now is what the next edge sees
    bit rdy;
    always @(negedge clk) begin
        rdy = $urandom_range(99) >= stall;
        s_tready <= rdy;
        if (s_tvalid && rdy) begin
            // the stack's rule: tuser held from the first beat to tlast
            if (on == 0) hold_u = s_tuser;
            else if (s_tuser != hold_u) $display("RULE tuser moved %0d on %0d %h %h", cyc, on, s_tuser, hold_u);
            ob[on] = s_tdata; on++;
            if (s_tlast) begin
                $fwrite(fo, "D %08x %0d %0d %0d", s_tuser.dip, s_tuser.dport, s_tuser.sport, on);
                for (int i = 0; i < on; i++) $fwrite(fo, " %02x", ob[i]);
                $fwrite(fo, "\n");
                if (ob[0] != 8'h49) n_replies++;
                on = 0;
            end
        end
    end

    byte unsigned b [2048];
    task automatic frame(input int n, input bit good);
        int m;
        m = n < 60 ? 60 : n;
        for (int i = n; i < m; i++) b[i] = 0;
        @(posedge clk); sof <= 1;
        @(posedge clk); sof <= 0;
        for (int i = 0; i < m + 4; i++) begin
            repeat (3) @(posedge clk);
            bv <= 1; bd <= i < m ? b[i] : 8'hA5; bn <= 11'(i);
            @(posedge clk); bv <= 0;
        end
        @(posedge clk); eof <= 1; fcs_ok <= good; len <= 11'(m + 4);
        @(posedge clk); eof <= 0;
        repeat (gap) @(posedge clk);
    endtask

    task automatic ctl(input logic [31:0] sip, input int sport, input int n);
        int r0;
        r0 = n_replies;
        for (int i = 0; i < n; i++) begin
            while ($urandom_range(99) < mgap) @(posedge clk);
            m_tvalid <= 1; m_tdata <= b[i]; m_tlast <= i == n - 1;
            m_tuser <= '{sip: sip, sport: 16'(sport), dport: 16'd9300, len: 11'(n)};
            @(posedge clk);
            while (!m_tready) @(posedge clk);
            m_tvalid <= 0; m_tlast <= 0;
        end
        while (n_replies == r0) @(posedge clk);
    endtask

    initial begin
        string fin, fout, kind;
        int fd, n, sport;
        logic [31:0] sip;
        if (!$value$plusargs("in=%s", fin)) $fatal(1, "+in=");
        if (!$value$plusargs("out=%s", fout)) $fatal(1, "+out=");
        void'($value$plusargs("stall=%d", stall));
        void'($value$plusargs("mgap=%d", mgap));
        void'($value$plusargs("gap=%d", gap));
        void'($value$plusargs("maxcyc=%d", maxcyc));
        fd = $fopen(fin, "r");
        fo = $fopen(fout, "w");
        repeat (5) @(posedge clk);
        rst_n <= 1;
        repeat (5) @(posedge clk);
        while ($fscanf(fd, "%s", kind) == 1) begin
            if (kind == "F" || kind == "B") begin
                void'($fscanf(fd, "%d", n));
                for (int i = 0; i < n; i++) void'($fscanf(fd, "%h", b[i]));
                frame(n, kind == "F");
            end else if (kind == "C") begin
                void'($fscanf(fd, "%h %d %d", sip, sport, n));
                for (int i = 0; i < n; i++) void'($fscanf(fd, "%h", b[i]));
                ctl(sip, sport, n);
            end else if (kind == "I") begin
                repeat (4) @(posedge clk);
                while (!idle) @(posedge clk);
            end
        end
        repeat (4) @(posedge clk);
        while (!idle) @(posedge clk);
        repeat (50) @(posedge clk);
        $fclose(fo);
        $display("STATS %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d", stats[0], stats[1],
                 stats[2], stats[3], stats[4], stats[5], stats[6], stats[7], stats[8], stats[9], stats[10],
                 stats[11], stats[12], stats[13], stats[14], stats[15]);
        $display("DONE %0d", cyc);
        $finish;
    end
endmodule
