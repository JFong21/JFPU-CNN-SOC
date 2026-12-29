// Block testbench of md_engine: datagrams from a file go in on the stack's app port (m_*), the
// datagrams the engine sends (s_*) go to a file. The testbench plays the stack's side of the
// contract (netstack/rtl/net_engine.sv): it never starts handing a datagram over while s_tvalid
// is up, it doesn't take the engine's bytes while it is handing one over, and it stamps the
// datagrams sent with s_tsreq (tx_ts_v a few clocks after their last byte).
//   +in=<file>     lines "<dport> <sip hex> <sport> <ts> <len>" then len hex bytes
//   +out=<file>    lines "<dip hex> <dport> <sport> <tsreq> <len> <hex bytes...>"
//   +gap=<pct>     clocks without tvalid inside a datagram
//   +stall=<pct>   clocks without s_tready
//   +space=<n>     clocks after a datagram's last byte before the next one may start (default 0)
//   +quiet=<0|1>   then also wait until the engine has nothing left to send (default 1: each
//                  update follows one datagram, as in the model; 0: back to back, so updates
//                  fold several datagrams together)
//   +seed=<n>
// The run ends 20,000 clocks after the last input with nothing sent.
`timescale 1ns/1ps
module md_tb #(
    parameter int NSYM     = 8,
    parameter int LEVELS   = 1024,
    parameter int HB       = 10,
    parameter int WAYS     = 4,
    parameter int REQ_WAIT = 32'h7FFF_FFFF
);
    import net_pkg::*;
    logic clk = 1'b0, rst_n = 1'b0;
    always #10 clk = !clk;

    logic                  m_tvalid = 1'b0, m_tready, m_tlast = 1'b0;
    logic [7:0]            m_tdata = '0;
    udp_rx_meta_t          m_tuser = '0;
    logic [79:0]           m_tts = '0;
    logic                  s_tvalid, s_tready = 1'b0, s_tlast, s_tsreq;
    logic [7:0]            s_tdata;
    udp_tx_meta_t          s_tuser;
    logic                  tx_ts_v = 1'b0;
    logic [79:0]           tx_ts = '0;
    logic [31:0]           now = '0;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [md_pkg::NSTAT-1:0][31:0] stats;
    logic [NSYM-1:0][31:0] bid_px, ask_px;
    logic                  gap_wait;
    /* verilator lint_on UNUSEDSIGNAL */

    md_engine #(.NSYM (NSYM), .LEVELS (LEVELS), .HB (HB), .WAYS (WAYS), .REQ_WAIT (REQ_WAIT)) dut (
        .clk, .rst_n, .now, .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser, .m_tts,
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser, .s_tsreq, .tx_ts_v, .tx_ts,
        .rx_pend (delivering), .stats, .bid_px, .ask_px, .gap_wait
    );

    int gap_pct = 0, stall_pct = 0, seed = 1, space = 0, quiet = 1, fo;
    bit delivering = 1'b0;
    always @(posedge clk) now <= now + 1;

    // ---- the engine's datagrams ------------------------------------------------------------------
    byte unsigned ob [2048];
    int  on = 0, last_out = 0, n_out = 0, stamp_at = -1;
    always @(negedge clk) begin
        tx_ts_v = 1'b0;
        if (stamp_at == 0) begin tx_ts_v = 1'b1; tx_ts = {48'd0, now}; end
        if (stamp_at >= 0) stamp_at = stamp_at - 1;
        // signals change here, at the falling edge; the engine samples them at the rising one
        s_tready = !delivering && ($urandom_range(99) >= stall_pct);
        if (s_tvalid && s_tready) begin                 // a beat at the next rising edge
            ob[on] = s_tdata;
            on = on + 1;
            if (s_tlast) begin
                $fwrite(fo, "%08x %0d %0d %0d %0d", s_tuser.dip, s_tuser.dport, s_tuser.sport, s_tsreq, on);
                for (int i = 0; i < on; i++) $fwrite(fo, " %02x", ob[i]);
                $fwrite(fo, "\n");
                if (s_tsreq) stamp_at = 40 + $urandom_range(200);
                on = 0;
                n_out++;
            end
            last_out = int'(now);
        end
    end

    // ---- the rules the stack relies on, checked every clock ------------------------------------------
    // s_*: once s_tvalid is up it stays up, with the same byte, tlast, tuser and tsreq, until taken.
    // The engine never raises s_tvalid while it is in the middle of taking a datagram (between a
    // datagram's first byte and its last it may not wait for the output).
    logic         s_wait = 1'b0, s_tsreq_q;
    logic [7:0]   s_tdata_q;
    logic         s_tlast_q;
    udp_tx_meta_t s_tuser_q;
    int           n_rule = 0;
    always @(negedge clk) if (rst_n) begin
        if (s_wait && !(s_tvalid && s_tdata == s_tdata_q && s_tlast == s_tlast_q &&
                        s_tuser == s_tuser_q && s_tsreq == s_tsreq_q)) begin
            $display("RULE %0d: s_* changed before it was taken", now); n_rule++;
        end
        // (EOP here is the previous datagram's end: one clock, more only while the book finishes
        // its last message)
        if (delivering && m_tvalid && !m_tready && !(dut.u_rx.st == 4'd2 || dut.u_rx.st == 4'd6 ||
                                                     dut.u_rx.st == 4'd7 ||
                                                     (dut.u_rx.st == 4'd10 && dut.eop_rdy == dut.book_idle))) begin
            $display("RULE %0d: the parser holds a datagram for no reason (state %0d)", now, dut.u_rx.st);
            n_rule++;
        end
    end
    always @(posedge clk) begin
        s_wait <= s_tvalid && !s_tready;
        s_tdata_q <= s_tdata; s_tlast_q <= s_tlast; s_tuser_q <= s_tuser; s_tsreq_q <= s_tsreq;
    end

    // ---- datagrams in --------------------------------------------------------------------------------
    initial begin
        string fin, fout;
        int fd, dport, sport, ts, len, r;
        int unsigned sip;
        byte unsigned b [2048];
        if (!$value$plusargs("in=%s", fin)) $fatal(1, "+in=");
        if (!$value$plusargs("out=%s", fout)) $fatal(1, "+out=");
        void'($value$plusargs("gap=%d", gap_pct));
        void'($value$plusargs("stall=%d", stall_pct));
        void'($value$plusargs("seed=%d", seed));
        void'($value$plusargs("space=%d", space));
        void'($value$plusargs("quiet=%d", quiet));
        void'($urandom(seed));
        fd = $fopen(fin, "r");
        fo = $fopen(fout, "w");
        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        while (dut.u_book.st != 4'd0) @(posedge clk);       // the books' clear sweep
        forever begin
            r = $fscanf(fd, "%d %h %d %d %d", dport, sip, sport, ts, len);
            if (r != 5) break;
            for (int i = 0; i < len; i++) r = $fscanf(fd, "%h", b[i]);
            // the stack: not while the engine is sending
            @(negedge clk);
            while (s_tvalid) @(negedge clk);
            delivering = 1'b1;
            m_tuser = '{sip: sip, sport: 16'(sport), dport: 16'(dport), len: 11'(len)};
            m_tts = {48'd0, 32'(ts)};
            for (int i = 0; i < len; i++) begin
                bit ok;
                while ($urandom_range(99) < gap_pct) begin m_tvalid = 1'b0; @(negedge clk); end
                m_tvalid = 1'b1; m_tdata = b[i]; m_tlast = i == len - 1;
                do begin
                    ok = m_tready;                      // the beat happens at the next rising edge
                    @(negedge clk);
                end while (!ok);
            end
            m_tvalid = 1'b0; m_tlast = 1'b0;
            delivering = 1'b0;
            repeat (space + $urandom_range(3)) @(negedge clk);
            if (quiet)
                while (dut.u_rx.st != 0 || !dut.book_idle || dut.tst != 0 || dut.dirty ||
                       dut.pend_req || dut.pend_rep || !dut.wire_free) @(negedge clk);
        end
        last_out = int'(now);
        while (int'(now) - last_out < 20000) @(posedge clk);
        if (n_rule == 0) $display("DONE out=%0d cycles=%0d", n_out, now);
        else             $display("FAILED %0d rule breaks", n_rule);
        $fclose(fo);
        $finish;
    end
endmodule
