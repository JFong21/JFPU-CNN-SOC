// Self-checking testbench for gps_udp (run by gps/dv/test_gps.py::test_udp with verilator
// --binary): datagrams in order, lost ones (gaps of 1, 2 and 64 datagrams), a jump of 65 and one
// backwards (errors, no filler), datagrams to another port and a too-short one, all while the
// FIFO side says "full" at random. Every byte that comes out is checked against a model
// queue, and the three counters at the end.
`timescale 1ns/1ps
module tb_gps_udp;
    logic clk = 0, rst_n = 0;
    always #10 clk = ~clk;

    logic        m_tvalid = 0, m_tready, m_tlast = 0;
    logic [7:0]  m_tdata = 0;
    net_pkg::udp_rx_meta_t m_tuser = '0;
    logic        w_push, w_full = 0;
    logic [7:0]  w_data;
    logic [15:0] pkts, lost, errs;

    gps_udp #(.PORT(16'd1575)) dut (.*);

    byte unsigned expq[$];
    int errors = 0, got = 0;
    int unsigned rng = 1;
    function automatic int unsigned rnd();
        rng = rng * 1103515245 + 12345;
        return rng >> 16;
    endfunction

    always @(posedge clk) if (m_tvalid && m_tready && dbg) $display("%0t beat %02x last %0d hdr %0d", $time, m_tdata, m_tlast, dut.hdr);
    bit dbg = 0;
    // the FIFO: full now and then; check every byte pushed
    always @(posedge clk) begin
        if (rst_n && w_push && !w_full) begin
            if (expq.size() == 0) begin
                $display("FAIL: unexpected byte %02x", w_data);
                errors++;
            end else begin
                automatic byte unsigned e = expq.pop_front();
                if (e != w_data) begin
                    if (errors < 10) $display("FAIL: byte %0d is %02x, expected %02x", got, w_data, e);
                    errors++;
                end
            end
            got++;
        end
        w_full <= (rnd() % 7) == 0;
    end

    // one datagram: 4 sequence bytes then n data bytes; random gaps between beats
    task automatic send(input int port, input int unsigned seq, input int n, input byte unsigned b0);
        m_tuser.dport = 16'(port);
        m_tuser.len   = 11'(n + 4);
        // drive at the falling edge; the beat moves at the next rising edge if m_tready is up
        for (int i = 0; i < n + 4; i++) begin
            @(negedge clk);
            while ((rnd() % 4) == 0) @(negedge clk);
            m_tvalid = 1'b1;
            m_tdata  = (i < 4) ? 8'(seq >> (8 * (3 - i))) : 8'(b0 + 8'(i - 4));
            m_tlast  = (i == n + 3);
            #1;
            while (!m_tready) begin
                @(negedge clk);
                #1;
            end
            @(posedge clk);
            #1;
            m_tvalid = 1'b0;
            m_tlast  = 1'b0;
        end
    endtask

    task automatic expect_data(input int n, input byte unsigned b0);
        for (int i = 0; i < n; i++) expq.push_back(byte'(b0 + i));
    endtask
    task automatic expect_fill(input int n);
        for (int i = 0; i < n; i++) expq.push_back(8'h00);
    endtask

    initial begin
        int unsigned s;
        repeat (5) @(posedge clk);
        rst_n = 1;
        s = 1000;
        // in order (the first datagram sets the expected number, whatever it is)
        for (int i = 0; i < 4; i++) begin
            expect_data(64, 8'(i * 16)); send(1575, s, 64, 8'(i * 16)); s++;
        end
        // not ours: dropped, no effect on the sequence
        send(1576, s + 7, 64, 8'h55);
        // one lost: 64 filler bytes before the next datagram's data
        s++;
        expect_fill(64); expect_data(64, 8'h40); send(1575, s, 64, 8'h40); s++;
        // two lost, then a different size: the filler takes the new datagram's size
        s += 2;
        expect_fill(2 * 32); expect_data(32, 8'h80); send(1575, s, 32, 8'h80); s++;
        // 64 lost: the most that is filled
        s += 64;
        expect_fill(64 * 16); expect_data(16, 8'h10); send(1575, s, 16, 8'h10); s++;
        // 65 lost: an error, no filler, the stream carries on from there
        s += 65;
        expect_data(16, 8'h20); send(1575, s, 16, 8'h20); s++;
        // backwards: an error, no filler
        expect_data(16, 8'h30); send(1575, s - 10, 16, 8'h30); s = s - 9;
        // in order again
        expect_data(48, 8'h60); send(1575, s, 48, 8'h60); s++;
        // a datagram that is only a sequence number: counted, no data
        send(1575, s, 0, 8'h00); s++;
        expect_data(8, 8'h70); send(1575, s, 8, 8'h70); s++;
        repeat (200) @(posedge clk);
        if (expq.size() != 0) begin
            $display("FAIL: %0d bytes never came out", expq.size());
            errors++;
        end
        if (pkts != 12) begin $display("FAIL: pkts %0d, expected 12", pkts); errors++; end
        if (lost != 67) begin $display("FAIL: lost %0d, expected 67", lost); errors++; end
        if (errs != 2)  begin $display("FAIL: errs %0d, expected 2", errs); errors++; end
        if (errors == 0) $display("PASS gps_udp: %0d bytes checked, pkts %0d lost %0d errs %0d", got, pkts, lost, errs);
        $finish;
    end

    initial begin
        #50ms $display("FAIL: timeout");
        $finish;
    end
endmodule
