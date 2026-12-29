// Formal harness for net_engine, the stack's state machine.
//
// The solver plays everything around it: net_rx (ICMP/UDP/TCP frames arrive in free slots, ARP
// in its own descriptor, each staying put until the engine releases it), rmii_tx (busy after
// a start, for as long as the solver likes), the RX buffer (a fixed function of the address,
// one clock late, like the block RAM), and both apps (any datagrams on s_* and segments on
// ts_*, obeying AXI-Stream; tready on m_* / tm_* whenever they like).
//
// Proved for any number of cycles (k-induction):
//   p_start     tx_start only while rmii_tx is idle
//   p_half      no write ever lands in the TX buffer half rmii_tx is sending
//   p_rel       a slot is only released while it holds a frame, by the job that took it
//   p_arp_rel   the ARP descriptor is only released while it holds a packet
//   p_m_hold    m_tvalid holds until m_tready, with m_tdata/m_tlast/m_tuser unchanged
//   p_m_len     a datagram given to the app has exactly m_tuser.len bytes, and that is the
//               length in its descriptor
//   p_m_data    each byte given to the app is the RX buffer byte at 42 + its index in the slot
//   p_s_only    s_tready only in the states that take the app's bytes (PAY for UDP, SINK)
//   p_len       every frame sent is 42 bytes (ARP) or 34 + the ICMP length or 42 + the UDP
//               payload or 54 (58 with the MSS option) + the TCP payload, never more than
//               a 1500-byte IP datagram (the 2 KB half for ICMP)
//   TCP (the same rules on the TCP app's streams):
//   p_tm_hold   tm_tvalid holds until tm_tready, with tm_tdata/tm_tlast/tm_tuser unchanged
//   p_tm_len    a segment given to the TCP app has exactly tm_tuser.len bytes (one beat if
//               none), and that is the length in its descriptor
//   p_tm_data   each byte is the RX buffer byte at 34 + 4 x data offset + its index
//   p_tm_start  a segment is only handed over if the TCP app is ready and not sending
//   p_apps      m_* carries only UDP, tm_* only TCP; s_tready and ts_tready never together
//   p_nodata    a segment the TCP app marked nodata goes out without payload
//   p_mss       a segment the TCP app marked mss gets a 24-byte header ending in the MSS
//               option (02 04 TCP_MSS), and one not marked a 20-byte header
module engine_formal (
    input logic        clk,
    input logic        rst_n,
    input logic [1:0]  arrive,           // a frame completes in slot k (if it's free)
    input logic        arrive_arp,       // an ARP packet completes (if its descriptor is free)
    input net_pkg::desc_t d_in,
    input logic        tx_fin,           // rmii_tx finishes now (if busy)
    input logic        m_tready,
    input logic        s_tvalid,
    input logic [7:0]  s_tdata,
    input logic        s_tlast,
    input net_pkg::udp_tx_meta_t s_tuser,
    input logic        tm_tready,
    input logic        ts_tvalid,
    input logic [7:0]  ts_tdata,
    input logic        ts_tlast,
    input net_pkg::tcp_tx_meta_t ts_tuser
);
    import net_pkg::*;
    logic init = 1'b1;
    always @(posedge clk) init <= 1'b0;
    always @(*) if (init) assume (!rst_n);

    logic [47:0] my_mac = 48'h024A_4650_000A;
    logic [31:0] my_ip  = 32'hC0A8_070A;

    // ---- net_rx, modelled ---------------------------------------------------------------
    logic [1:0]  pend;
    logic        older;
    desc_t [1:0] desc;
    logic        rel, rel_slot;
    logic        arp_pend, arp_rel;
    desc_t       arp_desc;
    always_ff @(posedge clk) begin
        if (!rst_n) arp_pend <= 1'b0;
        else begin
            if (arp_rel) arp_pend <= 1'b0;
            if (arrive_arp && (!arp_pend || arp_rel) && d_in.kind inside {K_ARP_REQ, K_ARP_REP}) begin
                arp_pend <= 1'b1;
                arp_desc <= d_in;
            end
        end
    end
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            pend <= '0; older <= 1'b0;
        end else begin
            for (int k = 0; k < 2; k++) begin
                if (rel && rel_slot == k) pend[k] <= 1'b0;
                if (arrive[k] && !pend[k] && d_in.kind inside {K_ICMP, K_UDP, K_TCP} && !(arrive[1-k] && !pend[1-k] && k == 1)) begin
                    pend[k] <= 1'b1;
                    desc[k] <= d_in;
                    if (!pend[1-k] || (rel && rel_slot == 1-k)) older <= 1'(k);
                end
            end
            if (rel && pend[!rel_slot] && !(arrive[rel_slot] && !pend[rel_slot])) older <= !rel_slot;
        end
    end
    // descriptors as net_rx makes them
    function automatic logic ok_desc(input desc_t d);
        return d.kind inside {K_ARP_REQ, K_ARP_REP, K_ICMP, K_UDP, K_TCP} &&
               (d.kind != K_ICMP || (d.len >= 11'd8 && d.len <= 11'd2000)) &&
               (d.kind != K_UDP  || (d.len >= 11'd1 && d.len <= 11'd2000)) &&
               // a TCP header of 20..60 bytes, the segment inside the 2 KB slot
               (d.kind != K_TCP  || (d.doff >= 4'd5 && d.len <= 11'd1900));
    endfunction
    always @(*) assume (ok_desc(d_in));

    // ---- the RX buffer: byte = a function of the address, one clock late ----------------------
    logic [11:0] rb_addr;
    logic [7:0]  rb_data;
    function automatic logic [7:0] rbf(input logic [11:0] a);
        return a[7:0] ^ {a[11:8], a[3:0]};
    endfunction
    always_ff @(posedge clk) rb_data <= rbf(rb_addr);

    // ---- rmii_tx, modelled -----------------------------------------------------------------
    logic        tx_start, tx_busy, snd_half;
    logic [10:0] tx_len;
    always_ff @(posedge clk) begin
        if (!rst_n) tx_busy <= 1'b0;
        else if (tx_start) tx_busy <= 1'b1;
        else if (tx_fin)   tx_busy <= 1'b0;
    end

    // ---- the app's s_*: AXI-Stream, tuser held for the whole datagram ------------------
    logic        s_tready, s_wait, s_in;
    logic [7:0]  s_d;
    logic        s_l;
    udp_tx_meta_t s_u, s_pu;
    always_ff @(posedge clk) begin
        if (!rst_n) begin s_wait <= 1'b0; s_in <= 1'b0; end
        else begin
            s_wait <= s_tvalid && !s_tready;
            if (s_tvalid && s_tready) begin s_in <= !s_tlast; s_pu <= s_tuser; end
        end
        s_d <= s_tdata; s_l <= s_tlast; s_u <= s_tuser;
    end
    always @(*) if (!init && rst_n) begin
        if (s_wait) assume (s_tvalid && s_tdata == s_d && s_tlast == s_l && s_tuser == s_u);
        if (s_in && s_tvalid) assume (s_tuser == s_pu);
    end
    // ---- the TCP app's ts_*: the same rules ---------------------------------------------------
    logic        ts_tready, ts_wait, ts_in, ts_nd;
    logic [7:0]  ts_d;
    logic        ts_l;
    tcp_tx_meta_t ts_u, ts_pu;
    logic         ts_ms;                 // the segment's mss bit, from its first beat
    always_ff @(posedge clk) begin
        if (!rst_n) begin ts_wait <= 1'b0; ts_in <= 1'b0; end
        else begin
            ts_wait <= ts_tvalid && !ts_tready;
            if (ts_tvalid && ts_tready) begin ts_in <= !ts_tlast; ts_pu <= ts_tuser; end
            if (ts_tvalid && ts_tready && !ts_in) begin ts_nd <= ts_tuser.nodata; ts_ms <= ts_tuser.mss; end
        end
        ts_d <= ts_tdata; ts_l <= ts_tlast; ts_u <= ts_tuser;
    end
    always @(*) if (!init && rst_n) begin
        if (ts_wait) assume (ts_tvalid && ts_tdata == ts_d && ts_tlast == ts_l && ts_tuser == ts_u);
        if (ts_in && ts_tvalid) assume (ts_tuser == ts_pu);
        // nodata: the segment is one beat
        if (ts_tvalid && ts_tuser.nodata) assume (ts_tlast);
    end

    // ---- the DUT ----------------------------------------------------------------------------
    logic        tb_we, m_tvalid, m_tlast;
    logic [11:0] tb_addr;
    logic [7:0]  tb_data, m_tdata;
    udp_rx_meta_t m_tuser;
    logic        tm_tvalid, tm_tlast;
    logic [7:0]  tm_tdata;
    tcp_rx_meta_t tm_tuser;
    logic [15:0] arp_tx, icmp_tx, udp_rx, udp_tx, udp_drop, tcp_rx, tcp_tx;
    net_engine #(.ARP_TIMEOUT (3), .ARP_TRIES (2), .ARP_ENTRIES (2)) dut (
        .clk, .rst_n, .my_mac, .my_ip, .pend, .older, .desc, .rel, .rel_slot,
        .arp_pend, .arp_desc, .arp_rel,
        .rb_addr, .rb_data, .tb_we, .tb_addr, .tb_data, .tx_start, .tx_len, .tx_busy,
        .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser,
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser, .s_tsreq (1'b0), .tx_tag (),
        .tm_tvalid, .tm_tready, .tm_tdata, .tm_tlast, .tm_tuser,
        .ts_tvalid, .ts_tready, .ts_tdata, .ts_tlast, .ts_tuser,
        .arp_tx, .icmp_tx, .udp_rx, .udp_tx, .udp_drop, .tcp_rx, .tcp_tx
    );
    always_ff @(posedge clk) if (tx_start) snd_half <= tb_addr[11];
    logic [3:0]   optw;                  // TCP header bytes 54..57 written for this frame
    logic [10:0]  hwa;
    assign hwa = tb_addr[10:0] - 11'd54;
    always_ff @(posedge clk)
        if (!rst_n || dut.st == 4'd0) optw <= '0;
        else if (tb_we && dut.st == 4'd1 && dut.jk == 3'd4 && tb_addr[10:0] >= 11'd54 &&
                 tb_addr[10:0] <= 11'd57)
            optw[hwa[1:0]] <= 1'b1;

    // ---- properties ---------------------------------------------------------------------------
    logic        m_wait;
    logic [7:0]  m_d;
    logic        m_l;
    udp_rx_meta_t m_u;
    logic [10:0] m_n;                    // bytes of the current datagram given so far
    always_ff @(posedge clk) begin
        if (!rst_n) begin m_wait <= 1'b0; m_n <= '0; end
        else begin
            m_wait <= m_tvalid && !m_tready;
            if (m_tvalid && m_tready) m_n <= m_tlast ? '0 : m_n + 11'd1;
            if (tm_tvalid && tm_tready) m_n <= tm_tlast ? '0 : m_n + 11'd1;
        end
        m_d <= m_tdata; m_l <= m_tlast; m_u <= m_tuser;
    end
    logic        tm_wait;
    logic [7:0]  tm_d;
    logic        tm_l;
    tcp_rx_meta_t tm_u;
    always_ff @(posedge clk) begin
        if (!rst_n) tm_wait <= 1'b0;
        else        tm_wait <= tm_tvalid && !tm_tready;
        tm_d <= tm_tdata; tm_l <= tm_tlast; tm_u <= tm_tuser;
    end
    logic udp_st;                        // the states that take the UDP app's bytes
    assign udp_st = (dut.st == 4'd3 && dut.jk != 3'd4) || dut.st == 4'd8;
    kind_t cd_kind;                      // the received frame IDLE would pick
    assign cd_kind = dut.cd.kind;
    desc_t jd;                           // the descriptor of the job's slot
    assign jd = desc[dut.j_slot];
    logic [10:0] t_at;                   // where the job's TCP payload starts
    assign t_at = 11'(L4) + {5'd0, jd.doff, 2'b00};
    always @(*) if (!init && rst_n) begin
        p_start:  assert (!tx_start || !tx_busy);
        p_half:   assert (!(tb_we && tx_busy) || tb_addr[11] != snd_half);
        p_arp_rel: assert (!arp_rel || (arp_pend && dut.st == 4'd0));
        p_rel:    assert (!rel || (pend[rel_slot] && (dut.st == 4'd0 || rel_slot == dut.j_slot)));
        p_m_hold: assert (!m_wait || (m_tvalid && m_tdata == m_d && m_tlast == m_l && m_tuser == m_u));
        p_m_len:  assert (!(m_tvalid && m_tlast) || m_n == m_tuser.len - 11'd1);
        p_m_len2: assert (!m_tvalid || (m_tuser.len == desc[dut.j_slot].len && m_n < m_tuser.len));
        p_m_data: assert (!m_tvalid || m_tdata == rbf({dut.j_slot, 11'(UDP_PAY) + m_n}));
        p_s_only: assert (!s_tready || udp_st);
        p_len:    assert (!tx_start || tx_len == (dut.jk inside {3'd0, 3'd1} ? 11'(ARP_END) :
                          dut.jk == 3'd2 ? 11'(L4) + dut.j_len : dut.jk == 3'd3 ?
                          11'(UDP_PAY) + dut.j_len : 11'(TCP_PAY) + (ts_ms ? 11'd4 : 11'd0) + dut.j_len));
        p_len2:   assert (!tx_start || dut.jk inside {3'd0, 3'd1} || dut.j_len <= (dut.jk == 3'd3 ?
                          11'(MAX_UDP_PAY) : dut.jk == 3'd4 ? 11'(MAX_TCP_PAY) - (ts_ms ? 11'd4 : 11'd0) : 11'd2000));
        // TCP
        p_tm_hold:  assert (!tm_wait || (tm_tvalid && tm_tdata == tm_d && tm_tlast == tm_l && tm_tuser == tm_u));
        p_tm_len:   assert (!(tm_tvalid && tm_tlast) || m_n == (tm_tuser.len == '0 ? 11'd0 : tm_tuser.len - 11'd1));
        p_tm_len2:  assert (!tm_tvalid || (tm_tuser.len == jd.len && (m_n < tm_tuser.len || m_n == '0)));
        p_tm_data:  assert (!tm_tvalid || tm_tdata == rbf({dut.j_slot, t_at + m_n}));
        p_tm_start: assert (!(dut.st == 4'd0 && dut.rx_go && cd_kind == K_TCP) || (tm_tready && !ts_tvalid));
        p_apps:     assert (!(m_tvalid && tm_tvalid) && !(m_tvalid && jd.kind != K_UDP) &&
                            !(tm_tvalid && jd.kind != K_TCP) && !(s_tready && ts_tready));
        p_ts_only:  assert (!ts_tready || (dut.st == 4'd3 && dut.jk == 3'd4));
        p_nodata:   assert (!(tx_start && dut.jk == 3'd4 && ts_nd) || dut.j_len == '0);
        p_mss:      assert (!(tb_we && dut.st == 4'd1 && dut.jk == 3'd4) ||
                            (tb_addr[10:0] == 11'd46 ? tb_data == (ts_ms ? 8'h60 : 8'h50) :
                             tb_addr[10:0] < 11'd54  ? 1'b1 :
                             !ts_ms ? 1'b0 :
                             tb_addr[10:0] == 11'd54 ? tb_data == 8'd2 :
                             tb_addr[10:0] == 11'd55 ? tb_data == 8'd4 :
                             tb_addr[10:0] == 11'd56 ? tb_data == 8'(TCP_MSS >> 8) :
                             tb_addr[10:0] == 11'd57 ? tb_data == 8'(TCP_MSS) : 1'b0));
        p_mss2:     assert (!(tx_start && dut.jk == 3'd4) || optw == (ts_ms ? 4'hF : 4'h0));
    end

    // helpers for the induction (net_engine states: 0 IDLE 1 HDR 2 COPY 3 PAY 4 PATCH 5 SEND
    // 6 DELIV_F 7 DELIV_V 8 SINK; jobs 0 ARP reply 1 ARP request 2 ICMP 3 UDP 4 TCP)
    always @(*) if (!init && rst_n) begin
        h_st:    assert (dut.st <= 4'd8);
        h_jk:    assert ((dut.st != 4'd3 || dut.jk inside {3'd3, 3'd4}) && (dut.st != 4'd2 || dut.jk == 3'd2) &&
                         dut.jk <= 3'd4);
        h_half:  assert (!tx_busy || snd_half != dut.tb_half);
        h_slot:  assert (!(dut.st inside {4'd2, 4'd6, 4'd7} || (dut.st == 4'd1 && dut.jk == 2'd2)) ||
                         (pend[dut.j_slot] && desc[dut.j_slot].len == dut.j_len));
        h_copy:  assert (!(dut.st == 4'd2) || (dut.jk == 2'd2 && dut.i <= 11'(L4) + dut.j_len &&
                         dut.i >= 11'(L4) && (!dut.cv || dut.ca + 11'd1 == dut.i)));
        h_desc0: assert (!pend[0] || (ok_desc(desc[0]) && desc[0].kind inside {K_ICMP, K_UDP, K_TCP}));
        h_desc1: assert (!pend[1] || (ok_desc(desc[1]) && desc[1].kind inside {K_ICMP, K_UDP, K_TCP}));
        h_desca: assert (!arp_pend || arp_desc.kind inside {K_ARP_REQ, K_ARP_REP});
        h_cv:    assert (dut.st == 4'd2 || !dut.cv);
        h_copy2: assert (!(dut.st == 4'd2 && dut.i == 11'(L4)) || !dut.cv);
        h_kind:  assert (!(dut.st inside {4'd6, 4'd7}) || jd.kind == (dut.j_tcp ? K_TCP : K_UDP));
        h_kind2: assert (!(dut.st inside {4'd1, 4'd2} && dut.jk == 3'd2) || desc[dut.j_slot].kind == K_ICMP);
        h_dlv:   assert (!(dut.st inside {4'd6, 4'd7}) || dut.j_tcp || (dut.i == 11'(UDP_PAY) + m_n &&
                         m_n < dut.j_len && dut.m_tuser.len == dut.j_len &&
                         dut.j_last == 11'(UDP_PAY - 1) + dut.j_len));
        h_dlvt:  assert (!(dut.st inside {4'd6, 4'd7}) || !dut.j_tcp || (dut.i == t_at + m_n &&
                         (m_n < dut.j_len || m_n == '0) && dut.tm_tuser.len == dut.j_len &&
                         dut.j_last == t_at + (dut.j_len == '0 ? 11'd0 : dut.j_len - 11'd1)));
        h_dlv2:  assert (!(dut.st == 4'd7) || rb_data == rbf({dut.j_slot, dut.i}));
        h_mn:    assert (dut.st inside {4'd6, 4'd7} || m_n == '0);
        h_icmp:  assert (!(dut.jk == 3'd2 && dut.st inside {4'd1, 4'd2, 4'd4, 4'd5}) ||
                         (dut.j_len >= 11'd8 && dut.j_len <= 11'd2000));
        h_udp:   assert (!(dut.jk == 3'd3 && dut.st inside {4'd1, 4'd3, 4'd4, 4'd5}) ||
                         dut.j_len <= 11'(MAX_UDP_PAY));
        h_tcp:   assert (!(dut.jk == 3'd4 && dut.st inside {4'd1, 4'd3, 4'd4, 4'd5}) ||
                         dut.j_len <= 11'(MAX_TCP_PAY) - dut.topt);
        h_ms:    assert (!(dut.jk == 3'd4 && dut.st inside {4'd1, 4'd4, 4'd5}) || dut.j_mss == ts_ms);
        h_optw:  assert (!(dut.jk == 3'd4 && dut.st inside {4'd3, 4'd4, 4'd5}) ||
                         optw == (dut.st == 4'd3 ? 4'h0 : dut.j_mss ? 4'hF : 4'h0));
        h_optw2: assert (!(dut.jk == 3'd4 && dut.st == 4'd1) ||
                         optw == (dut.i <= 11'd54 ? 4'h0 : dut.i == 11'd55 ? 4'h1 :
                                  dut.i == 11'd56 ? 4'h3 : 4'h7));
        h_optw3: assert (!(dut.jk == 3'd4 && dut.st == 4'd1) || dut.j_mss || dut.i <= 11'd53);
        h_ms2:   assert (!(dut.jk == 3'd4 && dut.st == 4'd3) || (ts_in ? dut.j_mss == ts_ms :
                         (ts_wait && ts_u.mss == dut.j_mss)));
        h_hdr:   assert (!(dut.st == 4'd1) || dut.i <= dut.hdr_last);
        h_txlen: assert (!(dut.st inside {4'd2, 4'd4, 4'd5}) || dut.tx_len == (dut.jk inside {3'd0, 3'd1} ?
                         11'(ARP_END) : dut.jk == 3'd2 ? 11'(L4) + dut.j_len : dut.jk == 3'd3 ?
                         11'(UDP_PAY) + dut.j_len : 11'(TCP_PAY) + dut.topt + dut.j_len));
        h_patch: assert (!(dut.st == 4'd4) || dut.jk inside {3'd2, 3'd3, 3'd4});
        h_send:  assert (!(dut.st == 4'd5 && dut.jk inside {3'd0, 3'd1}) || dut.tx_len == 11'(ARP_END));
        h_sin:   assert (!udp_st || !s_wait || s_tvalid);
        h_sin2:  assert (udp_st || !s_in);
        h_tsin:  assert ((dut.st == 4'd3 && dut.jk == 3'd4) || !ts_in);
        h_nd:    assert (!(dut.jk == 3'd4 && dut.st inside {4'd1, 4'd4, 4'd5}) || dut.j_nodata == ts_nd);
        h_nd2:   assert (!(dut.jk == 3'd4 && dut.st == 4'd3) || (ts_in ? (!dut.j_nodata && !ts_nd) :
                         (ts_wait && ts_u.nodata == dut.j_nodata)));
        h_nd3:   assert (!(dut.jk == 3'd4 && dut.st inside {4'd1, 4'd3, 4'd4, 4'd5} && dut.j_nodata) || dut.j_len == '0);
        h_tmn:   assert (dut.st inside {4'd6, 4'd7} || !tm_wait);
    end

    always @(*) if (!init && rst_n) begin
        c_ping: cover (tx_start && dut.jk == 2'd2 && dut.j_len == 11'd8);
        c_udp:  cover (m_tvalid && m_tready && m_tlast && m_tuser.len == 11'd2);
        c_send: cover (tx_start && dut.jk == 2'd3 && dut.j_len == 11'd2);
        c_arpq: cover (tx_start && dut.jk == 2'd1);
        c_drop: cover (dut.st == 4'd8 && s_tvalid && s_tlast);
        c_tcpi: cover (tm_tvalid && tm_tready && tm_tlast && tm_tuser.len == 11'd2 && jd.doff == 4'd6);
        c_tcp0: cover (tm_tvalid && tm_tready && tm_tlast && tm_tuser.len == 11'd0);
        c_tcpo: cover (tx_start && dut.jk == 3'd4 && dut.j_len == 11'd2);
        c_tcpn: cover (tx_start && dut.jk == 3'd4 && dut.j_len == 11'd0);
    end
endmodule
