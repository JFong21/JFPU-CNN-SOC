// Formal harness for net_engine, the stack's state machine.
//
// The solver plays everything around it: net_rx (ICMP/UDP frames arrive in free slots, ARP in
// its own descriptor, each staying put until the engine releases it), rmii_tx (busy after a
// start, for as long as the solver likes), the RX buffer (a fixed function of the address,
// one clock late, like the block RAM), and the app (any datagrams on s_*, obeying
// AXI-Stream; tready on m_* whenever it likes).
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
//   p_s_only    s_tready only in the states that take the app's bytes (PAY, SINK)
//   p_len       every frame sent is 42 bytes (ARP) or 34 + the ICMP length or 42 + the UDP
//               payload, never more than the 2 KB half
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
    input net_pkg::udp_tx_meta_t s_tuser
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
                if (arrive[k] && !pend[k] && d_in.kind inside {K_ICMP, K_UDP} && !(arrive[1-k] && !pend[1-k] && k == 1)) begin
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
        return d.kind inside {K_ARP_REQ, K_ARP_REP, K_ICMP, K_UDP} &&
               (d.kind != K_ICMP || (d.len >= 11'd8 && d.len <= 11'd2000)) &&
               (d.kind != K_UDP  || (d.len >= 11'd1 && d.len <= 11'd2000));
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

    // ---- the DUT ----------------------------------------------------------------------------
    logic        tb_we, m_tvalid, m_tlast;
    logic [11:0] tb_addr;
    logic [7:0]  tb_data, m_tdata;
    udp_rx_meta_t m_tuser;
    logic [15:0] arp_tx, icmp_tx, udp_rx, udp_tx, udp_drop;
    net_engine #(.ARP_TIMEOUT (3), .ARP_TRIES (2), .ARP_ENTRIES (2)) dut (
        .clk, .rst_n, .my_mac, .my_ip, .pend, .older, .desc, .rel, .rel_slot,
        .arp_pend, .arp_desc, .arp_rel,
        .rb_addr, .rb_data, .tb_we, .tb_addr, .tb_data, .tx_start, .tx_len, .tx_busy,
        .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser,
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser, .s_tsreq (1'b0), .tx_tag (),
        .arp_tx, .icmp_tx, .udp_rx, .udp_tx, .udp_drop
    );
    always_ff @(posedge clk) if (tx_start) snd_half <= tb_addr[11];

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
        end
        m_d <= m_tdata; m_l <= m_tlast; m_u <= m_tuser;
    end
    always @(*) if (!init && rst_n) begin
        p_start:  assert (!tx_start || !tx_busy);
        p_half:   assert (!(tb_we && tx_busy) || tb_addr[11] != snd_half);
        p_arp_rel: assert (!arp_rel || (arp_pend && dut.st == 4'd0));
        p_rel:    assert (!rel || (pend[rel_slot] && (dut.st == 4'd0 || rel_slot == dut.j_slot)));
        p_m_hold: assert (!m_wait || (m_tvalid && m_tdata == m_d && m_tlast == m_l && m_tuser == m_u));
        p_m_len:  assert (!(m_tvalid && m_tlast) || m_n == m_tuser.len - 11'd1);
        p_m_len2: assert (!m_tvalid || (m_tuser.len == desc[dut.j_slot].len && m_n < m_tuser.len));
        p_m_data: assert (!m_tvalid || m_tdata == rbf({dut.j_slot, 11'(UDP_PAY) + m_n}));
        p_s_only: assert (!s_tready || dut.st inside {4'd3, 4'd8});
        p_len:    assert (!tx_start || tx_len == (dut.jk inside {2'd0, 2'd1} ? 11'(ARP_END) :
                          dut.jk == 2'd2 ? 11'(L4) + dut.j_len : 11'(UDP_PAY) + dut.j_len));
        p_len2:   assert (!tx_start || dut.jk inside {2'd0, 2'd1} || dut.j_len <= (dut.jk == 2'd3 ? 11'(MAX_UDP_PAY) : 11'd2000));
    end

    // helpers for the induction (net_engine states: 0 IDLE 1 HDR 2 COPY 3 PAY 4 PATCH 5 SEND
    // 6 DELIV_F 7 DELIV_V 8 SINK; jobs 0 ARP reply 1 ARP request 2 ICMP 3 UDP)
    always @(*) if (!init && rst_n) begin
        h_st:    assert (dut.st <= 4'd8);
        h_jk:    assert ((dut.st != 4'd3 || dut.jk == 2'd3) && (dut.st != 4'd2 || dut.jk == 2'd2));
        h_half:  assert (!tx_busy || snd_half != dut.tb_half);
        h_slot:  assert (!(dut.st inside {4'd2, 4'd6, 4'd7} || (dut.st == 4'd1 && dut.jk == 2'd2)) ||
                         (pend[dut.j_slot] && desc[dut.j_slot].len == dut.j_len));
        h_copy:  assert (!(dut.st == 4'd2) || (dut.jk == 2'd2 && dut.i <= 11'(L4) + dut.j_len &&
                         dut.i >= 11'(L4) && (!dut.cv || dut.ca + 11'd1 == dut.i)));
        h_desc0: assert (!pend[0] || (ok_desc(desc[0]) && desc[0].kind inside {K_ICMP, K_UDP}));
        h_desc1: assert (!pend[1] || (ok_desc(desc[1]) && desc[1].kind inside {K_ICMP, K_UDP}));
        h_desca: assert (!arp_pend || arp_desc.kind inside {K_ARP_REQ, K_ARP_REP});
        h_cv:    assert (dut.st == 4'd2 || !dut.cv);
        h_copy2: assert (!(dut.st == 4'd2 && dut.i == 11'(L4)) || !dut.cv);
        h_kind:  assert (!(dut.st inside {4'd6, 4'd7}) || desc[dut.j_slot].kind == K_UDP);
        h_kind2: assert (!(dut.st inside {4'd1, 4'd2} && dut.jk == 2'd2) || desc[dut.j_slot].kind == K_ICMP);
        h_dlv:   assert (!(dut.st inside {4'd6, 4'd7}) || (dut.i == 11'(UDP_PAY) + m_n &&
                         m_n < dut.j_len && dut.m_tuser.len == dut.j_len));
        h_dlv2:  assert (!(dut.st == 4'd7) || rb_data == rbf(rb_addr));
        h_mn:    assert (dut.st inside {4'd6, 4'd7} || m_n == '0);
        h_icmp:  assert (!(dut.jk == 2'd2 && dut.st inside {4'd1, 4'd2, 4'd4, 4'd5}) ||
                         (dut.j_len >= 11'd8 && dut.j_len <= 11'd2000));
        h_udp:   assert (!(dut.jk == 2'd3 && dut.st inside {4'd1, 4'd3, 4'd4, 4'd5}) ||
                         dut.j_len <= 11'(MAX_UDP_PAY));
        h_hdr:   assert (!(dut.st == 4'd1) || dut.i <= dut.hdr_last);
        h_txlen: assert (!(dut.st inside {4'd2, 4'd4, 4'd5}) || dut.tx_len == (dut.jk inside {2'd0, 2'd1} ?
                         11'(ARP_END) : dut.jk == 2'd2 ? 11'(L4) + dut.j_len : 11'(UDP_PAY) + dut.j_len));
        h_patch: assert (!(dut.st == 4'd4) || dut.jk inside {2'd2, 2'd3});
        h_send:  assert (!(dut.st == 4'd5 && dut.jk inside {2'd0, 2'd1}) || dut.tx_len == 11'(ARP_END));
        h_sin:   assert (!(dut.st inside {4'd3, 4'd8}) || !s_wait || s_tvalid);
        h_sin2:  assert (dut.st inside {4'd3, 4'd8} || !s_in);
    end

    always @(*) if (!init && rst_n) begin
        c_ping: cover (tx_start && dut.jk == 2'd2 && dut.j_len == 11'd8);
        c_udp:  cover (m_tvalid && m_tready && m_tlast && m_tuser.len == 11'd2);
        c_send: cover (tx_start && dut.jk == 2'd3 && dut.j_len == 11'd2);
        c_arpq: cover (tx_start && dut.jk == 2'd1);
        c_drop: cover (dut.st == 4'd8 && s_tvalid && s_tlast);
    end
endmodule
