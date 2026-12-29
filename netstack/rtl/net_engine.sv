// The stack's one state machine: answers ARP and ping, hands received UDP payloads to the app,
// and sends the app's datagrams. It works on one job at a time and builds every outgoing frame
// in the transmit buffer, then tells rmii_tx to send it.
//
//   job            reads                    writes to the TX buffer               then
//   ARP request    the descriptor           ARP reply, 42 bytes                   send
//   ARP reply      the descriptor           nothing (learns the sender)           -
//   ping           the RX buffer (ICMP)     Eth + IPv4 header, the ICMP message   patch type and
//                                           copied with type 0 (echo reply)       checksums, send
//   UDP in         the RX buffer (payload)  nothing: streams it to the app        -
//   UDP out        the app's stream         payload at 42.., then the headers     patch checksums,
//                                                                                 send
//   TCP in         the RX buffer (payload)  nothing: streams it to the TCP app    -
//   TCP out        the TCP app's stream     payload at 54.. (58.. after an MSS    patch checksums,
//                                           option), then the headers             send
// TCP itself (connections, sequence numbers, what to answer) is the TCP app's business
// (tcp_server.sv): the engine only carries segments, like UDP datagrams, on a second pair of
// streams (tm_*, ts_*). A segment goes back to the MAC in its tuser, so it needs no ARP.
// The ARP cache (ARP_ENTRIES IP -> MAC pairs, learned from ARP packets sent to us) gives the
// MAC for an outgoing datagram. On a miss the engine broadcasts an ARP request and keeps
// serving received frames while it waits; after ARP_TRIES requests with no answer the
// datagram is dropped.
//
// Order: the app and the received frames take turns. Among received frames, ARP goes first
// (it has its own descriptor, see net_rx), then the rest in arrival order. A datagram from
// the app goes before a received UDP datagram, so an app that sends and receives on one
// buffer (udp_echo) can't deadlock against the stack; after each app datagram a waiting ARP
// or ping goes first (prio_rx), so an app that sends nonstop can't starve them. A waiting ARP
// reply also goes before a new ARP request or a give-up: it may be the answer.
// The app contract: take m_* whenever you can (the stack never delivers while s_tvalid is up,
// so an app that waits to send is never handed a datagram), and keep s_* steady once valid.
// The TCP app has the same contract on tm_* / ts_*, and one more rule: a segment is only
// handed over if tm_tready is up when the engine picks it, so a TCP app that is busy (working
// out its answer to the last segment, before ts_tvalid goes up) holds the next one off by
// keeping tm_tready low. Once a segment's first beat is taken, take the rest without
// waiting to send.
// The UDP app and the TCP app take turns (tcp_turn), and either one's frame gives received
// frames the next turn (prio_rx).
//
// A datagram to a multicast group (224.0.0.0/4) needs no ARP either: its MAC is 01:00:5e and
// the group's low 23 bits (RFC 1112). The app can ask for the transmit time of a datagram
// (s_tsreq with its first beat, held like s_tuser): tx_tag goes up with tx_start for that
// frame, and net_stack timestamps its first dibit.
//
// The TX buffer has two halves: the engine builds the next frame in one while rmii_tx sends
// the other, so replies can go out back to back at line rate. A finished frame waits in
// SEND until rmii_tx is free; the halves swap when it starts.
module net_engine #(
    parameter int ARP_TIMEOUT = 5_000_000,   // clocks between ARP requests: 100 ms at 50 MHz
    parameter int ARP_TRIES   = 3,
    parameter int ARP_ENTRIES = 4
)(
    input  logic                    clk,
    input  logic                    rst_n,
    input  logic [47:0]             my_mac,
    input  logic [31:0]             my_ip,
    // net_rx
    input  logic [1:0]              pend,
    input  logic                    older,
    input  net_pkg::desc_t [1:0]    desc,
    output logic                    rel,
    output logic                    rel_slot,
    input  logic                    arp_pend,
    input  net_pkg::desc_t          arp_desc,
    output logic                    arp_rel,
    // the RX buffer's read port (one clock latency)
    output logic [11:0]             rb_addr,
    input  logic [7:0]              rb_data,
    // the TX buffer's write port
    output logic                    tb_we,
    output logic [11:0]             tb_addr,     // {half, byte}
    output logic [7:0]              tb_data,
    // rmii_tx
    output logic                    tx_start,
    output logic [10:0]             tx_len,
    input  logic                    tx_busy,
    // received datagrams to the app
    output logic                    m_tvalid,
    input  logic                    m_tready,
    output logic [7:0]              m_tdata,
    output logic                    m_tlast,
    output net_pkg::udp_rx_meta_t   m_tuser,
    // datagrams from the app
    input  logic                    s_tvalid,
    output logic                    s_tready,
    input  logic [7:0]              s_tdata,
    input  logic                    s_tlast,
    input  net_pkg::udp_tx_meta_t   s_tuser,
    input  logic                    s_tsreq,     // timestamp this datagram when it's sent
    output logic                    tx_tag,      // with tx_start: the frame wants a timestamp
    // TCP segments to the TCP app (same rules as m_*; a segment without payload is one beat)
    output logic                    tm_tvalid,
    input  logic                    tm_tready,
    output logic [7:0]              tm_tdata,
    output logic                    tm_tlast,
    output net_pkg::tcp_rx_meta_t   tm_tuser,
    // TCP segments from the TCP app (same rules as s_*)
    input  logic                    ts_tvalid,
    output logic                    ts_tready,
    input  logic [7:0]              ts_tdata,
    input  logic                    ts_tlast,
    input  net_pkg::tcp_tx_meta_t   ts_tuser,
    // counters
    output logic [15:0]             arp_tx,
    output logic [15:0]             icmp_tx,
    output logic [15:0]             udp_rx,
    output logic [15:0]             udp_tx,
    output logic [15:0]             udp_drop,
    output logic [15:0]             tcp_rx,      // segments given to the TCP app
    output logic [15:0]             tcp_tx       // segments sent for it
);
    import net_pkg::*;

    typedef enum logic [3:0] {IDLE, HDR, COPY, PAY, PATCH, SEND, DELIV_F, DELIV_V, SINK} st_t;
    typedef enum logic [2:0] {TX_ARP_REP, TX_ARP_REQ, TX_ICMP, TX_UDP, TX_TCP} txk_t;
    st_t         st;
    txk_t        jk;
    logic        j_slot;
    logic [47:0] j_mac;
    logic [31:0] j_ip;
    logic [15:0] j_sport, j_dport;
    logic [10:0] j_len;                  // ICMP message bytes / UDP payload bytes
    logic        j_tsreq;                // TX_UDP: the app asked for a transmit timestamp
    logic        j_tcp;                  // DELIV_*: the segment goes to the TCP app
    logic [10:0] j_last;                 // DELIV_*: the address of the last byte to deliver
    logic [31:0] j_seq, j_ack;           // TX_TCP: the header fields from ts_tuser
    logic [5:0]  j_flags;
    logic [15:0] j_win;
    logic        j_nodata;               // TX_TCP: no payload (the one beat is not written)
    logic        j_mss;                  // TX_TCP: the header carries an MSS option (24 bytes)
    logic        tcp_turn;               // UDP app and TCP app both waiting: TCP goes
    logic [10:0] i;                      // byte index in the frame
    logic        cv;                     // COPY: rb_data is the byte at ca
    logic [10:0] ca;
    logic [1:0]  p;                      // PATCH step
    logic [15:0] ip_acc, l4_acc, ip_id;
    logic        tb_half;                // the TX buffer half frames are built in
    logic [10:0] tb_a;
    assign tb_addr = {tb_half, tb_a};

    // ---- ARP cache ----------------------------------------------------------------------
    localparam int EW = $clog2(ARP_ENTRIES);
    logic [ARP_ENTRIES-1:0] c_v;
    logic [31:0]  c_ip  [ARP_ENTRIES];
    logic [47:0]  c_mac [ARP_ENTRIES];
    logic [EW-1:0] c_rr;                 // next entry to replace
    logic         hit;
    logic [47:0]  hit_mac;
    always_comb begin
        hit     = 1'b0;
        hit_mac = 48'hFFFF_FFFF_FFFF;
        for (int e = 0; e < ARP_ENTRIES; e++)
            if (c_v[e] && c_ip[e] == s_tuser.dip) begin hit = 1'b1; hit_mac = c_mac[e]; end
        if (s_tuser.dip[31:28] == 4'hE) begin        // multicast: the group's MAC
            hit     = 1'b1;
            hit_mac = {24'h01_00_5E, 1'b0, s_tuser.dip[22:0]};
        end
        if (s_tuser.dip == 32'hFFFF_FFFF) begin       // broadcast wins over any cache entry
            hit     = 1'b1;
            hit_mac = 48'hFFFF_FFFF_FFFF;
        end
    end
    logic        learn;
    logic [31:0] l_ip;
    logic [47:0] l_mac;
    logic        l_found, l_ok;
    logic [EW-1:0] l_idx;
    // never learn an address no single host can own: IP 0.0.0.0 (an ARP probe), broadcast,
    // multicast or reserved (224.0.0.0 and up), or our own (someone else claiming it); nor a
    // MAC that isn't one host's: zero, broadcast or multicast (group bit), or our own
    assign l_ok = l_ip != 32'd0 && l_ip[31:29] != 3'b111 && l_ip != my_ip &&
                  l_mac != 48'd0 && !l_mac[40] && l_mac != my_mac;
    always_comb begin
        l_found = 1'b0;
        l_idx   = c_rr;
        for (int e = 0; e < ARP_ENTRIES; e++)
            if (c_v[e] && c_ip[e] == l_ip) begin l_found = 1'b1; l_idx = EW'(e); end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            c_v <= '0; c_rr <= '0;
        end else if (learn && l_ok) begin
            c_v[l_idx]   <= 1'b1;
            c_ip[l_idx]  <= l_ip;
            c_mac[l_idx] <= l_mac;
            if (!l_found) c_rr <= c_rr + 1'b1;
        end
    end

    // ---- which received frame is next -----------------------------------------------------
    // ARP first (it has its own descriptor and is quick); then the older pending slot, unless
    // it's a UDP datagram and the app is waiting to send, or a TCP segment and the TCP app is
    // waiting to send or not ready to take it (tm_tready low)
    logic  cand_v, cand_s, cand_arp;
    desc_t cd;
    function automatic logic held(input kind_t k);
        return (k == K_UDP && s_tvalid) || (k == K_TCP && (ts_tvalid || !tm_tready));
    endfunction
    always_comb begin
        cand_v   = 1'b0;
        cand_s   = older;
        cand_arp = 1'b0;
        if (arp_pend) begin
            cand_v   = 1'b1;
            cand_arp = 1'b1;
        end else if (pend[older] && !held(desc[older].kind)) begin
            cand_v = 1'b1;
        end else if (pend[!older] && !held(desc[!older].kind)) begin
            cand_v = 1'b1;
            cand_s = !older;
        end
        cd = cand_arp ? arp_desc : desc[cand_s];
    end

    // ---- ARP resolution for the app's datagram ---------------------------------------------
    localparam int TW = $clog2(ARP_TIMEOUT + 1);
    logic          arp_wait;             // a request for s_tuser.dip is out
    logic [TW-1:0] arp_tmr;
    logic [2:0]    arp_try;

    // ---- the header of the frame being built: up to 54 bytes, byte 0 first ----------------
    logic [15:0]   ip_tot, ulen;
    logic [10:0]   topt;                 // TX_TCP: bytes of TCP options (the MSS option: 4)
    logic [8*58-1:0] hv;
    logic [7:0]    hb;
    logic          is_arp_tx;
    assign is_arp_tx = jk == TX_ARP_REP || jk == TX_ARP_REQ;
    assign topt   = (jk == TX_TCP && j_mss) ? 11'd4 : 11'd0;
    assign ip_tot = 16'(j_len) + 16'(topt) + (jk == TX_UDP ? 16'd28 : jk == TX_TCP ? 16'd40 : 16'd20);
    // UDP: the UDP length; TCP: the TCP length of the pseudo header (header + payload)
    assign ulen   = 16'(j_len) + 16'(topt) + (jk == TX_TCP ? 16'd20 : 16'd8);
    always_comb begin
        if (is_arp_tx)
            hv = {j_mac, my_mac, ETH_ARP,
                  16'd1, ETH_IPV4, 8'd6, 8'd4,                 // Ethernet, IPv4, 6, 4
                  jk == TX_ARP_REQ ? 16'd1 : 16'd2,            // operation
                  my_mac, my_ip,                               // sender: us
                  jk == TX_ARP_REQ ? 48'd0 : j_mac, j_ip,      // target
                  128'd0};
        else if (jk == TX_TCP)
            hv = {j_mac, my_mac, ETH_IPV4,
                  8'h45, 8'h00, ip_tot, ip_id, 16'h4000,
                  TTL, IP_TCP, 16'h0000, my_ip, j_ip,
                  j_sport, j_dport, j_seq, j_ack,
                  j_mss ? 8'h60 : 8'h50, {2'b00, j_flags}, j_win,  // 24 / 20-byte header
                  16'h0000, 16'h0000,                          // checksum (patched), urgent
                  8'd2, 8'd4, 16'(TCP_MSS)};                   // MSS option (j_mss only)
        else
            hv = {j_mac, my_mac, ETH_IPV4,
                  8'h45, 8'h00, ip_tot, ip_id, 16'h4000,       // DF, not a fragment
                  TTL, jk == TX_UDP ? IP_UDP : IP_ICMP, 16'h0000, my_ip, j_ip,
                  j_sport, j_dport, ulen, 16'h0000,            // UDP (ICMP doesn't use it)
                  128'd0};
        hb = hv[8 * (11'd57 - i) +: 8];
    end
    logic [10:0] hdr_last;
    assign hdr_last = (jk == TX_ICMP) ? 11'(L4 - 1) : (jk == TX_TCP) ? 11'(TCP_PAY - 1) + topt :
                      11'(UDP_PAY - 1);
    logic [10:0] pay_at;                 // where the app's payload goes
    assign pay_at = (jk == TX_TCP) ? 11'(TCP_PAY) + topt : 11'(UDP_PAY);

    // ---- COPY's byte, ICMP type and checksum zeroed: echo request (8) -> echo reply (0) ----
    logic [7:0] cb;
    assign cb = (ca == 11'(L4) || ca == 11'(L4 + 2) || ca == 11'(L4 + 3)) ? 8'h00 : rb_data;

    // ---- the patched checksums --------------------------------------------------------------
    logic [15:0] ip_c, l4_c;
    logic [10:0] l4_c_at;
    assign ip_c    = ~ip_acc;
    // UDP sends a computed 0 as FFFF (0 means "no checksum"); ICMP sends it as it is
    assign l4_c    = (jk == TX_UDP && l4_acc == 16'hFFFF) ? 16'hFFFF : ~l4_acc;
    assign l4_c_at = (jk == TX_UDP) ? 11'(L4 + 6) : (jk == TX_TCP) ? 11'(L4 + 16) : 11'(L4 + 2);

    // ---- outputs ------------------------------------------------------------------------------
    logic pay_beat, pay_last, pay_keep, dlv_rdy;
    logic [7:0] pay_d;
    logic [10:0] pay_max;
    assign pay_beat = st == PAY && (jk == TX_TCP ? ts_tvalid : s_tvalid);
    assign pay_last = jk == TX_TCP ? ts_tlast : s_tlast;
    assign pay_d    = jk == TX_TCP ? ts_tdata : s_tdata;
    assign pay_max  = jk == TX_TCP ? 11'(MAX_TCP_PAY) - topt : 11'(MAX_UDP_PAY);   // 1500 MTU
    assign pay_keep = j_len < pay_max && !(jk == TX_TCP && j_nodata);
    assign s_tready  = (st == PAY && jk != TX_TCP) || st == SINK;
    assign ts_tready = st == PAY && jk == TX_TCP;
    assign m_tvalid  = st == DELIV_V && !j_tcp;
    assign tm_tvalid = st == DELIV_V && j_tcp;
    assign m_tdata   = rb_data;
    assign tm_tdata  = rb_data;
    assign m_tlast   = i == j_last;
    assign tm_tlast  = m_tlast;
    assign dlv_rdy   = j_tcp ? tm_tready : m_tready;
    // DELIV_V hands over 1 byte per clock: on a taken beat the RAM already reads the next byte
    assign rb_addr  = {j_slot, (st == DELIV_V && dlv_rdy && !m_tlast) ? i + 11'd1 : i};
    assign tx_start = st == SEND && !tx_busy;
    assign tx_tag   = jk == TX_UDP && j_tsreq;
    always_comb begin
        tb_we = 1'b0; tb_a = i; tb_data = hb;
        case (st)
            HDR:   tb_we = 1'b1;
            COPY:  begin tb_we = cv; tb_a = ca; tb_data = cb; end
            PAY:   begin
                tb_we   = pay_beat && pay_keep;
                tb_a    = pay_at + j_len;
                tb_data = pay_d;
            end
            PATCH: begin
                tb_we = 1'b1;
                case (p)
                    2'd0: begin tb_a = 11'd24;          tb_data = ip_c[15:8]; end
                    2'd1: begin tb_a = 11'd25;          tb_data = ip_c[7:0];  end
                    2'd2: begin tb_a = l4_c_at;         tb_data = l4_c[15:8]; end
                    default: begin tb_a = l4_c_at + 11'd1; tb_data = l4_c[7:0]; end
                endcase
            end
            default: ;
        endcase
    end

    // ---- IDLE's decisions, as signals so the FSM below stays readable ----------------------
    logic app_send, app_arp, app_drop, rx_go, tcp_send, udp_send, udp_arp, udp_give_up;
    logic arp_ans;                       // a received ARP reply is waiting
    assign arp_ans = arp_pend && arp_desc.kind == K_ARP_REP;
    logic prio_rx;                       // the app went last: received frames go next
    always_comb begin
        // fairness: after an app datagram, a waiting ARP or ping goes before the next one
        udp_send = s_tvalid && hit && !(prio_rx && cand_v);
        // a received ARP reply waiting may be the answer: learn it (one clock) before asking
        // again or giving up. Only a reply: a waiting request costs a whole frame, and a flood
        // of them must not hold the app's datagram back forever
        udp_give_up = s_tvalid && !hit && !arp_ans && arp_wait && arp_tmr == '0 &&
                   arp_try == 3'(ARP_TRIES);
        udp_arp  = s_tvalid && !hit && !arp_ans && (!arp_wait || arp_tmr == '0) && !udp_give_up;
        // the TCP app: the same fairness, and it takes turns with the UDP app's three actions
        tcp_send = ts_tvalid && !(prio_rx && cand_v) && (tcp_turn || !(udp_send || udp_arp || udp_give_up));
        app_send = udp_send && !tcp_send;
        app_drop = udp_give_up && !tcp_send;
        app_arp  = udp_arp && !tcp_send;
        rx_go    = !app_send && !app_arp && !app_drop && !tcp_send && cand_v;
        learn    = st == IDLE && rx_go && (cd.kind == K_ARP_REQ || cd.kind == K_ARP_REP);
        l_ip     = cd.sip;
        l_mac    = cd.smac;
        rel      = 1'b0;
        rel_slot = j_slot;
        arp_rel  = st == IDLE && rx_go && cand_arp;
        if (st == COPY && !cv && i == 11'(L4) + j_len)      rel = 1'b1;
        if (st == DELIV_V && dlv_rdy && m_tlast)           rel = 1'b1;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= IDLE; jk <= TX_ARP_REP; j_slot <= 1'b0; j_mac <= '0; j_ip <= '0; j_tsreq <= 1'b0;
            j_sport <= '0; j_dport <= '0; j_len <= '0; i <= '0; cv <= 1'b0; ca <= '0; p <= '0;
            ip_acc <= '0; l4_acc <= '0; ip_id <= '0; tx_len <= '0; m_tuser <= '0; tb_half <= 1'b0;
            arp_wait <= 1'b0; arp_tmr <= '0; arp_try <= '0; prio_rx <= 1'b0;
            arp_tx <= '0; icmp_tx <= '0; udp_rx <= '0; udp_tx <= '0; udp_drop <= '0;
            j_tcp <= 1'b0; j_last <= '0; j_seq <= '0; j_ack <= '0; j_flags <= '0; j_win <= '0;
            j_nodata <= 1'b0; j_mss <= 1'b0; tcp_turn <= 1'b0; tm_tuser <= '0; tcp_rx <= '0; tcp_tx <= '0;
        end else begin
            if (arp_wait && arp_tmr != '0) arp_tmr <= arp_tmr - 1'b1;
            case (st)
                IDLE: begin
                    i <= '0; p <= '0; cv <= 1'b0;
                    ip_acc <= '0; l4_acc <= '0;
                    if (app_send || tcp_send) prio_rx <= 1'b1;
                    else if (rx_go) prio_rx <= 1'b0;
                    if (tcp_send) tcp_turn <= 1'b0;
                    else if (app_send || app_arp || app_drop) tcp_turn <= 1'b1;
                    if (tcp_send) begin
                        jk <= TX_TCP; j_mac <= ts_tuser.dmac; j_ip <= ts_tuser.dip;
                        j_sport <= ts_tuser.sport; j_dport <= ts_tuser.dport; j_len <= '0;
                        j_seq <= ts_tuser.seq; j_ack <= ts_tuser.ack; j_flags <= ts_tuser.flags;
                        j_win <= ts_tuser.win; j_nodata <= ts_tuser.nodata; j_tsreq <= 1'b0;
                        j_mss <= ts_tuser.mss;
                        st <= PAY;
                    end else if (app_send) begin
                        jk <= TX_UDP; j_mac <= hit_mac; j_ip <= s_tuser.dip;
                        j_sport <= s_tuser.sport; j_dport <= s_tuser.dport; j_len <= '0;
                        j_tsreq <= s_tsreq;
                        arp_wait <= 1'b0;
                        st <= PAY;
                    end else if (app_drop) begin
                        arp_wait <= 1'b0;
                        st <= SINK;
                    end else if (app_arp) begin
                        jk <= TX_ARP_REQ; j_mac <= 48'hFFFF_FFFF_FFFF; j_ip <= s_tuser.dip;
                        arp_try  <= arp_wait ? arp_try + 3'd1 : 3'd1;
                        arp_wait <= 1'b1;
                        arp_tmr  <= TW'(ARP_TIMEOUT);
                        st <= HDR;
                    end else if (rx_go) begin
                        j_slot <= cand_s;
                        j_mac  <= cd.smac;
                        j_ip   <= cd.sip;
                        j_len  <= cd.len;
                        case (cd.kind)
                            K_ARP_REQ: begin jk <= TX_ARP_REP; st <= HDR; end
                            K_ICMP:    begin jk <= TX_ICMP;    st <= HDR; end
                            K_UDP: begin
                                m_tuser <= '{sip: cd.sip, sport: cd.sport, dport: cd.dport, len: cd.len};
                                i      <= 11'(UDP_PAY);
                                j_last <= 11'(UDP_PAY - 1) + cd.len;
                                j_tcp  <= 1'b0;
                                st <= DELIV_F;
                            end
                            K_TCP: begin
                                tm_tuser <= '{smac: cd.smac, sip: cd.sip, sport: cd.sport,
                                              dport: cd.dport, seq: cd.seq, ack: cd.ack,
                                              flags: cd.flags, len: cd.len};
                                // the payload starts after the TCP header and its options;
                                // no payload: one beat (at the first byte after the header)
                                i      <= 11'(L4) + {5'd0, cd.doff, 2'b00};
                                j_last <= 11'(L4) + {5'd0, cd.doff, 2'b00} +
                                          (cd.len == '0 ? 11'd0 : cd.len - 11'd1);
                                j_tcp  <= 1'b1;
                                st <= DELIV_F;
                            end
                            default: ;           // ARP reply: learned and released above
                        endcase
                    end
                end
                HDR: begin
                    if (!is_arp_tx && i >= 11'(ETH_HDR) && i < 11'(L4))
                        ip_acc <= csum_add(ip_acc, csum_lane(i[0], hb));
                    if (jk == TX_UDP || jk == TX_TCP) begin
                        // UDP checksum: header + pseudo header (protocol at 23, IPs at 26..33,
                        // and the UDP length a second time, added here at i = 0). TCP: the
                        // same, with the TCP length (not a header field) added at i = 0
                        if (i == 11'd0)
                            l4_acc <= csum_add(l4_acc, ulen);
                        else if (i == 11'd23 || (i >= 11'd26 && i <= hdr_last))
                            l4_acc <= csum_add(l4_acc, csum_lane(i[0], hb));
                    end
                    if (i == hdr_last) begin
                        case (jk)
                            TX_ICMP: begin i <= 11'(L4); st <= COPY; end
                            TX_UDP, TX_TCP: st <= PATCH;
                            default: st <= SEND;
                        endcase
                        tx_len <= (jk == TX_ICMP) ? 11'(L4) + j_len :
                                  (jk == TX_UDP)  ? 11'(UDP_PAY) + j_len :
                                  (jk == TX_TCP)  ? 11'(TCP_PAY) + topt + j_len : 11'(ARP_END);
                    end else begin
                        i <= i + 11'd1;
                    end
                end
                COPY: begin
                    if (cv) l4_acc <= csum_add(l4_acc, csum_lane(ca[0], cb));
                    cv <= i != 11'(L4) + j_len;
                    ca <= i;
                    if (i != 11'(L4) + j_len) i <= i + 11'd1;
                    else if (!cv)             st <= PATCH;
                end
                PAY: begin
                    if (pay_beat) begin
                        if (pay_keep) begin
                            l4_acc <= csum_add(l4_acc, csum_lane(j_len[0], pay_d));
                            j_len  <= j_len + 11'd1;
                        end
                        if (pay_last) begin i <= '0; st <= HDR; end
                    end
                end
                PATCH: begin
                    p <= p + 2'd1;
                    if (p == 2'd3) st <= SEND;
                end
                SEND: if (!tx_busy) begin   // tx_start is high this clock
                    st <= IDLE;
                    tb_half <= !tb_half;
                    case (jk)
                        TX_ICMP: begin icmp_tx <= icmp_tx + 16'd1; ip_id <= ip_id + 16'd1; end
                        TX_UDP:  begin udp_tx  <= udp_tx + 16'd1;  ip_id <= ip_id + 16'd1; end
                        TX_TCP:  begin tcp_tx  <= tcp_tx + 16'd1;  ip_id <= ip_id + 16'd1; end
                        default: arp_tx <= arp_tx + 16'd1;
                    endcase
                end
                DELIV_F: st <= DELIV_V;      // rb_addr = i now, rb_data next clock
                DELIV_V: begin
                    if (dlv_rdy) begin
                        if (m_tlast) begin
                            if (j_tcp) tcp_rx <= tcp_rx + 16'd1;
                            else       udp_rx <= udp_rx + 16'd1;
                            st <= IDLE;
                        end else begin
                            i  <= i + 11'd1;     // rb_addr already looked ahead to i+1
                        end
                    end
                end
                SINK: begin
                    if (s_tvalid && s_tlast) begin
                        udp_drop <= udp_drop + 16'd1;
                        st <= IDLE;
                    end
                end
                default: st <= IDLE;
            endcase
        end
    end
endmodule
