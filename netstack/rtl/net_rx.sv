// Receive side of the stack: parses every frame as its bytes go by, stores it in one of two
// 2 KB buffer slots, and at the end of the frame decides whether it is something to act on.
//
// Nothing here waits for a whole frame to parse it: each header field is caught at its byte
// offset (bn) as it streams past, and both checksums are summed on the fly. When eof says
// the FCS is good, the frame is checked against the rules below and, if it passes, its slot
// is handed to the engine (pend) with a descriptor; otherwise the slot stays free and the
// next frame overwrites it. The engine gives the slot back with rel when it's done.
//
// Accepted (anything else is counted in rx_drop), only from a unicast source MAC (the group
// bit set is never a valid source address, 802.3 3.2.3; an ARP's sender MAC likewise):
//   ARP request or reply, Ethernet/IPv4 sizes, target protocol address = my_ip, sent to our
//     MAC or broadcast. It goes to the ARP descriptor (arp_pend), not a slot, if that's free
//   IPv4 to my_ip and our MAC, header without options (IHL 5), not a fragment, header
//     checksum right, total length inside the frame, and then
//     (or, UDP only, to the multicast group mc_ip and its MAC 01:00:5e + mc_ip's low 23 bits:
//     PTP's 224.0.1.129. mc_ip = 0 turns that off)
//     ICMP echo request (type 8, code 0) with a right ICMP checksum, or
//     UDP with a payload of at least one byte and a right checksum (or none: 0), or
//     (TCP_EN only, unicast only) TCP with a header of 20..60 bytes inside the datagram, a
//     right checksum, and a source IP one host could own (not 0, not 224.0.0.0 and up, not
//     my_ip): any flags, with or without payload. The TCP app decides what it means
module net_rx #(
    parameter int TCP_EN = 0              // 0: TCP is dropped like any other protocol
)(
    input  logic                    clk,
    input  logic                    rst_n,
    input  logic [47:0]             my_mac,
    input  logic [31:0]             my_ip,
    input  logic [31:0]             mc_ip,       // a multicast group to take UDP for, or 0
    input  logic [79:0]             rx_ts,       // this frame's timestamp, from its SFD on
    // from rmii_rx
    input  logic                    sof,
    input  logic                    bv,
    input  logic [7:0]              bd,
    input  logic [10:0]             bn,
    input  logic                    eof,
    input  logic                    fcs_ok,
    input  logic [10:0]             len,
    // the receive buffer's write port: 2 slots x 2048 bytes
    output logic                    buf_we,
    output logic [11:0]             buf_waddr,
    output logic [7:0]              buf_wdata,
    // to and from the engine
    output logic [1:0]              pend,        // slot holds an accepted frame
    output logic                    older,       // of two pending slots, the one that came first
    output net_pkg::desc_t [1:0]    desc,
    output logic [1:0][79:0]        slot_ts,     // the frame in each slot's rx_ts
    input  logic                    rel,         // pulse: the engine is done with rel_slot
    input  logic                    rel_slot,
    // ARP needs nothing from the buffer, so it doesn't take a slot: one descriptor of its own.
    // An ARP reply the engine is waiting for then gets in even when both slots hold datagrams
    output logic                    arp_pend,
    output net_pkg::desc_t          arp_desc,
    input  logic                    arp_rel,
    output logic [15:0]             rx_ok,
    output logic [15:0]             rx_bad,
    output logic [15:0]             rx_drop
);
    import net_pkg::*;

    // ---- the slot this frame is written to ----------------------------------------------
    logic wslot, wok;                    // wok: a slot was free at sof
    assign buf_we    = bv && wok;
    assign buf_waddr = {wslot, bn};
    assign buf_wdata = bd;

    // ---- fields, caught as they go by ---------------------------------------------------
    logic        dst_us, dst_bc;         // destination MAC is ours / broadcast
    logic        dst_mc;                 // destination MAC is mc_ip's group MAC
    logic [47:0] mc_mac;
    assign mc_mac = {24'h01_00_5E, 1'b0, mc_ip[22:0]};
    logic [47:0] smac;
    logic [15:0] etype;
    // ARP (offsets 14..41)
    logic [15:0] a_htype, a_ptype, a_oper;
    logic [7:0]  a_hlen, a_plen;
    logic [47:0] a_sha;
    logic [31:0] a_spa, a_tpa;
    // IPv4 (offsets 14..33)
    logic [7:0]  vihl, proto;
    logic [15:0] tot_len, frag;
    logic [31:0] sip, dip;
    // ICMP / UDP (offsets 34..41): ICMP type+code / UDP source port, UDP destination port,
    // UDP length, UDP checksum
    logic [15:0] w34, w36, w38, w40;
    // TCP (offsets 38..47): sequence number = {w38, w40}, acknowledgment number, data offset
    // and flags
    logic [15:0] w42, w44;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [15:0] w46;                    // [11:6] are reserved bits, CWR and ECE: not used
    /* verilator lint_on UNUSEDSIGNAL */
    // checksums: the IPv4 header's, and ICMP's or UDP's (with its pseudo header)
    logic [15:0] ip_acc, l4_acc;
    logic        rep_v;                  // add rep_w to l4_acc next clock
    logic [15:0] rep_w;

    // which bytes belong to the ICMP message / UDP datagram (not the Ethernet padding)
    logic [16:0] bn17, ip_end, udp_end;
    logic        is_udp_p, is_tcp_p, in_l4;
    assign bn17     = {6'd0, bn};
    assign ip_end   = 17'(ETH_HDR) + {1'b0, tot_len};
    assign udp_end  = 17'(L4) + {1'b0, w38};
    assign is_udp_p = proto == IP_UDP;
    assign is_tcp_p = TCP_EN != 0 && proto == IP_TCP;
    assign in_l4    = bn >= 11'(L4) && bn17 < ip_end && (!is_udp_p || bn < 11'(L4 + 6) || bn17 < udp_end);

    // a big-endian field of nb_ (>= 2) bytes at offset off_: shift each of its bytes in
    `define NET_CAP(reg_, off_, nb_) \
        if (bn >= 11'(off_) && bn < 11'((off_) + (nb_))) reg_ <= {reg_[$bits(reg_)-9:0], bd};

    always_ff @(posedge clk) begin
        rep_v <= 1'b0;
        if (rep_v) l4_acc <= csum_add(l4_acc, rep_w);
        if (sof) begin
            dst_us <= 1'b1;
            dst_bc <= 1'b1;
            dst_mc <= mc_ip != 32'd0;
            ip_acc <= '0;
            l4_acc <= '0;
            proto  <= '0;
            tot_len <= '0;
            w38    <= '0;
        end else if (bv) begin
            if (bn < 11'd6) begin
                dst_us <= dst_us && bd == my_mac[8 * (3'd5 - bn[2:0]) +: 8];
                dst_bc <= dst_bc && bd == 8'hFF;
                dst_mc <= dst_mc && bd == mc_mac[8 * (3'd5 - bn[2:0]) +: 8];
            end
            `NET_CAP(smac,    6, 6)
            `NET_CAP(etype,  12, 2)
            `NET_CAP(a_htype, 14, 2)
            `NET_CAP(a_ptype, 16, 2)
            if (bn == 11'd18) a_hlen <= bd;
            if (bn == 11'd19) a_plen <= bd;
            `NET_CAP(a_oper,  20, 2)
            `NET_CAP(a_sha,   22, 6)
            `NET_CAP(a_spa,   28, 4)
            `NET_CAP(a_tpa,   38, 4)
            if (bn == 11'd14) vihl <= bd;
            `NET_CAP(tot_len, 16, 2)
            `NET_CAP(frag,    20, 2)
            if (bn == 11'd23) proto <= bd;
            `NET_CAP(sip,     26, 4)
            `NET_CAP(dip,     30, 4)
            `NET_CAP(w34,     34, 2)
            `NET_CAP(w36,     36, 2)
            `NET_CAP(w38,     38, 2)
            `NET_CAP(w40,     40, 2)
            `NET_CAP(w42,     42, 2)
            `NET_CAP(w44,     44, 2)
            `NET_CAP(w46,     46, 2)
            // IPv4 header checksum: the 10 words at 14..33, the checksum field included
            if (bn >= 11'(ETH_HDR) && bn < 11'(L4)) ip_acc <= csum_add(ip_acc, csum_lane(bn[0], bd));
            // ICMP checksum: the ICMP message. UDP checksum: the UDP datagram plus a pseudo
            // header of source IP, destination IP, zero byte + protocol, UDP length. The IPs
            // (26..33) and protocol (23) are summed where they pass by, at the same parity
            // as in the pseudo header; the UDP length (38, 39) is summed a second time.
            // TCP's pseudo header is the same with protocol 6 and the TCP length, which isn't
            // a header field: it is the IP total length - 20, added at byte 24 (no other byte
            // is summed there; the protocol came in at 23)
            if (in_l4 || (bn == 11'd23 && (bd == IP_UDP || (TCP_EN != 0 && bd == IP_TCP))) ||
                ((is_udp_p || is_tcp_p) && bn >= 11'd26 && bn < 11'(L4)))
                l4_acc <= csum_add(l4_acc, csum_lane(bn[0], bd));
            if (is_tcp_p && bn == 11'd24)
                l4_acc <= csum_add(l4_acc, tot_len - 16'(IP_HDR));
            if (is_udp_p && (bn == 11'd38 || bn == 11'd39)) begin
                rep_v <= 1'b1;
                rep_w <= csum_lane(bn[0], bd);
            end
        end
    end
    `undef NET_CAP

    // ---- the verdict, at eof --------------------------------------------------------------
    logic [10:0] flen;                   // frame bytes without the FCS
    logic        is_arp, is_ip, is_icmp, is_udp, is_tcp, ip_ok, to_us, to_mc, sip_host;
    logic [5:0]  thl;                    // TCP header bytes (4 x data offset)
    kind_t       kind;
    desc_t       d_new;
    assign flen    = len - 11'd4;
    assign is_arp  = etype == ETH_ARP && a_htype == 16'd1 && a_ptype == ETH_IPV4 &&
                     a_hlen == 8'd6 && a_plen == 8'd4 && a_tpa == my_ip &&
                     (dst_us || dst_bc) && flen >= 11'(ARP_END) && !smac[40] && !a_sha[40];
    assign ip_ok   = etype == ETH_IPV4 && vihl == 8'h45 && (frag & 16'hBFFF) == 16'd0 &&
                     ip_acc == 16'hFFFF && !smac[40] &&
                     tot_len >= 16'(IP_HDR) && {1'b0, ip_end} <= {7'd0, flen};
    assign to_us   = dip == my_ip && dst_us;
    assign to_mc   = mc_ip != 32'd0 && dip == mc_ip && dst_mc;
    assign is_ip   = ip_ok && to_us;
    assign is_icmp = is_ip && proto == IP_ICMP && tot_len >= 16'(IP_HDR + 8) &&
                     w34 == 16'h0800 && l4_acc == 16'hFFFF;
    assign is_udp  = ip_ok && (to_us || to_mc) && proto == IP_UDP && w38 >= 16'd9 &&
                     w38 <= tot_len - 16'(IP_HDR) &&
                     (w40 == 16'd0 || l4_acc == 16'hFFFF);
    assign thl      = {w46[15:12], 2'b00};
    assign sip_host = sip != 32'd0 && sip[31:29] != 3'b111 && sip != my_ip;
    assign is_tcp   = TCP_EN != 0 && is_ip && proto == IP_TCP && sip_host && w46[15:12] >= 4'd5 &&
                      tot_len >= 16'(IP_HDR) + 16'(thl) && l4_acc == 16'hFFFF;
    always_comb begin
        kind = K_NONE;
        if (is_arp && a_oper == 16'd1) kind = K_ARP_REQ;
        if (is_arp && a_oper == 16'd2) kind = K_ARP_REP;
        if (is_icmp)                   kind = K_ICMP;
        if (is_udp)                    kind = K_UDP;
        if (is_tcp)                    kind = K_TCP;
        d_new       = '0;
        d_new.kind  = kind;
        d_new.smac  = is_arp ? a_sha : smac;
        d_new.sip   = is_arp ? a_spa : sip;
        d_new.sport = w34;
        d_new.dport = w36;
        d_new.len   = is_udp ? 11'(w38 - 16'd8) :
                      is_tcp ? 11'(tot_len - 16'(IP_HDR) - 16'(thl)) : 11'(tot_len - 16'(IP_HDR));
        d_new.seq   = {w38, w40};
        d_new.ack   = {w42, w44};
        d_new.flags = w46[5:0];
        d_new.doff  = w46[15:12];
    end

    // ---- slots ------------------------------------------------------------------------------
    logic       acc, acc_arp, arp_kind;
    logic [1:0] pend_n;
    assign arp_kind = kind == K_ARP_REQ || kind == K_ARP_REP;
    assign acc      = eof && fcs_ok && wok && kind != K_NONE && !arp_kind;
    assign acc_arp  = eof && fcs_ok && arp_kind && (!arp_pend || arp_rel);
    always_comb begin
        pend_n = pend;
        if (rel) pend_n[rel_slot] = 1'b0;
        if (acc) pend_n[wslot]    = 1'b1;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wslot <= 1'b0; wok <= 1'b0; pend <= '0; older <= 1'b0; arp_pend <= 1'b0;
            rx_ok <= '0; rx_bad <= '0; rx_drop <= '0;
        end else begin
            if (sof) begin                   // take a free slot, if there is one
                wok   <= pend_n != 2'b11;
                wslot <= pend_n[0];          // slot 0 if it's free, else 1
            end
            if (eof) wok <= 1'b0;
            pend <= pend_n;
            if (arp_rel) arp_pend <= 1'b0;
            if (acc_arp) arp_pend <= 1'b1;
            if (acc && !pend_n[!wslot])           older <= wslot;
            else if (rel && pend_n[!rel_slot])    older <= !rel_slot;
            if (eof) begin
                if (!fcs_ok)    rx_bad  <= rx_bad + 16'd1;
                else            rx_ok   <= rx_ok + 16'd1;
                if (fcs_ok && !acc && !acc_arp) rx_drop <= rx_drop + 16'd1;
            end
        end
    end
    always_ff @(posedge clk) begin
        if (acc)     desc[wslot] <= d_new;
        if (acc)     slot_ts[wslot] <= rx_ts;
        if (acc_arp) arp_desc    <= d_new;
    end
endmodule
