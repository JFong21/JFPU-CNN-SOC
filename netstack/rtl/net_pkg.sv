// Shared definitions for the hardware UDP/IP stack (netstack/). See docs/learn/ for the
// protocol background; every number here is explained in 02..06 of that guide.
package net_pkg;
    // ---- Ethernet CRC-32 (the FCS) -------------------------------------------------------
    // IEEE 802.3 CRC-32, reflected form: bits go in LSB first, the polynomial 0x04C11DB7
    // appears bit-reversed as 0xEDB88320. Start at all ones, send the complement LSB first.
    // A receiver that runs every byte of a good frame (FCS included) through crc32_byte ends
    // at the constant CRC_RESIDUE, whatever the data was: formal/crc proves that.
    localparam logic [31:0] CRC_INIT    = 32'hFFFF_FFFF;
    localparam logic [31:0] CRC_RESIDUE = 32'hDEBB_20E3;

    function automatic logic [31:0] crc32_byte(input logic [31:0] c, input logic [7:0] d);
        for (int i = 0; i < 8; i++) c = (c[0] ^ d[i]) ? (c >> 1) ^ 32'hEDB8_8320 : (c >> 1);
        return c;
    endfunction

    // ---- the Internet checksum (RFC 1071) ------------------------------------------------
    // 16-bit ones' complement sum: add, and fold the carry out of bit 15 back into bit 0.
    // a + b <= 0x1FFFE, so after one fold the result fits in 16 bits again.
    function automatic logic [15:0] csum_add(input logic [15:0] a, input logic [15:0] b);
        logic [16:0] s;
        s = {1'b0, a} + {1'b0, b};
        return s[15:0] + {15'd0, s[16]};
    endfunction

    // the 16-bit word a byte contributes: an even byte offset is the high half of a word
    function automatic logic [15:0] csum_lane(input logic odd, input logic [7:0] b);
        return odd ? {8'h00, b} : {b, 8'h00};
    endfunction

    // ---- protocol numbers ------------------------------------------------------------------
    localparam logic [15:0] ETH_IPV4  = 16'h0800;
    localparam logic [15:0] ETH_ARP   = 16'h0806;
    localparam logic [7:0]  IP_ICMP   = 8'd1;
    localparam logic [7:0]  IP_UDP    = 8'd17;
    localparam logic [7:0]  IP_TCP    = 8'd6;
    localparam logic [7:0]  TTL       = 8'd64;

    // byte offsets in a frame (no VLAN tag, IPv4 header without options)
    localparam int ETH_HDR = 14;              // dst MAC 6, src MAC 6, EtherType 2
    localparam int IP_HDR  = 20;
    localparam int L4      = ETH_HDR + IP_HDR;    // 34: first ICMP / UDP byte
    localparam int UDP_PAY = L4 + 8;              // 42: first UDP payload byte
    localparam int ARP_END = ETH_HDR + 28;        // 42: an ARP packet's last byte + 1
    localparam int MAX_UDP_PAY = 1472;            // 1500 MTU - 20 IP - 8 UDP
    localparam int TCP_PAY = L4 + 20;             // 54: first TCP payload byte (no options sent)
    localparam int MAX_TCP_PAY = 1460;            // 1500 MTU - 20 IP - 20 TCP
    localparam int TCP_MSS = 1460;                // the MSS we offer in a SYN+ACK: what an RX slot takes

    // ---- what the receiver hands the engine, one per buffered frame -------------------------
    typedef enum logic [2:0] {
        K_NONE    = 3'd0,
        K_ARP_REQ = 3'd1,     // ARP "who has my_ip?": answer it
        K_ARP_REP = 3'd2,     // ARP "x is at y" sent to us: learn it
        K_ICMP    = 3'd3,     // ICMP echo request (ping) to my_ip: answer it
        K_UDP     = 3'd4,     // UDP datagram to my_ip with a payload: give it to the app
        K_TCP     = 3'd5      // TCP segment to my_ip (any flags, payload or none): to the TCP app
    } kind_t;

    typedef struct packed {
        kind_t        kind;
        logic [47:0]  smac;   // sender's MAC (ARP: the sender hardware address field)
        logic [31:0]  sip;    // sender's IP  (ARP: the sender protocol address field)
        logic [15:0]  sport;  // UDP source port
        logic [15:0]  dport;  // UDP destination port
        logic [10:0]  len;    // ICMP: bytes of the ICMP message; UDP, TCP: payload bytes
        // TCP only (the ports are sport/dport above)
        logic [31:0]  seq;    // sequence number
        logic [31:0]  ack;    // acknowledgment number
        logic [5:0]   flags;  // URG ACK PSH RST SYN FIN (bit 0), as in the header
        logic [3:0]   doff;   // header length in 32-bit words: the payload is at 34 + 4 doff
    } desc_t;

    // ---- the app's side: AXI-Stream bytes with the addresses as sideband (tuser) -----------
    // Received datagram, valid with every beat of it:
    typedef struct packed {
        logic [31:0]  sip;
        logic [15:0]  sport;
        logic [15:0]  dport;
        logic [10:0]  len;    // payload bytes (tlast comes with the len-th)
    } udp_rx_meta_t;
    // Datagram to send, valid (and held still) from the first beat's tvalid to tlast:
    typedef struct packed {
        logic [31:0]  dip;    // 255.255.255.255 = broadcast, no ARP needed
        logic [15:0]  dport;
        logic [15:0]  sport;
    } udp_tx_meta_t;

    // TCP segments, to and from the TCP app (a second pair of streams, beside the UDP one).
    // Received segment, valid with every beat; a segment without payload (len = 0: SYN, a bare
    // ACK, FIN) is one beat with tlast whose tdata means nothing:
    typedef struct packed {
        logic [47:0]  smac;   // the sender's MAC: the reply goes straight back to it, no ARP
        logic [31:0]  sip;
        logic [15:0]  sport;
        logic [15:0]  dport;
        logic [31:0]  seq;
        logic [31:0]  ack;
        logic [5:0]   flags;
        logic [10:0]  len;    // payload bytes
    } tcp_rx_meta_t;
    // Segment to send, held still from the first beat's tvalid to tlast. nodata: the segment
    // has no payload, and the stream is one beat (with tlast) whose tdata is ignored:
    typedef struct packed {
        logic [47:0]  dmac;
        logic [31:0]  dip;
        logic [15:0]  dport;
        logic [15:0]  sport;
        logic [31:0]  seq;
        logic [31:0]  ack;
        logic [5:0]   flags;
        logic [15:0]  win;    // receive window to advertise
        logic         mss;    // add the MSS option (TCP_MSS) to the header: for a SYN+ACK
        logic         nodata;
    } tcp_tx_meta_t;

    // counters, all wrap at 16 bits
    typedef struct packed {
        logic [15:0] rx_ok;       // frames with a good FCS
        logic [15:0] rx_bad;      // frames with a bad FCS, runts, giants
        logic [15:0] rx_drop;     // good FCS but not for us, malformed, or no free buffer
        logic [15:0] arp_tx;      // ARP replies and requests sent
        logic [15:0] icmp_tx;     // ping replies sent
        logic [15:0] udp_rx;      // datagrams given to the app
        logic [15:0] udp_tx;      // datagrams sent for the app
        logic [15:0] udp_drop;    // app datagrams dropped (no ARP answer)
    } stats_t;
endpackage
