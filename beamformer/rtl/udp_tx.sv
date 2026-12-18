// Transmit-only Ethernet/IPv4/UDP sender over RMII (100 Mbit/s, 2 bits per 50 MHz clock).
//
// Every packet has the same length and the same addresses, so the 42 header bytes, IP
// checksum included, are constants worked out at elaboration. Only the payload changes; it
// is read a byte at a time from a RAM half that the sender (bf_pkt) filled.
//
// Wire order: 7 x 0x55 preamble, 0xD5 start-of-frame, destination MAC ... payload, then the
// FCS (CRC-32 of everything after the SFD). Each byte goes out least-significant dibit first.
// Broadcast addresses by default: no ARP, and any PC on the link can listen on the port.
//
// start_tgl/half come from the system clock domain. In the board top the two clocks come from
// one MMCM, so the crossing is timed; the double flop also makes it safe if they weren't.
module udp_tx #(
    parameter logic [47:0] SRC_MAC  = 48'h02_4A_46_00_00_BF,   // locally administered
    parameter logic [47:0] DST_MAC  = 48'hFF_FF_FF_FF_FF_FF,
    parameter logic [31:0] SRC_IP   = {8'd192, 8'd168, 8'd1, 8'd50},
    parameter logic [31:0] DST_IP   = 32'hFFFF_FFFF,
    parameter int          SRC_PORT = 5006,
    parameter int          DST_PORT = 5006,
    parameter int          PAY_LEN  = 676,
    parameter int          AW       = 10                         // payload address bits per half
)(
    input  logic          eth_clk,
    input  logic          rst_n,
    input  logic          start_tgl,
    input  logic          half,
    output logic [AW:0]   rd_addr,           // {half, byte}
    input  logic [7:0]    rd_data,           // one clock after rd_addr
    output logic          tx_en,
    output logic [1:0]    txd,
    output logic          busy,
    output logic [15:0]   dropped            // starts that came while busy
);
    localparam int HDR   = 42;
    localparam int PRE   = 8;
    localparam int P0    = PRE + HDR;            // first payload byte index
    localparam int F0    = P0 + PAY_LEN;         // first FCS byte index
    localparam int TOTAL = F0 + 4;
    localparam int IP_LEN  = 20 + 8 + PAY_LEN;
    localparam int UDP_LEN = 8 + PAY_LEN;

    typedef logic [7:0] hdr_t [HDR];

    function automatic hdr_t make_hdr();
        hdr_t h;
        logic [31:0] s;
        for (int i = 0; i < 6; i++) h[i]     = DST_MAC[8 * (5 - i) +: 8];
        for (int i = 0; i < 6; i++) h[6 + i] = SRC_MAC[8 * (5 - i) +: 8];
        h[12] = 8'h08; h[13] = 8'h00;                         // IPv4
        h[14] = 8'h45; h[15] = 8'h00;                         // version 4, 20-byte header
        h[16] = 8'(IP_LEN >> 8); h[17] = 8'(IP_LEN);
        h[18] = 8'h00; h[19] = 8'h00;                         // id
        h[20] = 8'h40; h[21] = 8'h00;                         // don't fragment
        h[22] = 8'd64; h[23] = 8'd17;                         // TTL, UDP
        h[24] = 8'h00; h[25] = 8'h00;                         // checksum, filled in below
        for (int i = 0; i < 4; i++) h[26 + i] = SRC_IP[8 * (3 - i) +: 8];
        for (int i = 0; i < 4; i++) h[30 + i] = DST_IP[8 * (3 - i) +: 8];
        h[34] = 8'(SRC_PORT >> 8); h[35] = 8'(SRC_PORT);
        h[36] = 8'(DST_PORT >> 8); h[37] = 8'(DST_PORT);
        h[38] = 8'(UDP_LEN >> 8);  h[39] = 8'(UDP_LEN);
        h[40] = 8'h00; h[41] = 8'h00;                         // no UDP checksum (allowed in IPv4)
        s = 0;
        for (int i = 14; i < 34; i += 2) s += {16'h0, h[i], h[i + 1]};
        s = (s & 32'hFFFF) + (s >> 16);
        s = (s & 32'hFFFF) + (s >> 16);
        h[24] = ~s[15:8];
        h[25] = ~s[7:0];
        return h;
    endfunction

    localparam hdr_t HDR_BYTES = make_hdr();

    function automatic logic [31:0] crc_dibit(input logic [31:0] c, input logic [1:0] d);
        for (int i = 0; i < 2; i++)
            c = (c >> 1) ^ (((c[0] ^ d[i]) != 1'b0) ? 32'hEDB8_8320 : 32'h0);
        return c;
    endfunction

    // ---- start ------------------------------------------------------------------------
    logic r1, r2, seen, go;
    always_ff @(posedge eth_clk or negedge rst_n) begin
        if (!rst_n) {r1, r2, seen} <= '0;
        else begin
            r1   <= start_tgl;
            r2   <= r1;
            seen <= r2;
        end
    end
    assign go = r2 != seen;

    // ---- byte/dibit sequencer ------------------------------------------------------------
    logic [$clog2(TOTAL)-1:0] bi;
    logic [1:0]               di;
    logic                     hq;
    logic [7:0]               pay_q;
    logic [31:0]              crc;
    logic [7:0]               cur;

    // payload byte bi+1 is fetched during byte bi, latched at its last dibit
    always_comb begin
        int nxt;
        nxt = int'(bi) + 1 - P0;
        if (nxt < 0 || nxt >= PAY_LEN) nxt = 0;
        rd_addr = {hq, AW'(nxt)};
    end

    int b;
    assign b = int'(bi);
    always_comb begin
        if (b < PRE - 1)       cur = 8'h55;
        else if (b == PRE - 1) cur = 8'hD5;
        else if (b < P0)       cur = HDR_BYTES[b - PRE];
        else if (b < F0)       cur = pay_q;
        else                   cur = ~crc[8 * (b - F0) +: 8];
    end

    always_ff @(posedge eth_clk or negedge rst_n) begin
        if (!rst_n) begin
            busy <= 1'b0; bi <= '0; di <= '0; hq <= 1'b0; pay_q <= '0;
            crc <= '1; tx_en <= 1'b0; txd <= '0; dropped <= '0;
        end else begin
            if (go && busy) dropped <= dropped + 1'b1;
            if (!busy) begin
                tx_en <= 1'b0;
                txd   <= '0;
                if (go) begin
                    busy <= 1'b1; bi <= '0; di <= '0; hq <= half; crc <= '1;
                end
            end else begin
                logic [1:0] d;
                d = cur[2 * di +: 2];
                tx_en <= 1'b1;
                txd   <= d;
                if (b >= PRE && b < F0) crc <= crc_dibit(crc, d);
                di <= di + 1'b1;
                if (di == 2'd3) begin
                    pay_q <= rd_data;
                    if (b == TOTAL - 1) busy <= 1'b0;
                    else                 bi   <= bi + 1'b1;
                end
            end
        end
    end
endmodule
