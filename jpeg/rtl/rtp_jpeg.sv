// RTP/JPEG packetizer (RFC 2435 over RFC 3550): jpeg_enc's scan bytes in, UDP datagrams out on
// netstack's app stream (net_engine.sv: s_* steady from the first beat to tlast).
//
// Each datagram: a 12-byte RTP header (version 2, payload type 26 = JPEG, a sequence number
// counting datagrams, the frame's 90 kHz time stamp, the SSRC; the marker bit on a frame's last
// datagram), an 8-byte JPEG header (type-specific 0, the 24-bit byte offset of this piece in the
// frame's scan, type 1 = 4:2:0, Q, width / 8, height / 8), then up to PAYLOAD scan bytes. Q is
// 1..99, so the receiver makes the quantization tables itself and none are sent; with type 1 it
// adds the standard Huffman tables and the headers, and the EOI after the marked datagram.
//
// The scan bytes wait in a FIFO (a block RAM), and the lengths of the frames whose last byte has
// arrived in a small second one. A datagram starts when its whole payload is in: PAYLOAD bytes,
// keeping at least one byte back while the frame's length isn't known (so a frame's last datagram
// is never empty), or the frame's remaining bytes once it is. When the FIFO is full the encoder
// waits (jpeg_enc then drops frames, never the bytes of one). With en low (nobody is watching)
// the datagrams are made and thrown away at a byte a clock, so the encoder never stops.
module rtp_jpeg #(
    parameter int PAYLOAD    = 1400,         // scan bytes per datagram: 20 + 8 + 20 + 1400 < 1500
    parameter int DEPTH      = 16384,        // scan bytes buffered (a power of 2)
    parameter int CLK_HZ     = 50_000_000,
    parameter int W16B       = 6,
    parameter int H16B       = 5
)(
    input  logic                    clk,
    input  logic                    rst_n,
    // from jpeg_enc
    input  logic                    i_valid,
    output logic                    i_ready,
    input  logic [7:0]              i_data,
    input  logic                    i_last,
    input  logic                    info_valid,
    output logic                    info_ready,
    input  logic [31:0]             info_ts,
    input  logic [6:0]              info_q,
    input  logic [W16B-1:0]         info_w16,
    input  logic [H16B-1:0]         info_h16,
    output logic [31:0]             ts90k,       // the 90 kHz media clock, for jpeg_enc's ts_in
    // where to
    input  logic                    en,
    input  logic [31:0]             dip,
    input  logic [15:0]             dport,
    input  logic [15:0]             sport,
    input  logic [31:0]             ssrc,
    // to the stack
    output logic                    s_tvalid,
    input  logic                    s_tready,
    output logic [7:0]              s_tdata,
    output logic                    s_tlast,
    output net_pkg::udp_tx_meta_t   s_tuser,
    // counters
    output logic [15:0]             n_pkts,      // datagrams sent (with en)
    output logic [15:0]             n_sent,      // frames sent (with en, from their first datagram)
    output logic [15:0]             n_quiet      // frames thrown away (en low)
);
    // ---- 90 kHz clock: + 9 / 5000 a clock at 50 MHz ----------------------------------------
    localparam int STEP = 9, MOD = CLK_HZ / 10_000;           // 9 ticks every CLK_HZ / 10k clocks
    localparam int PB = $clog2(MOD + STEP);
    logic [PB-1:0] ph;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin ph <= '0; ts90k <= '0; end
        else if (ph + PB'(STEP) >= PB'(MOD)) begin ph <= ph + PB'(STEP) - PB'(MOD); ts90k <= ts90k + 1'b1; end
        else ph <= ph + PB'(STEP);
    end

    // ---- buffers ----------------------------------------------------------------------------
    localparam int CB = $clog2(DEPTH);
    logic        d_full, d_valid, d_rd;
    logic [7:0]  d_out;
    logic [CB:0] d_count;
    logic        l_full, l_valid, l_rd;
    logic [23:0] l_out, flen;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [3:0]  l_count;
    /* verilator lint_on UNUSEDSIGNAL */
    assign i_ready = !d_full && !l_full;
    jpeg_fifo #(.W (8), .DEPTH (DEPTH)) u_data (
        .clk, .rst_n, .wr (i_valid && i_ready), .din (i_data), .full (d_full),
        .rd (d_rd), .valid (d_valid), .dout (d_out), .count (d_count)
    );
    jpeg_fifo #(.W (24), .DEPTH (8)) u_len (
        .clk, .rst_n, .wr (i_valid && i_ready && i_last), .din (flen + 1'b1), .full (l_full),
        .rd (l_rd), .valid (l_valid), .dout (l_out), .count (l_count)
    );
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) flen <= '0;
        else if (i_valid && i_ready) flen <= i_last ? '0 : flen + 1'b1;
    end

    // ---- datagrams ---------------------------------------------------------------------------
    typedef enum logic [1:0] {P_IDLE, P_HDR, P_PAY} pst_t;
    pst_t        pst;
    logic [23:0] off, rem;
    logic [10:0] n, left;                    // this datagram's payload; bytes still to send
    logic        last, p_en;
    logic [4:0]  hi;
    logic [15:0] seq;
    logic [7:0]  hb;
    logic        go, beat;
    always_comb begin
        rem = l_out - off;
        go  = 1'b0;
        if (info_valid && l_valid)                      go = 1'b1;
        else if (info_valid && 32'(d_count) > PAYLOAD)  go = 1'b1;
    end
    assign beat = !p_en || s_tready;                   // thrown away: one a clock

    always_comb begin
        case (hi)
            5'd0:  hb = 8'h80;                                       // V=2
            5'd1:  hb = {last, 7'd26};                               // M, PT 26
            5'd2:  hb = seq[15:8];
            5'd3:  hb = seq[7:0];
            5'd4:  hb = info_ts[31:24];
            5'd5:  hb = info_ts[23:16];
            5'd6:  hb = info_ts[15:8];
            5'd7:  hb = info_ts[7:0];
            5'd8:  hb = ssrc[31:24];
            5'd9:  hb = ssrc[23:16];
            5'd10: hb = ssrc[15:8];
            5'd11: hb = ssrc[7:0];
            5'd12: hb = 8'd0;                                        // type-specific
            5'd13: hb = off[23:16];
            5'd14: hb = off[15:8];
            5'd15: hb = off[7:0];
            5'd16: hb = 8'd1;                                        // type 1: 4:2:0
            5'd17: hb = {1'b0, info_q};
            5'd18: hb = 8'({info_w16, 1'b0});                        // width / 8
            default: hb = 8'({info_h16, 1'b0});                      // height / 8
        endcase
    end

    assign s_tvalid = p_en && (pst == P_HDR || pst == P_PAY);
    assign s_tdata  = pst == P_HDR ? hb : d_out;
    assign s_tlast  = pst == P_PAY && left == 11'd1;
    assign d_rd     = pst == P_PAY && beat;
    assign l_rd     = pst == P_PAY && beat && left == 11'd1 && last;
    assign info_ready = l_rd;
`ifndef SYNTHESIS
    // the claim above: a datagram starts only with its whole payload in the FIFO
    always_ff @(posedge clk) if (rst_n && d_rd) assert (d_valid) else $error("rtp_jpeg: payload byte missing");
`endif

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pst <= P_IDLE; off <= '0; n <= '0; left <= '0; last <= 1'b0; p_en <= 1'b0; hi <= '0;
            seq <= '0; s_tuser <= '0; n_pkts <= '0; n_sent <= '0; n_quiet <= '0;
        end else begin
            case (pst)
                P_IDLE: if (go) begin
                    if (l_valid && rem <= 24'(PAYLOAD)) begin n <= 11'(rem); last <= 1'b1; end
                    else begin n <= 11'(PAYLOAD); last <= 1'b0; end
                    p_en <= en;
                    s_tuser <= '{dip: dip, dport: dport, sport: sport};
                    hi  <= '0;
                    pst <= P_HDR;
                    if (off == 0) begin
                        if (en) n_sent  <= n_sent + 1'b1;
                        else    n_quiet <= n_quiet + 1'b1;
                    end
                end
                P_HDR: if (beat) begin
                    hi <= hi + 1'b1;
                    if (hi == 5'd19) begin pst <= P_PAY; left <= n; end
                end
                default: if (beat) begin
                    left <= left - 1'b1;
                    if (left == 11'd1) begin
                        pst <= P_IDLE;
                        seq <= seq + 1'b1;
                        if (p_en) n_pkts <= n_pkts + 1'b1;
                        off <= last ? '0 : off + 24'(n);
                    end
                end
            endcase
        end
    end
endmodule
