// A TCP server with no connection state: every segment is answered from that segment alone.
// It serves one short response per connection (http_status.sv's pages), which is all a status
// page needs, and it can't run out of connections, because it keeps none.
//
// The trick is the SYN cookie (D. J. Bernstein, 1996; Linux uses it under SYN floods): the
// initial sequence number (ISN) the server picks for a connection is a hash of the client's
// address and port, a secret, and a coarse clock (the epoch). The client acknowledges that
// number in every segment after its SYN, so the server can recompute the hash and tell
//   - that the segment belongs to a handshake it really answered (not a stray or forged ACK),
//   - and how far into the server's own byte stream the client has got: ack - ISN - 1.
// That offset is all the state a one-response server needs:
//
//   client                         server (no memory between rows)
//   SYN seq=x            ───►      SYN+ACK  seq=C   ack=x+1  MSS 1460     C = cookie
//   ACK ack=C+1          ───►      (nothing: the handshake's last step)
//   "GET / ..." ack=C+1  ───►      response + PSH + FIN, seq=C+1, ack = the request's end
//                                  (offset 0 and data: a request. A lost response means
//                                  the client sends the request again: answered again)
//   ACK ack=C+L+2        ───►      (nothing: it has everything)
//   FIN ack=C+L+2        ───►      ACK of the FIN (offset > 0 and a FIN or data: just ACK)
//
// Anything else gets what RFC 9293 says a closed port or unknown connection gets: a RST
// (a SYN to another port; an ACK whose cookie doesn't check out; a SYN+ACK), or nothing (a
// RST; a segment without ACK). See docs/learn/12-tcp-http.md for the whole story, and the
// limits: the request must fit in the client's first data segment (browsers send it in one),
// the response in one segment of 536 bytes (the client's MSS isn't kept, so 536, RFC 9293's
// default, is all the server may assume), and the cookie's hash is a CRC (linear, so not a defence against a
// determined attacker the way Linux's SipHash cookies are).
//
// Cookie: C = H + (epoch << 24), H = CRC-32 of {secret, client IP, client port}. The epoch
// counts 2^EPOCH_LOG2 clocks (43 s at 50 MHz); a cookie from this epoch or the one before is
// accepted, so a connection has 43..86 s to finish. The secret is the free-running clock
// counter when the first segment arrives after reset.
module tcp_server #(
    parameter logic [15:0] PORT       = 16'd80,
    parameter int          EPOCH_LOG2 = 31,
    // the window we advertise: two segments (the stack's two receive slots). Not one: Linux
    // caps its segments at half the biggest window the peer offered (tcp_bound_to_half_wnd),
    // so a 1460 window would split a 700-byte browser request in two
    parameter logic [15:0] WIN        = 16'd2920,
    parameter int          OMAX       = 1024         // offsets above this fail the cookie check
)(
    input  logic                    clk,
    input  logic                    rst_n,
    // segments from the stack (net_stack tm_*)
    input  logic                    tm_tvalid,
    output logic                    tm_tready,
    input  logic [7:0]              tm_tdata,
    input  logic                    tm_tlast,
    input  net_pkg::tcp_rx_meta_t   tm_tuser,
    // segments to the stack (net_stack ts_*)
    output logic                    ts_tvalid,
    input  logic                    ts_tready,
    output logic [7:0]              ts_tdata,
    output logic                    ts_tlast,
    output net_pkg::tcp_tx_meta_t   ts_tuser,
    // the HTTP side (http_status)
    output logic                    req_v,
    output logic                    req_first,
    output logic [7:0]              req_d,
    output logic                    go,
    input  logic                    rsp_valid,
    output logic                    rsp_ready,
    input  logic [7:0]              rsp_data,
    input  logic                    rsp_last,
    // counters (wrap at 16 bits)
    output logic [15:0]             n_syn,       // SYN+ACKs sent (connections offered)
    output logic [15:0]             n_rsp,       // responses sent
    output logic [15:0]             n_rst        // RSTs sent
);
    import net_pkg::*;
    localparam int FIN = 0, SYN = 1, RST = 2, PSH = 3, ACK = 4;

    typedef enum logic [1:0] {S_RX, S_HASH, S_DEC, S_TX} st_t;
    st_t st;

    // ---- the secret and the epoch ----------------------------------------------------------
    localparam int CW = (EPOCH_LOG2 + 8 > 32) ? EPOCH_LOG2 + 8 : 32;
    logic [CW-1:0]         ctr;          // free-running: the epoch is bits EPOCH_LOG2 + 7..EPOCH_LOG2
    logic [31:0]           secret;
    logic                  have_secret;
    logic [7:0]            ep;
    assign ep = ctr[EPOCH_LOG2 +: 8];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ctr <= '0; secret <= '0; have_secret <= 1'b0;
        end else begin
            ctr <= ctr + 1'b1;
            if (tm_tvalid && !have_secret) begin
                secret      <= ctr[31:0] ^ 32'h4A46_5055;
                have_secret <= 1'b1;
            end
        end
    end

    // ---- receive: latch the segment's tuser, pass its payload to http_status ---------------
    // tm_tready is high exactly while the server waits for a segment, and stays high until the
    // segment's last beat. The engine starts a delivery only while it sees tm_tready (and no
    // ts_tvalid), so it never gets stuck handing over a segment while the server works out
    // its answer to the last one (S_HASH, S_DEC, and S_TX while http_status converts numbers)
    tcp_rx_meta_t r;                     // the segment being answered
    logic         first;                 // the next beat is a segment's first
    assign tm_tready = st == S_RX;
    assign req_v     = tm_tvalid && tm_tready && tm_tuser.len != '0;
    assign req_first = first;
    assign req_d     = tm_tdata;

    // ---- H = CRC-32 over the 10 bytes {secret, sip, sport}, a byte a clock -------------------
    logic [3:0]  hk;
    logic [31:0] crc;
    logic [79:0] hin;
    assign hin = {secret, r.sip, r.sport};
    logic [31:0] h;
    assign h = ~crc;

    // ---- the decision (S_DEC), from r and h -------------------------------------------------
    logic        f_syn, f_ack, f_rst, f_fin, port_ok, ck_ok, req, none;
    logic [31:0] d, seg_end, cookie;
    logic [23:0] off;
    assign f_syn   = r.flags[SYN];
    assign f_ack   = r.flags[ACK];
    assign f_rst   = r.flags[RST];
    assign f_fin   = r.flags[FIN];
    assign port_ok = r.dport == PORT;
    assign seg_end = r.seq + 32'(r.len) + 32'(f_syn) + 32'(f_fin);
    assign cookie  = h + {ep, 24'd0};
    assign d       = r.ack - h - 32'd1;
    assign off     = d[23:0];
    assign ck_ok   = (d[31:24] == ep || d[31:24] == ep - 8'd1) && off <= 24'(OMAX);
    logic [5:0]  t_flags;
    logic [31:0] t_seq, t_ack;
    logic        t_nodata;
    always_comb begin
        none = 1'b0; req = 1'b0; t_nodata = 1'b1;
        t_seq = r.ack; t_ack = seg_end; t_flags = 6'd0;
        if (f_rst) begin
            none = 1'b1;                                     // never answer a RST
        end else if (!port_ok || (f_syn && f_ack) || (f_ack && !f_syn && !ck_ok)) begin
            // no such connection: RST. With an ACK in the segment the RST takes its number;
            // without one, the RST acknowledges the segment instead (RFC 9293 3.10.7.1)
            if (f_ack) t_flags = 6'(1 << RST);
            else begin t_seq = '0; t_flags = 6'((1 << RST) | (1 << ACK)); end
        end else if (f_syn) begin
            t_seq = cookie; t_ack = r.seq + 32'd1;           // data on a SYN isn't taken
            t_flags = 6'((1 << SYN) | (1 << ACK));
        end else if (!f_ack) begin
            none = 1'b1;                                     // no ACK, no SYN, no RST: drop
        end else if (off == '0 && r.len != '0) begin
            req = 1'b1; t_nodata = 1'b0;                     // the request: the response
            t_flags = 6'((1 << ACK) | (1 << PSH) | (1 << FIN));
        end else if (off == '0 && f_fin) begin
            t_flags = 6'((1 << ACK) | (1 << FIN));           // closed before asking: close too
        end else if (off != '0 && (r.len != '0 || f_fin)) begin
            t_flags = 6'(1 << ACK);                          // after the response: ACK it
        end else begin
            none = 1'b1;                                     // a bare ACK: nothing to say
        end
    end

    // ---- send -------------------------------------------------------------------------------
    logic [5:0]  o_flags;
    logic [31:0] o_seq, o_ack;
    logic        o_nodata;
    assign ts_tuser = '{dmac: r.smac, dip: r.sip, dport: r.sport, sport: r.dport,
                        seq: o_seq, ack: o_ack, flags: o_flags,
                        win: o_flags[RST] ? 16'd0 : WIN,
                        mss: o_flags[SYN], nodata: o_nodata};
    assign ts_tvalid = st == S_TX && (o_nodata || rsp_valid);
    assign ts_tdata  = o_nodata ? 8'h00 : rsp_data;
    assign ts_tlast  = o_nodata || rsp_last;
    assign rsp_ready = st == S_TX && !o_nodata && ts_tready;
    assign go        = st == S_DEC && req;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_RX; r <= '0; first <= 1'b1; hk <= '0; crc <= '0;
            o_flags <= '0; o_seq <= '0; o_ack <= '0; o_nodata <= 1'b1;
            n_syn <= '0; n_rsp <= '0; n_rst <= '0;
        end else begin
            case (st)
                S_RX: if (tm_tvalid) begin
                    r     <= tm_tuser;
                    first <= tm_tlast;
                    if (tm_tlast) begin
                        hk  <= '0;
                        crc <= CRC_INIT;
                        st  <= S_HASH;
                    end
                end
                S_HASH: begin
                    crc <= crc32_byte(crc, hin[8 * (4'd9 - hk) +: 8]);
                    hk  <= hk + 4'd1;
                    if (hk == 4'd9) st <= S_DEC;
                end
                S_DEC: begin
                    o_flags <= t_flags; o_seq <= t_seq; o_ack <= t_ack; o_nodata <= t_nodata;
                    st <= none ? S_RX : S_TX;
                    if (!none) begin
                        if (t_flags[RST])      n_rst <= n_rst + 16'd1;
                        else if (t_flags[SYN]) n_syn <= n_syn + 16'd1;
                        else if (req)          n_rsp <= n_rsp + 16'd1;
                    end
                end
                S_TX: if (ts_tvalid && ts_tready && ts_tlast) st <= S_RX;
                default: st <= S_RX;
            endcase
        end
    end
endmodule
