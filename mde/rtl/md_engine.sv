// The market data engine: an app on the netstack UDP/IP stack (the same m_* / s_* streams as
// netstack's udp_echo). md_rx parses the feed, md_book keeps the books; this module takes a
// snapshot of the best levels at the end of each feed datagram, sends the top-of-book update
// (only the symbols that changed: conflation), a MoldUDP64 re-request when md_rx found a gap,
// answers the control datagrams, and keeps the counters and the latency statistics.
//
// Publishing. A feed datagram's end only marks the tops as possibly changed (`dirty`): it never
// waits for the output. The update goes out at the next clock when the output is idle and the
// parser sits between datagrams with the book idle: normally the clock after the datagram's end,
// but while the previous update is still waiting for the stack, later datagrams are folded into
// one update (conflation that grows with the load, so the output can't fall behind the feed).
// Each update lists the slots whose tops differ from what they last published, and carries the
// sequence number its snapshot reflects (with the slots' locate codes and base prices, so a 'C'
// arriving meanwhile can't change it). A re-request or a control reply waits the same way (only
// the newest of each).
//
// Deadlock freedom against the stack. The stack never starts handing a datagram over while
// s_tvalid is up, and the app must take a datagram it has started handing over. So nothing on
// the input side ever waits for the output: md_rx waits only for the book (a bounded number of
// clocks), at a message's end or a datagram's end, and every answer (update, re-request,
// control reply) is only marked pending there and sent when the output is free. The output,
// once started, keeps s_tvalid up without a gap until its last datagram (update, then
// re-request) is taken. formal/rx proves md_rx's half; the block testbench checks every clock
// that the parser never holds a datagram for anything else.
//
// Latency: ts_now (the stack's timestamp input) is a free-running clock counter here, so the
// stack stamps each received frame at its first byte after the SFD (m_tts) and, for an update
// sent with s_tsreq, the first byte of the frame on the wire (tx_ts). The difference is the
// wire-to-wire latency in clocks of 20 ns, for every update (one is on its way at a time).
// `react` takes off the time the incoming frame itself took on the wire (4 clocks a byte),
// leaving the time from its last bit to the reply's first: the histogram counts that.
module md_engine #(
    parameter int NSYM     = 8,
    parameter int LEVELS   = 1024,
    parameter int HB       = 10,
    parameter int WAYS     = 4,
    parameter int REQ_WAIT = 250_000,
    parameter int HSH      = 5,          // histogram bin = react >> HSH clocks (32 = 640 ns)
    localparam int NB = 2 * NSYM,
    localparam int LB = $clog2(LEVELS),
    localparam int SB = NSYM > 1 ? $clog2(NSYM) : 1
)(
    input  logic                    clk,
    input  logic                    rst_n,
    input  logic [31:0]             now,          // the clock counter (ts_now's low bits)
    // the stack's UDP app port
    input  logic                    m_tvalid,
    output logic                    m_tready,
    input  logic [7:0]              m_tdata,
    input  logic                    m_tlast,
    input  net_pkg::udp_rx_meta_t   m_tuser,
    input  logic [79:0]             m_tts,
    output logic                    s_tvalid,
    input  logic                    s_tready,
    output logic [7:0]              s_tdata,
    output logic                    s_tlast,
    output net_pkg::udp_tx_meta_t   s_tuser,
    output logic                    s_tsreq,
    input  logic                    tx_ts_v,
    input  logic [79:0]             tx_ts,
    input  logic                    rx_pend,      // the stack has received frames waiting
    // for the board (LEDs, display)
    output logic [md_pkg::NSTAT-1:0][31:0] stats,
    output logic [NSYM-1:0][31:0]   bid_px,       // the last published tops, per slot
    output logic [NSYM-1:0][31:0]   ask_px,
    output logic                    gap_wait      // waiting for re-sent messages
);
    import md_pkg::*;
    /* verilator lint_off UNUSEDSIGNAL */
    logic unused;
    assign unused = ^m_tts[79:32] ^ ^tx_ts[79:32];
    /* verilator lint_on UNUSEDSIGNAL */

    // ---- parser and books ----------------------------------------------------------------------
    logic           msg_v, msg_rdy, side_ok, side;
    op_t            op;
    logic [SB-1:0]  slot;
    logic [63:0]    ref_no, nref, expected;
    logic [31:0]    shares, price;
    logic [NSYM-1:0][15:0] locate;
    logic [NSYM-1:0][31:0] base;
    logic [31:0]    pub_ip, req_ip, eop_ts, eop_ip;
    logic [15:0]    pub_port, req_port, eop_port, req_cnt;
    logic           eop_v, eop_rdy, eop_req;
    logic [1:0]     eop_kind;
    logic [10:0]    eop_len;
    logic [79:0]    req_sess;
    logic [63:0]    req_seq;
    logic ev_pkt, ev_applied, ev_dup, ev_gap, ev_req, ev_bad_session, ev_malformed, ev_other_type,
          ev_other_symbol, ev_eos, ev_rej, ev_full, ev_unk;

    md_rx #(.NSYM (NSYM), .REQ_WAIT (REQ_WAIT)) u_rx (
        .clk, .rst_n, .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser, .m_tts (m_tts[31:0]),
        .msg_v, .msg_rdy, .op, .slot, .side_ok, .side, .ref_no, .nref, .shares, .price,
        .locate, .base, .pub_ip, .pub_port, .req_ip, .req_port,
        .eop_v, .eop_rdy, .eop_kind, .eop_req, .req_sess, .req_seq, .req_cnt, .eop_ts, .eop_len,
        .eop_ip, .eop_port,
        .ev_pkt, .ev_applied, .ev_dup, .ev_gap, .ev_req, .ev_bad_session, .ev_malformed,
        .ev_other_type, .ev_other_symbol, .ev_eos, .expected, .boundary
    );

    logic                    clear, book_idle;
    logic [NB-1:0]           top_v;
    logic [NB-1:0][LB-1:0]   top_idx;
    logic [NB-1:0][31:0]     top_q;
    md_book #(.NSYM (NSYM), .LEVELS (LEVELS), .HB (HB), .WAYS (WAYS)) u_book (
        .clk, .rst_n, .clear, .idle (book_idle),
        .msg_v, .msg_rdy, .op, .slot, .side_ok, .side, .ref_no, .nref, .shares, .price, .base,
        .top_v, .top_idx, .top_q, .ev_rej, .ev_full, .ev_unk
    );

    // ---- end of a datagram: snapshot, then output -----------------------------------------------
    typedef enum logic [1:0] { T_IDLE, T_PUB, T_REQ, T_REP } tst_t;
    tst_t tst;
    logic go, boundary, dirty, pend_req, pend_rep, start, start_pub, start_rep;
    // a datagram's end waits only for the book to finish its last message
    assign eop_rdy = book_idle;
    assign go      = eop_v && eop_rdy;
    // an update (or a lone re-request) starts: the output is idle, the parser between datagrams
    // An update also waits until the last one has left the wire (lat_busy: its first byte hasn't
    // gone yet; wire_cnt: clocks until its last byte and the gap after it have). The stack then
    // never holds a finished update in SEND, where it could serve no received frame.
    logic wire_free;
    assign wire_free = !lat_busy && wire_cnt == '0;
    // Nothing starts while received frames wait in the stack (rx_pend): the stack would build our
    // frame first (an app's datagram goes before a received one), and with its two receive slots
    // full the next frame off the wire would be dropped. They are fed through at 1 byte a clock,
    // 4x the wire, so the wait is short, and the update then covers them too.
    logic out_ok;
    assign out_ok    = tst == T_IDLE && !go && !rx_pend;
    assign start_pub = out_ok && dirty && boundary && book_idle && wire_free;
    assign start_rep = out_ok && !start_pub && pend_rep;
    assign start     = out_ok && !start_pub && !start_rep && pend_req && !dirty;

    // a top as published: {bid valid, bid level, bid shares, ask valid, ask level, ask shares}
    typedef struct packed {
        logic          bv;
        logic [LB-1:0] bi;
        logic [31:0]   bq;
        logic          av;
        logic [LB-1:0] ai;
        logic [31:0]   aq;
    } top_t;
    top_t [NSYM-1:0] cur, last, snap;
    logic [NSYM-1:0] chg, rem;
    always_comb
        for (int s = 0; s < NSYM; s++) begin
            cur[s] = '{bv: top_v[2*s], bi: top_idx[2*s], bq: top_q[2*s],
                       av: top_v[2*s+1], ai: top_idx[2*s+1], aq: top_q[2*s+1]};
            chg[s] = cur[s] != last[s];
        end

    logic [31:0]   pub_seq, p_ts, d_ts;          // d_ts: arrival of the last datagram folded in
    logic [10:0]   d_len;
    logic [63:0]   p_fseq;
    logic [7:0]    p_n;
    logic          p_req, p_q;                   // re-request after the update; 'q' reply
    logic          q_q, seq_rst;                 // the pending reply is 'q'; restart pub_seq
    logic [31:0]   q_ip;                         // where the pending reply goes
    logic [15:0]   q_port;
    logic [31:0]   rp_ip;                        // where the reply being sent goes
    logic [15:0]   rp_port;
    logic [NSYM-1:0][15:0] snap_loc;             // the update's locate codes and base prices
    logic [NSYM-1:0][31:0] snap_base;
    logic [79:0]   r_sess;
    logic [63:0]   r_seq;
    logic [15:0]   r_cnt;
    logic [31:0]   r_ip;
    logic [15:0]   r_port;
    logic [7:0]    k;                            // byte in the header / entry / datagram
    logic [SB-1:0] ce;                           // the entry's slot
    logic          in_ent;                       // past the update's header
    logic [31:0]   e_bpx, e_apx;                 // the entry's prices (from its byte 1 on)
    logic          lat_busy;                     // the last update's first byte isn't out yet
    logic [12:0]   wire_cnt;                     // then: clocks until it is all out
    logic [7:0]    p_len;                        // its payload bytes
    logic [31:0]   lat_rx, lat_ext;              // the timed frame's arrival, its time on the wire
    logic [23:0]   lat_to;

    function automatic logic [7:0] popc(input logic [NSYM-1:0] m);
        logic [7:0] c;
        c = '0;
        for (int i = 0; i < NSYM; i++) c += 8'(m[i]);
        return c;
    endfunction
    function automatic logic [SB-1:0] lowest(input logic [NSYM-1:0] m);
        logic [SB-1:0] p;
        p = '0;
        for (int i = NSYM - 1; i >= 0; i--) if (m[i]) p = SB'(i);
        return p;
    endfunction
    function automatic logic [31:0] px(input logic v, input logic [LB-1:0] i, input logic [31:0] b);
        return v ? b + 32'(i) * 32'(TICK) : 32'd0;
    endfunction

    // the byte on the stream
    logic [7:0]  hb, ko3, ko1;
    assign ko3 = k - 8'd3;               // entry byte 3.. : the four 32-bit fields
    assign ko1 = k - 8'd1;               // reply byte 1.. : the counters
    logic [31:0] sw;
    logic [NSYM-1:0] rem_n;
    assign rem_n = rem & ~(NSYM'(1) << ce);
    always_comb begin
        s_tdata = 8'h00; s_tlast = 1'b0;
        hb = 8'h00; sw = '0;
        case (tst)
            T_PUB: if (!in_ent) begin
                case (k)
                    8'd0:  hb = "T";
                    8'd1:  hb = pub_seq[31:24]; 8'd2: hb = pub_seq[23:16];
                    8'd3:  hb = pub_seq[15:8];  8'd4: hb = pub_seq[7:0];
                    8'd5:  hb = p_fseq[63:56];  8'd6: hb = p_fseq[55:48];
                    8'd7:  hb = p_fseq[47:40];  8'd8: hb = p_fseq[39:32];
                    8'd9:  hb = p_fseq[31:24];  8'd10: hb = p_fseq[23:16];
                    8'd11: hb = p_fseq[15:8];   8'd12: hb = p_fseq[7:0];
                    8'd13: hb = p_ts[31:24];    8'd14: hb = p_ts[23:16];
                    8'd15: hb = p_ts[15:8];     8'd16: hb = p_ts[7:0];
                    default: hb = p_n;
                endcase
                s_tdata = hb;
            end else begin
                case (k)
                    8'd0: s_tdata = 8'(ce);
                    8'd1: s_tdata = snap_loc[ce][15:8];
                    8'd2: s_tdata = snap_loc[ce][7:0];
                    default: begin
                        case (ko3[3:2])
                            2'd0:    sw = e_bpx;
                            2'd1:    sw = snap[ce].bq;
                            2'd2:    sw = e_apx;
                            default: sw = snap[ce].aq;
                        endcase
                        s_tdata = sw[8 * (3 - int'(ko3[1:0])) +: 8];
                    end
                endcase
                s_tlast = k == 8'd18 && rem_n == '0;
            end
            T_REQ: begin
                if (k < 8'd10)      s_tdata = r_sess[8 * (9 - 32'(k)) +: 8];
                else if (k < 8'd18) s_tdata = r_seq[8 * (17 - 32'(k)) +: 8];
                else if (k == 8'd18) s_tdata = r_cnt[15:8];
                else                 s_tdata = r_cnt[7:0];
                s_tlast = k == 8'd19;
            end
            T_REP: begin
                if (k == 8'd0) s_tdata = p_q ? "q" : "c";
                else begin
                    sw = stats[ko1[7:2]];
                    s_tdata = sw[8 * (3 - int'(ko1[1:0])) +: 8];
                end
                s_tlast = !p_q || k == 8'(4 * NSTAT);
            end
            default: ;
        endcase
    end
    assign s_tvalid = tst != T_IDLE;
    assign s_tsreq  = tst == T_PUB;              // every update is timed
    always_comb begin
        s_tuser = '0;
        case (tst)
            T_PUB:   s_tuser = '{dip: pub_ip, dport: pub_port, sport: PUB_PORT};
            T_REQ:   s_tuser = '{dip: r_ip,   dport: r_port,   sport: FEED_PORT};
            default: s_tuser = '{dip: rp_ip, dport: rp_port, sport: CTRL_PORT};
        endcase
    end
    logic beat;
    assign beat = s_tvalid && s_tready;

    // ---- the counters ----------------------------------------------------------------------------
    logic [NSTAT-1:0][31:0] cnt;
    logic [31:0] lat_d, react;
    assign lat_d = tx_ts[31:0] - lat_rx;
    assign react = lat_d - lat_ext;
    logic [3:0]  hbin;
    assign hbin = (react >> HSH) > 32'd15 ? 4'd15 : 4'((react >> HSH));
    always_comb begin
        stats = cnt;
        stats[S_EXPECTED] = expected[31:0];
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tst <= T_IDLE; last <= '0; snap <= '0; rem <= '0; pub_seq <= '0; p_ts <= '0;
            p_fseq <= '0; p_n <= '0; p_req <= 1'b0; p_q <= 1'b0; wire_cnt <= '0; p_len <= '0;
            q_q <= 1'b0; seq_rst <= 1'b0; q_ip <= '0; q_port <= '0; rp_ip <= '0; rp_port <= '0;
            snap_loc <= '0; snap_base <= '0; pend_rep <= 1'b0;
            r_sess <= '0; r_seq <= '0; r_cnt <= '0; r_ip <= '0; r_port <= '0;
            k <= '0; ce <= '0; in_ent <= 1'b0; e_bpx <= '0; e_apx <= '0; clear <= 1'b0;
            lat_busy <= 1'b0; lat_rx <= '0; lat_ext <= '0; lat_to <= '0;
            cnt <= '0; cnt[S_LAT_MIN] <= '1;
            bid_px <= '0; ask_px <= '0; gap_wait <= 1'b0;
            dirty <= 1'b0; pend_req <= 1'b0; d_ts <= '0; d_len <= '0;
        end else begin
            clear <= 1'b0;
            // events
            if (ev_pkt)          cnt[S_PKTS]         <= cnt[S_PKTS] + 1'b1;
            if (ev_applied)      cnt[S_APPLIED]      <= cnt[S_APPLIED] + 1'b1;
            if (ev_dup)          cnt[S_DUP]          <= cnt[S_DUP] + 1'b1;
            if (ev_gap)          cnt[S_GAPS]         <= cnt[S_GAPS] + 1'b1;
            if (ev_req)          cnt[S_REQUESTS]     <= cnt[S_REQUESTS] + 1'b1;
            if (ev_bad_session)  cnt[S_BAD_SESSION]  <= cnt[S_BAD_SESSION] + 1'b1;
            if (ev_malformed)    cnt[S_MALFORMED]    <= cnt[S_MALFORMED] + 1'b1;
            if (ev_other_type)   cnt[S_OTHER_TYPE]   <= cnt[S_OTHER_TYPE] + 1'b1;
            if (ev_other_symbol) cnt[S_OTHER_SYMBOL] <= cnt[S_OTHER_SYMBOL] + 1'b1;
            if (ev_rej)          cnt[S_REJECTED]     <= cnt[S_REJECTED] + 1'b1;
            if (ev_full)         cnt[S_TABLE_FULL]   <= cnt[S_TABLE_FULL] + 1'b1;
            if (ev_unk)          cnt[S_UNKNOWN_REF]  <= cnt[S_UNKNOWN_REF] + 1'b1;
            if (ev_eos)          cnt[S_EOS]          <= cnt[S_EOS] + 1'b1;
            if (ev_gap)          gap_wait <= 1'b1;
            if (ev_applied)      gap_wait <= 1'b0;

            // latency: the timed update's stamp
            if (wire_cnt != '0) wire_cnt <= wire_cnt - 1'b1;
            if (lat_busy) begin
                lat_to <= lat_to + 1'b1;
                if (tx_ts_v) begin
                    lat_busy <= 1'b0;
                    cnt[S_LAT_N]   <= cnt[S_LAT_N] + 1'b1;
                    cnt[S_LAT_SUM] <= cnt[S_LAT_SUM] + lat_d;
                    if (lat_d < cnt[S_LAT_MIN]) cnt[S_LAT_MIN] <= lat_d;
                    if (lat_d > cnt[S_LAT_MAX]) cnt[S_LAT_MAX] <= lat_d;
                    cnt[S_HIST0 + 32'(hbin)] <= cnt[S_HIST0 + 32'(hbin)] + 1'b1;
                    // the rest of the frame after its first byte: (42 header + payload, at least
                    // 60) + 4 FCS bytes, then the 12-byte gap, 4 clocks a byte
                    wire_cnt <= 13'((((32'(p_len) + 32'd42 < 32'd60) ? 32'd60 : 32'(p_len) + 32'd42) + 32'd16) << 2);
                end else if (lat_to == '1)
                    lat_busy <= 1'b0;           // the update never went out (it can't, normally)
            end

            // the end of a datagram
            if (go) begin
                case (eop_kind)
                    2'd0: begin
                        dirty <= 1'b1; d_ts <= eop_ts; d_len <= eop_len;
                        if (eop_req) begin
                            pend_req <= 1'b1;
                            r_sess <= req_sess; r_seq <= req_seq; r_cnt <= req_cnt;
                            r_ip <= req_ip; r_port <= req_port;
                        end
                    end
                    2'd1: begin                 // 'C': md_rx commits the configuration now
                        clear <= 1'b1;
                        // everything starts over; an update already on its way finishes (with
                        // its own snapshot), and pub_seq restarts after it
                        last <= '0; gap_wait <= 1'b0; dirty <= 1'b0; pend_req <= 1'b0;
                        if (tst == T_PUB) seq_rst <= 1'b1;
                        else              pub_seq <= '0;
                        bid_px <= '0; ask_px <= '0;
                        cnt <= '0; cnt[S_LAT_MIN] <= '1;
                        pend_rep <= 1'b1; q_q <= 1'b0; q_ip <= eop_ip; q_port <= eop_port;
                    end
                    default: begin
                        pend_rep <= 1'b1; q_q <= 1'b1; q_ip <= eop_ip; q_port <= eop_port;
                    end
                endcase
            end

            // a control reply
            if (start_rep) begin
                k <= '0; pend_rep <= 1'b0; p_q <= q_q; rp_ip <= q_ip; rp_port <= q_port;
                tst <= T_REP;
            end

            // an update: snapshot the tops that changed
            if (start_pub || start) begin
                k <= '0; in_ent <= 1'b0;
                p_req <= pend_req; pend_req <= 1'b0;
                if (start_pub) begin
                    dirty <= 1'b0;
                    snap <= cur; snap_loc <= locate; snap_base <= base;
                    last <= cur;
                    rem  <= chg;
                    ce   <= lowest(chg);
                    p_n  <= popc(chg);
                    p_fseq <= expected; p_ts <= d_ts;
                    if (chg != '0) begin
                        tst <= T_PUB;
                        cnt[S_PUBS] <= cnt[S_PUBS] + 1'b1;
                        for (int s = 0; s < NSYM; s++)
                            if (chg[s]) begin
                                bid_px[s] <= px(cur[s].bv, cur[s].bi, base[s]);
                                ask_px[s] <= px(cur[s].av, cur[s].ai, base[s]);
                            end
                        p_len <= 8'd18 + 8'd19 * popc(chg);
                        lat_busy <= 1'b1; lat_to <= '0; lat_rx <= d_ts;
                        // the incoming frame's time on the wire after its SFD:
                        // (42 header + payload, at least 60) + 4 FCS bytes, 4 clocks each
                        lat_ext <= 32'(((32'(d_len) + 32'd42 < 32'd60) ? 32'd60 :
                                        32'(d_len) + 32'd42) + 32'd4) << 2;
                    end else if (pend_req)
                        tst <= T_REQ;
                end else
                    tst <= T_REQ;               // only a re-request is waiting
            end

            // the output stream
            if (beat) begin
                k <= k + 1'b1;
                case (tst)
                    T_PUB: begin
                        if (!in_ent) begin
                            if (k == 8'd17) begin in_ent <= 1'b1; k <= '0; end
                        end else begin
                            if (k == 8'd0) begin
                                e_bpx <= px(snap[ce].bv, snap[ce].bi, snap_base[ce]);
                                e_apx <= px(snap[ce].av, snap[ce].ai, snap_base[ce]);
                            end
                            if (k == 8'd18) begin
                                k <= '0;
                                rem <= rem_n;
                                ce <= lowest(rem_n);
                                if (rem_n == '0) begin
                                    pub_seq <= seq_rst ? '0 : pub_seq + 1'b1;
                                    seq_rst <= 1'b0;
                                    tst <= p_req ? T_REQ : T_IDLE;
                                end
                            end
                        end
                    end
                    T_REQ: if (k == 8'd19) tst <= T_IDLE;
                    T_REP: if (s_tlast) tst <= T_IDLE;
                    default: ;
                endcase
            end
        end
    end
    /* verilator lint_off UNUSEDSIGNAL */
    logic unused2;
    assign unused2 = ^now ^ ^ko3[7:4];
    /* verilator lint_on UNUSEDSIGNAL */
endmodule
