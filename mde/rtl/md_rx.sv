// The feed parser: takes the UDP datagrams the netstack delivers (AXI-Stream bytes, one a clock),
// reads MoldUDP64 packets on FEED_PORT, decides which messages to apply from their sequence
// numbers, decodes the ITCH book messages for md_book, and reads control datagrams on CTRL_PORT.
//
// Bytes are taken as they come; the parser only holds the stream (m_tready low) for a clock at
// the end of the header and of each message, and while the book is still busy with the message
// before. At the end of each datagram that needs an answer it raises eop_v with what to do
// (publish tops, send a re-request, reply to a control datagram) and waits for eop_rdy before
// taking the next datagram's first byte. That order, and the engine accepting eop only when its
// output is free, are what keep it from deadlocking against the stack (see md_engine).
//
// Sequence numbers (MoldUDP64): after a 'C', the next packet's session is adopted and message 1
// is expected. Message i of a packet is number seq+i: below `expected` it is a duplicate and is
// skipped, equal to it it is applied. A packet whose seq is above `expected` is a gap: dropped,
// and a re-request asked for (at most one per value of `expected`, or once REQ_WAIT clocks have
// passed since the last one). Messages are numbered and applied in order, so a packet that
// starts at or below `expected` never has a gap inside it.
module md_rx #(
    parameter int NSYM     = 8,
    parameter int REQ_WAIT = 250_000,          // clocks before the same request may go again (5 ms)
    localparam int SB = NSYM > 1 ? $clog2(NSYM) : 1
)(
    input  logic                    clk,
    input  logic                    rst_n,
    // from the stack
    input  logic                    m_tvalid,
    output logic                    m_tready,
    input  logic [7:0]              m_tdata,
    input  logic                    m_tlast,
    input  net_pkg::udp_rx_meta_t   m_tuser,
    input  logic [31:0]             m_tts,       // the frame's arrival (low 32 bits of ts_now)
    // one message to the book
    output logic                    msg_v,
    input  logic                    msg_rdy,
    output md_pkg::op_t             op,
    output logic [SB-1:0]           slot,
    output logic                    side_ok,
    output logic                    side,
    output logic [63:0]             ref_no,
    output logic [63:0]             nref,
    output logic [31:0]             shares,
    output logic [31:0]             price,
    // the configuration ('C')
    output logic [NSYM-1:0][15:0]   locate,
    output logic [NSYM-1:0][31:0]   base,
    output logic [31:0]             pub_ip,
    output logic [15:0]             pub_port,
    output logic [31:0]             req_ip,
    output logic [15:0]             req_port,
    // the end of a datagram that needs an answer
    output logic                    eop_v,
    input  logic                    eop_rdy,
    output logic [1:0]              eop_kind,    // 0 feed (publish), 1 'C', 2 'Q'
    output logic                    eop_req,     // feed: send a re-request too
    output logic [79:0]             req_sess,
    output logic [63:0]             req_seq,
    output logic [15:0]             req_cnt,
    output logic [31:0]             eop_ts,      // feed: when the datagram's frame arrived
    output logic [10:0]             eop_len,     // feed: its UDP payload bytes
    output logic [31:0]             eop_ip,      // control: the sender
    output logic [15:0]             eop_port,
    // events for the counters (pulses), and the expected sequence number
    output logic                    ev_pkt, ev_applied, ev_dup, ev_gap, ev_req, ev_bad_session,
    output logic                    ev_malformed, ev_other_type, ev_other_symbol, ev_eos,
    output logic [63:0]             expected,
    output logic                    boundary     // between datagrams (or at one's end): nothing half done
);
    import md_pkg::*;

    typedef enum logic [3:0] {
        IDLE, HDR, HDEC, MLEN0, MLEN1, BODY, MDONE, MHAND, SKIP, CTRL, EOP
    } st_t;
    st_t st;

    logic         take;
    assign take = m_tvalid && m_tready;
    assign m_tready = st == IDLE || st == HDR || st == MLEN0 || st == MLEN1 || st == BODY ||
                      st == SKIP || st == CTRL;

    logic [10:0]  bc;                    // byte count in the header / message / control datagram
    logic [79:0]  sess, session;
    logic         sess_known;
    logic [63:0]  seq, mseq;             // the packet's first number, the current message's
    logic [15:0]  cnt, mi;               // messages in the packet (0 heartbeat), current index
    logic [15:0]  mlen;
    logic         last_seen;             // the byte that ended the message carried tlast
    logic         skip_eop;              // SKIP ends in EOP (else straight back to IDLE)
    logic [7:0]   cap [CAP];             // the message's first CAP bytes
    logic [7:0]   cbuf [CFG_LEN];        // a control datagram's first bytes
    logic [63:0]  mark;                  // `expected` when the last request went out
    logic         mark_v;
    logic [31:0]  tmr;                   // clocks since the last request (stops at REQ_WAIT)
    logic         eop_cfg_ok;

    // ---- the message in cap, decoded ---------------------------------------------------------
    function automatic logic [31:0] be32(input int o);
        return {cap[o], cap[o+1], cap[o+2], cap[o+3]};
    endfunction
    function automatic logic [63:0] be64(input int o);
        return {be32(o), be32(o + 4)};
    endfunction
    logic [7:0]  mt;
    logic        is_book;
    logic [15:0] need;
    always_comb begin
        mt = cap[0];
        is_book = 1'b1;
        op = OP_ADD;
        need = 16'd36;
        case (mt)
            "A": begin op = OP_ADD;  need = 16'd36; end
            "F": begin op = OP_ADD;  need = 16'd40; end
            "E": begin op = OP_RED;  need = 16'd31; end
            "C": begin op = OP_RED;  need = 16'd36; end
            "X": begin op = OP_RED;  need = 16'd23; end
            "D": begin op = OP_DEL;  need = 16'd19; end
            "U": begin op = OP_REPL; need = 16'd35; end
            default: is_book = 1'b0;
        endcase
    end
    logic [15:0] m_loc;
    logic        s_hit;
    assign m_loc   = {cap[1], cap[2]};
    assign ref_no  = be64(11);
    assign nref    = be64(19);
    assign side_ok = cap[19] == "B" || cap[19] == "S";
    assign side    = cap[19] == "S";
    assign shares  = op == OP_ADD ? be32(20) : op == OP_REPL ? be32(27) : be32(19);
    assign price   = op == OP_ADD ? be32(32) : be32(31);
    always_comb begin
        s_hit = 1'b0; slot = '0;
        for (int i = NSYM - 1; i >= 0; i--)
            if (locate[i] != 16'd0 && locate[i] == m_loc) begin s_hit = 1'b1; slot = SB'(i); end
    end
    assign msg_v = st == MHAND;

    // after a message: the next one, or the datagram's end
    logic        nx_last;                // that was the packet's last message
    assign nx_last = mi + 16'd1 == cnt;

    // the request decision at the header
    logic        gap, req_ok;
    logic [15:0] n_msgs;                 // messages the packet carries (0 for end of session)
    logic [63:0] gap_end, gap_n;
    assign n_msgs  = cnt == 16'hFFFF ? 16'd0 : cnt;
    assign gap     = seq > expected;
    assign gap_end = seq + {48'd0, n_msgs};
    assign gap_n   = gap_end - expected;
    assign req_ok  = req_ip != 32'd0 && (!mark_v || mark != expected || tmr >= 32'(REQ_WAIT));

    assign eop_v = st == EOP;
    assign boundary = st == IDLE || st == EOP;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= IDLE; bc <= '0; sess <= '0; session <= '0; sess_known <= 1'b0;
            seq <= '0; mseq <= '0; cnt <= '0; mi <= '0; mlen <= '0; last_seen <= 1'b0;
            skip_eop <= 1'b0; mark <= '0; mark_v <= 1'b0; tmr <= '0; expected <= 64'd1;
            locate <= '0; base <= '0; pub_ip <= PUB_GROUP; pub_port <= PUB_PORT;
            req_ip <= '0; req_port <= '0;
            eop_kind <= '0; eop_req <= 1'b0; req_sess <= '0; req_seq <= '0; req_cnt <= '0;
            eop_ts <= '0; eop_len <= '0; eop_ip <= '0; eop_port <= '0; eop_cfg_ok <= 1'b0;
            {ev_pkt, ev_applied, ev_dup, ev_gap, ev_req, ev_bad_session, ev_malformed,
             ev_other_type, ev_other_symbol, ev_eos} <= '0;
        end else begin
            {ev_pkt, ev_applied, ev_dup, ev_gap, ev_req, ev_bad_session, ev_malformed,
             ev_other_type, ev_other_symbol, ev_eos} <= '0;
            if (tmr < 32'(REQ_WAIT)) tmr <= tmr + 1'b1;
            case (st)
                IDLE: if (take) begin
                    eop_ts <= m_tts; eop_len <= m_tuser.len; eop_ip <= m_tuser.sip; eop_port <= m_tuser.sport;
                    eop_req <= 1'b0; eop_kind <= 2'd0;
                    bc <= 11'd1;
                    if (m_tuser.dport == FEED_PORT) begin
                        ev_pkt <= 1'b1;
                        sess <= {sess[71:0], m_tdata};
                        if (m_tlast) begin ev_malformed <= 1'b1; st <= IDLE; end
                        else st <= HDR;
                    end else if (m_tuser.dport == CTRL_PORT) begin
                        cbuf[0] <= m_tdata;
                        if (m_tlast) begin
                            eop_kind <= m_tdata == "Q" ? 2'd2 : 2'd1;
                            eop_cfg_ok <= 1'b0;
                            st <= m_tdata == "Q" ? EOP : IDLE;
                        end else st <= CTRL;
                    end else begin
                        skip_eop <= 1'b0;
                        st <= m_tlast ? IDLE : SKIP;
                    end
                end
                HDR: if (take) begin
                    bc <= bc + 1'b1;
                    if (bc < 11'd10)      sess <= {sess[71:0], m_tdata};
                    else if (bc < 11'd18) seq  <= {seq[55:0], m_tdata};
                    else                  cnt  <= {cnt[7:0], m_tdata};
                    last_seen <= m_tlast;
                    if (bc == 11'd19) st <= HDEC;
                    else if (m_tlast) begin ev_malformed <= 1'b1; st <= IDLE; end
                end
                HDEC: begin
                    mseq <= seq; mi <= '0;
                    if (sess_known && sess != session) begin
                        ev_bad_session <= 1'b1;
                        skip_eop <= 1'b0;
                        st <= last_seen ? IDLE : SKIP;
                    end else begin
                        session <= sess; sess_known <= 1'b1;
                        if (cnt == 16'hFFFF) ev_eos <= 1'b1;
                        if (gap) begin
                            ev_gap <= 1'b1;
                            if (req_ok) begin
                                ev_req <= 1'b1;
                                eop_req <= 1'b1;
                                req_sess <= sess; req_seq <= expected;
                                req_cnt <= gap_n > 64'hFFFF ? 16'hFFFF : gap_n[15:0];
                                mark <= expected; mark_v <= 1'b1; tmr <= '0;
                            end
                            skip_eop <= 1'b1;
                            st <= last_seen ? EOP : SKIP;
                        end else if (cnt == 16'd0 || cnt == 16'hFFFF) begin
                            skip_eop <= 1'b1;
                            st <= last_seen ? EOP : SKIP;
                        end else if (last_seen) begin
                            ev_malformed <= 1'b1;
                            st <= EOP;
                        end else
                            st <= MLEN0;
                    end
                end
                MLEN0: if (take) begin
                    mlen[15:8] <= m_tdata;
                    if (m_tlast) begin ev_malformed <= 1'b1; st <= EOP; end
                    else st <= MLEN1;
                end
                MLEN1: if (take) begin
                    mlen[7:0] <= m_tdata;
                    bc <= '0;
                    last_seen <= m_tlast;
                    if ({mlen[15:8], m_tdata} == 16'd0) st <= MDONE;
                    else if (m_tlast) begin ev_malformed <= 1'b1; st <= EOP; end
                    else st <= BODY;
                end
                BODY: if (take) begin
                    if (bc < 11'(CAP)) cap[bc[5:0]] <= m_tdata;
                    bc <= bc + 1'b1;
                    last_seen <= m_tlast;
                    if (16'(bc) == mlen - 16'd1) st <= MDONE;
                    else if (m_tlast) begin ev_malformed <= 1'b1; st <= EOP; end
                end
                MDONE, MHAND: begin
                    logic next;
                    next = 1'b1;
                    if (st == MHAND) next = msg_rdy;
                    else if (mseq < expected) ev_dup <= 1'b1;
                    else begin
                        expected <= expected + 1'b1;
                        ev_applied <= 1'b1;
                        if (mlen == 16'd0)          ev_malformed <= 1'b1;
                        else if (!is_book)          ev_other_type <= 1'b1;
                        else if (mlen < need)       ev_malformed <= 1'b1;
                        else if (op == OP_ADD && !s_hit) ev_other_symbol <= 1'b1;
                        else begin next = 1'b0; st <= MHAND; end
                    end
                    if (next) begin
                        mi <= mi + 1'b1; mseq <= mseq + 1'b1;
                        if (nx_last) begin skip_eop <= 1'b1; st <= last_seen ? EOP : SKIP; end
                        else if (last_seen) begin ev_malformed <= 1'b1; st <= EOP; end
                        else st <= MLEN0;
                    end
                end
                SKIP: if (take && m_tlast) st <= skip_eop ? EOP : IDLE;
                CTRL: if (take) begin
                    if (bc < 11'(CFG_LEN)) cbuf[bc[5:0]] <= m_tdata;
                    bc <= bc + 1'b1;
                    if (m_tlast) begin
                        eop_kind   <= cbuf[0] == "Q" ? 2'd2 : 2'd1;
                        eop_cfg_ok <= bc + 11'd1 >= 11'(CFG_LEN);
                        st <= (cbuf[0] == "Q" || (cbuf[0] == "C" && bc + 11'd1 >= 11'(CFG_LEN))) ? EOP : IDLE;
                    end
                end
                EOP: if (eop_rdy) begin
                    st <= IDLE;
                    if (eop_kind == 2'd1) begin
                        // commit the configuration; the engine clears the books and counters
                        pub_ip   <= {cbuf[1], cbuf[2], cbuf[3], cbuf[4]};
                        pub_port <= {cbuf[5], cbuf[6]};
                        req_ip   <= {cbuf[7], cbuf[8], cbuf[9], cbuf[10]};
                        req_port <= {cbuf[11], cbuf[12]};
                        for (int i = 0; i < NSYM; i++) begin
                            locate[i] <= {cbuf[13 + 6*i], cbuf[14 + 6*i]};
                            base[i]   <= {cbuf[15 + 6*i], cbuf[16 + 6*i], cbuf[17 + 6*i], cbuf[18 + 6*i]};
                        end
                        sess_known <= 1'b0; expected <= 64'd1; mark_v <= 1'b0;
                    end
                end
                default: st <= IDLE;
            endcase
        end
    end
    /* verilator lint_off UNUSEDSIGNAL */
    logic unused;
    assign unused = eop_cfg_ok;
    /* verilator lint_on UNUSEDSIGNAL */
endmodule
