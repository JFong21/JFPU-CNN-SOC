// The song recognizer's network side on netstack's UDP app interface (songid/README.md "Protocol").
// Every datagram goes to port 29000 and starts with a command byte and a 16-bit sequence number
// (big-endian) that the answer repeats:
//   'A' seq samples...        int16 big-endian samples of the current clip -> 'K' seq 0 once taken
//   'E' seq                   end of the clip -> 'R' (the result) when it is decided
//   'S' seq                   end of the clip without a result (start afresh) -> 'K' seq 0
//   'W' seq region addr(24) data...   write library memory -> 'K' seq 0
//         region 0: bucket ends, 3 bytes each (addr < 16384); 1: entries, 3 bytes each (< 65536);
//         2: title codes, 1 byte each (song x 16 + i < 512); 3: configuration, 2 bytes each (< 7:
//         thr, minv, margin, dfloor, dshift, nsongs, win)
//   'Q' seq                   -> 'T' seq and 16 counters (32 bits, big-endian)
// A datagram of the wrong length, an unknown command or a write out of range does nothing and is
// answered 'K' seq 1 (and counted bad); 'A', 'E' and 'S' while the microphone is the source are
// answered 'K' seq 2. Samples go into the engine's ring as they arrive; while it is full, m_tready
// stays low (the stack holds the rest). 'E' and 'S' wait at their first byte while a cut is still
// being worked off (or is going out this clock: formal found an 'S' right behind an 'E' getting
// through while the engine hadn't yet dropped cut_rdy).
// Result: 'R' seq flags(bit 0 match, 1 microphone) s1 c1 s2 c2 off(16, frames) secs(16)
// frames(16) peaks(16) pairs(16) hits(32) votes(32) cycles(32) = 30 bytes.
// Answers wait until no received frame waits in the stack and the last answer is off the wire;
// one waits at a time (a newer one replaces it, counted dropped).
module si_udp import si_pkg::*; #(
    parameter logic [15:0] PORT = 16'd29000
)(
    input  logic                  clk,
    input  logic                  rst_n,
    input  logic                  m_tvalid,
    output logic                  m_tready,
    input  logic [7:0]            m_tdata,
    input  logic                  m_tlast,
    input  net_pkg::udp_rx_meta_t m_tuser,
    input  logic                  rx_pend,
    output logic                  s_tvalid,
    input  logic                  s_tready,
    output logic [7:0]            s_tdata,
    output logic                  s_tlast,
    output net_pkg::udp_tx_meta_t s_tuser,
    input  logic                  mic,          // the microphone is the source
    // to the engine
    output logic                  in_v,
    output logic signed [15:0]    in_x,
    input  logic                  in_rdy,
    output logic                  cut_v,
    output logic                  cut_rep,
    output logic [15:0]           cut_seq,
    input  logic                  cut_rdy,
    output logic                  lw_we,
    output logic [1:0]            lw_region,
    output logic [15:0]           lw_addr,
    output logic [22:0]           lw_data,
    output cfg_t                  cfg,
    // results
    input  logic                  res_v,
    input  logic                  res_rep,
    input  logic [15:0]           res_seq,
    input  res_t                  res,
    // counters
    input  logic [31:0]           stv [16],
    output logic [31:0]           n_dgram,
    output logic [31:0]           n_bad,
    output logic [31:0]           n_samp,
    output logic [31:0]           n_rep,
    output logic [31:0]           n_drop,
    output logic [31:0]           n_lw
);
    typedef enum logic [2:0] {R_FIRST, R_HDR, R_DATA, R_SKIP} rst_t;
    rst_t        rs;
    logic [7:0]  cmd;
    logic [2:0]  hi;                     // header byte index (1 .. 6)
    logic [7:0]  hb [1:6];
    logic        bad, quiet, mine;       // bad: answer 1 at the end; quiet: answer 2; mine: to PORT
    logic [10:0] len;
    logic [31:0] rip, eip;
    logic [15:0] rport, eport;
    logic        ph;                     // 'A': high byte held
    logic [7:0]  hbyte;
    logic [1:0]  ub;                     // 'W': bytes of the unit so far
    logic [23:0] acc;
    logic [1:0]  wreg;
    logic [16:0] waddr;

    wire is_port = m_tuser.dport == PORT;
    wire cutcmd  = m_tdata == "E" || m_tdata == "S";
    logic bad0;                          // what the first byte and the length say
    always_comb begin
        case (m_tdata)
            "A":      bad0 = m_tuser.len < 11'd3 || !m_tuser.len[0];
            "E", "S": bad0 = m_tuser.len != 11'd3;
            "W":      bad0 = m_tuser.len < 11'd7;
            "Q":      bad0 = m_tuser.len != 11'd3;
            default:  bad0 = 1'b1;
        endcase
    end
    assign m_tready = (rs == R_FIRST) ? !(is_port && cutcmd && !mic && (!cut_rdy || cut_v)) :
                      (rs == R_DATA && cmd == "A" && ph) ? in_rdy : 1'b1;
    assign in_v = m_tvalid && m_tready && rs == R_DATA && cmd == "A" && ph;
    assign in_x = {hbyte, m_tdata};

    // 'W' checks at the last header byte (the 7th): data bytes n = len - 7
    wire [10:0] nd   = len - 11'd7;
    wire [10:0] n3   = 11'((22'(nd) * 22'd683) >> 11);        // n / 3 (exact below 2048)
    wire        m3   = nd == n3 + n3 + n3;
    wire [23:0] wa24 = {hb[4], hb[5], m_tdata};
    logic       w_ok;
    always_comb begin
        case (hb[3][1:0])
            2'd0:    w_ok = m3 && 25'(wa24) + 25'(n3) <= 25'(1 << SI_HB);
            2'd1:    w_ok = m3 && 25'(wa24) + 25'(n3) <= 25'(SI_MAXE);
            2'd2:    w_ok = 25'(wa24) + 25'(nd) <= 25'd512;
            default: w_ok = !nd[0] && 25'(wa24) + 25'(nd >> 1) <= 25'd7;
        endcase
        if (hb[3][7:2] != '0) w_ok = 1'b0;
    end

    // answers
    logic        rq_v, rq_take;
    logic [1:0]  rq_kind, a_kind;        // 0 'K', 1 'R', 2 'T'
    logic [31:0] rq_ip;
    logic [15:0] rq_port, rq_seq, a_seq;
    logic [7:0]  rq_st, a_st;
    res_t        a_res;
    logic [31:0] a_stv [16];


    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rs <= R_FIRST; cmd <= '0; hi <= '0; bad <= 1'b0; quiet <= 1'b0; mine <= 1'b0; len <= '0; rip <= '0; rport <= '0;
            eip <= '0; eport <= '0; ph <= 1'b0; hbyte <= '0; ub <= '0; acc <= '0; wreg <= '0; waddr <= '0;
            for (int i = 1; i <= 6; i++) hb[i] <= '0;
            cut_v <= 1'b0; cut_rep <= 1'b0; cut_seq <= '0; lw_we <= 1'b0; lw_region <= '0; lw_addr <= '0; lw_data <= '0;
            cfg <= CFG_DEF; rq_v <= 1'b0; rq_kind <= '0; rq_ip <= '0; rq_port <= '0; rq_seq <= '0; rq_st <= '0;
            n_dgram <= '0; n_bad <= '0; n_samp <= '0; n_drop <= '0; n_lw <= '0;
        end else begin
            // an answer to queue (a result in the same clock wins), its kind, status and number
            automatic logic        k_new = 1'b0;
            automatic logic [1:0]  k_kind = 2'd0;
            automatic logic [7:0]  k_st = 8'd0;
            automatic logic [15:0] sq = {hb[1], hb[2]};
            cut_v <= 1'b0; lw_we <= 1'b0;
            if (in_v) n_samp <= n_samp + 1'b1;
            if (m_tvalid && m_tready) begin
                case (rs)
                    R_FIRST: begin
                        cmd <= m_tdata; len <= m_tuser.len; rip <= m_tuser.sip; rport <= m_tuser.sport;
                        hi <= 3'd1; ph <= 1'b0; ub <= '0; hb[1] <= '0; hb[2] <= '0;
                        bad <= bad0; quiet <= mic && (m_tdata == "A" || cutcmd); mine <= is_port;
                        rs <= is_port ? R_HDR : R_SKIP;
                    end
                    R_HDR: begin
                        hb[hi] <= m_tdata;
                        hi <= hi + 1'b1;
                        if (cmd == "W" && !bad) begin
                            if (hi == 3'd6) begin
                                if (!w_ok) begin bad <= 1'b1; rs <= R_SKIP; end
                                else begin
                                    rs <= R_DATA; wreg <= hb[3][1:0]; waddr <= 17'(wa24); acc <= '0; ub <= '0;
                                end
                            end
                        end else if (hi == 3'd2) rs <= (cmd == "A" && !bad && !quiet) ? R_DATA : R_SKIP;
                    end
                    R_DATA: begin
                        if (cmd == "A") begin
                            ph <= !ph; hbyte <= m_tdata;
                        end else begin              // 'W'
                            automatic logic [23:0] a = {acc[15:0], m_tdata};
                            automatic logic        full = (wreg == 2'd2) ? 1'b1 : (wreg == 2'd3) ? ub == 2'd1 : ub == 2'd2;
                            acc <= a;
                            ub  <= full ? 2'd0 : ub + 1'b1;
                            if (full) begin
                                waddr <= waddr + 1'b1;
                                n_lw <= n_lw + 1'b1;
                                if (wreg == 2'd3) begin
                                    case (waddr[2:0])
                                        3'd0: cfg.thr <= a[8:0];
                                        3'd1: cfg.minv <= a[7:0];
                                        3'd2: cfg.margin <= a[7:0];
                                        3'd3: cfg.dfloor <= a[8:0];
                                        3'd4: cfg.dshift <= a[2:0];
                                        3'd5: cfg.nsongs <= a[5:0];
                                        default: cfg.win <= a[12:0];
                                    endcase
                                end else begin
                                    lw_we <= 1'b1; lw_region <= wreg; lw_addr <= waddr[15:0]; lw_data <= a[22:0];
                                end
                            end
                        end
                    end
                    default: ;
                endcase
                if (m_tlast) begin
                    // the datagram's end (still R_FIRST: a one-byte datagram)
                    automatic logic        mine_n = (rs == R_FIRST) ? is_port : mine;
                    automatic logic        b = (rs == R_FIRST) ? bad0 : bad;
                    automatic logic [7:0]  c = (rs == R_FIRST) ? m_tdata : cmd;
                    if (rs == R_HDR && cmd == "W" && hi == 3'd6 && !w_ok) b = 1'b1;
                    sq = (rs == R_FIRST) ? 16'd0 : (rs == R_HDR && hi == 3'd2) ? {hb[1], m_tdata} : {hb[1], hb[2]};
                    rs <= R_FIRST;
                    if (mine_n) begin
                        if (b) begin
                            n_bad <= n_bad + 1'b1; k_new = 1'b1; k_st = 8'd1;
                        end else if (quiet) begin
                            n_dgram <= n_dgram + 1'b1; k_new = 1'b1; k_st = 8'd2;
                        end else begin
                            n_dgram <= n_dgram + 1'b1;
                            case (c)
                                "E": begin cut_v <= 1'b1; cut_rep <= 1'b1; cut_seq <= sq; eip <= rip; eport <= rport; end
                                "S": begin cut_v <= 1'b1; cut_rep <= 1'b0; cut_seq <= sq; k_new = 1'b1; end
                                "Q": begin k_new = 1'b1; k_kind = 2'd2; end
                                default: k_new = 1'b1;
                            endcase
                        end
                    end
                end
            end
            // queue the answer
            if (rq_take) rq_v <= 1'b0;
            if (res_v && res_rep) begin
                if (rq_v && !rq_take) n_drop <= n_drop + 1'b1;
                if (k_new) n_drop <= n_drop + 1'b1;
                rq_v <= 1'b1; rq_kind <= 2'd1; rq_ip <= eip; rq_port <= eport; rq_seq <= res_seq; rq_st <= '0;
            end else if (k_new) begin
                if (rq_v && !rq_take) n_drop <= n_drop + 1'b1;
                rq_v <= 1'b1; rq_kind <= k_kind; rq_ip <= rip; rq_port <= rport; rq_st <= k_st;
                rq_seq <= sq;
            end
        end
    end

    // ---- transmit ---------------------------------------------------------------------------------
    typedef enum logic [1:0] {T_IDLE, T_SEND} tst_t;
    tst_t       tx_st;
    logic [6:0] bi, blast;
    logic [12:0] hold;
    wire        fire = s_tvalid && s_tready;
    assign rq_take = tx_st == T_IDLE && rq_v && !rx_pend && hold == '0;
    wire [6:0]  o = bi - 7'd3;
    wire [31:0] w = a_stv[4'(o >> 2)];
    always_comb begin
        s_tdata = 8'd0;
        case (bi)
            7'd0: s_tdata = (a_kind == 2'd0) ? "K" : (a_kind == 2'd1) ? "R" : "T";
            7'd1: s_tdata = a_seq[15:8];
            7'd2: s_tdata = a_seq[7:0];
            default: begin
                if (a_kind == 2'd0) s_tdata = a_st;
                else if (a_kind == 2'd2) s_tdata = w[8 * (3 - int'(o[1:0])) +: 8];
                else begin
                    case (bi)
                        7'd3:  s_tdata = {6'd0, a_res.mic, a_res.match};
                        7'd4:  s_tdata = 8'(a_res.s1);
                        7'd5:  s_tdata = a_res.c1;
                        7'd6:  s_tdata = 8'(a_res.s2);
                        7'd7:  s_tdata = a_res.c2;
                        7'd8:  s_tdata = 8'(a_res.off >> 8);
                        7'd9:  s_tdata = a_res.off[7:0];
                        7'd10: s_tdata = 8'(a_res.secs >> 8);
                        7'd11: s_tdata = a_res.secs[7:0];
                        7'd12: s_tdata = a_res.frames[15:8];
                        7'd13: s_tdata = a_res.frames[7:0];
                        7'd14: s_tdata = a_res.peaks[15:8];
                        7'd15: s_tdata = a_res.peaks[7:0];
                        7'd16: s_tdata = a_res.pairs[15:8];
                        7'd17: s_tdata = a_res.pairs[7:0];
                        7'd18: s_tdata = a_res.hits[31:24];
                        7'd19: s_tdata = a_res.hits[23:16];
                        7'd20: s_tdata = a_res.hits[15:8];
                        7'd21: s_tdata = a_res.hits[7:0];
                        7'd22: s_tdata = a_res.votes[31:24];
                        7'd23: s_tdata = a_res.votes[23:16];
                        7'd24: s_tdata = a_res.votes[15:8];
                        7'd25: s_tdata = a_res.votes[7:0];
                        7'd26: s_tdata = a_res.cycles[31:24];
                        7'd27: s_tdata = a_res.cycles[23:16];
                        7'd28: s_tdata = a_res.cycles[15:8];
                        default: s_tdata = a_res.cycles[7:0];
                    endcase
                end
            end
        endcase
    end
    assign s_tlast = bi == blast;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_st <= T_IDLE; s_tvalid <= 1'b0; s_tuser <= '0; bi <= '0; blast <= '0; hold <= '0; n_rep <= '0;
            a_kind <= '0; a_seq <= '0; a_st <= '0; a_res <= '0;
            for (int i = 0; i < 16; i++) a_stv[i] <= '0;
        end else begin
            case (tx_st)
                T_IDLE: if (rq_take) begin
                    a_kind <= rq_kind; a_seq <= rq_seq; a_st <= rq_st; a_res <= res;
                    for (int i = 0; i < 16; i++) a_stv[i] <= stv[i];
                    blast <= (rq_kind == 2'd0) ? 7'd3 : (rq_kind == 2'd1) ? 7'd29 : 7'd66;
                    bi <= '0; s_tvalid <= 1'b1; s_tuser <= '{rq_ip, rq_port, PORT}; tx_st <= T_SEND;
                    n_rep <= n_rep + 1'b1;
                end
                default: if (fire) begin
                    bi <= bi + 1'b1;
                    if (s_tlast) begin s_tvalid <= 1'b0; tx_st <= T_IDLE; end
                end
            endcase
            // wire time of the answer that just went: (payload + 66) bytes, 4 clocks a byte
            if (fire && s_tlast) hold <= 13'((7'd1 + blast + 7'd66) * 4);
            else if (hold != '0) hold <= hold - 1'b1;
        end
    end
endmodule
