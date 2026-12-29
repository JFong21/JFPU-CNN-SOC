// The gzip service on netstack's UDP stream: a PC sends a file in numbered datagrams and gets the
// .gz file back in the replies. Stop-and-wait, driven by the PC; the board never sends on its
// own, so a lost datagram either way is fixed by the PC sending the same request again.
//
// Requests (UDP to PORT), replies (from PORT to the request's source):
//   'Z' 'S' sid(2)                       start job sid: the compressor starts afresh
//   'z' 'S' sid(2) 1                     (a start for the job already running only answers;
//                                        once a job is done, its id starts a new job)
//   'Z' 'D' sid(2) seq(2) flags [data]   the next piece of the file; flags bit 0: the last one
//   'z' 'D' sid(2) seq(2) status [gz]    status bit 0 accepted (else full: send it again later),
//                                        bit 1 done (these are the last .gz bytes), bit 2 the
//                                        request's piece was taken (it had data or the last
//                                        flag: not a poll); then up to MAXOUT bytes of the .gz
//                                        file (none with "full")
// All numbers big endian. The first 'D' of a job has seq 0, each next one seq + 1; after the
// last piece the PC keeps sending empty 'D's (polls), new seq each, until a reply says done.
//
// A request with seq = the next one expected means the PC has the reply to the one before: the
// bytes that reply carried are released from the output ring, then the data goes to the input
// FIFO (if there's room for all of it; else the reply says "full" and nothing changes) and the
// reply carries the next .gz bytes. A "full" reply carries none (a lost one must cost nothing):
// the PC then sends an empty piece (a poll, always taken), whose reply drains the output ring,
// and tries the data again with the next seq. A request with seq = the one before is a resend (its reply
// was lost): the same reply again, the same bytes, nothing else changes. Anything else is
// ignored.
//
// A poll and a piece can share a seq (the piece got "full", the PC then polls with that seq).
// If the piece was sent again and that resend was taken (its "full" reply came late), the poll
// is a resend of the piece and gets the piece's reply: status bit 2 tells the PC that the piece
// went in, so it moves on to the next piece instead of sending this one twice.
module dfl_udp #(
    parameter int PORT     = 5005,
    parameter int MAXOUT   = 1400,       // .gz bytes a reply (7 + MAXOUT <= 1472)
    parameter int IN_DEPTH = 4096,       // input FIFO (>= the largest piece + 1)
    parameter int RING     = 8192,       // output ring (>= MAXOUT)
    parameter int WB       = 15,
    parameter int HB       = 15,
    parameter int MAXCHAIN = 16,
    parameter int NICE     = 258,
    parameter int SYMMAX   = 8192,
    parameter int RAWLIM   = 16384
)(
    input  logic                  clk,
    input  logic                  rst_n,
    // from the stack
    input  logic                  m_tvalid,
    output logic                  m_tready,
    input  logic [7:0]            m_tdata,
    input  logic                  m_tlast,
    input  net_pkg::udp_rx_meta_t m_tuser,
    // to the stack
    output logic                  s_tvalid,
    input  logic                  s_tready,
    output logic [7:0]            s_tdata,
    output logic                  s_tlast,
    output net_pkg::udp_tx_meta_t s_tuser,
    // status
    output logic                  job,           // a job started and not yet all sent
    output logic                  comp_busy,     // the compressor is working
    output logic [31:0]           bytes_in,      // this job's file bytes compressed so far
    output logic [31:0]           bytes_out,     // .gz bytes made so far
    output logic [15:0]           n_jobs,        // jobs finished (done sent)
    output logic [15:0]           n_req,         // requests answered
    output logic [15:0]           n_resend,      // resends answered
    output logic [15:0]           n_full,        // "full" replies
    output logic [15:0]           n_stored,
    output logic [15:0]           n_fixed,
    output logic [15:0]           n_dyn
);
    import net_pkg::*;
    localparam int IW = $clog2(IN_DEPTH);
    localparam int RW = $clog2(RING);

    // ---- the compressor and its FIFOs ----------------------------------------------------------
    logic       c_rst_n, c_start, c_busy, c_mvalid, c_mready, c_mlast;
    logic [7:0] c_mdata;
    logic       f_wr, f_valid, f_rd, f_clear;
    logic [8:0] f_din, f_dout;
    logic [IW:0] f_count;
    logic [31:0] n_cand;

    dfl_fifo #(.W (9), .DEPTH (IN_DEPTH)) u_in (.clk, .rst_n, .clear (f_clear), .wr (f_wr),
        .din (f_din), .full (), .rd (f_rd), .valid (f_valid), .dout (f_dout), .count (f_count));

    logic c_sready;
    assign f_rd = c_sready;
    dfl_gzip #(.WB (WB), .HB (HB), .MAXCHAIN (MAXCHAIN), .NICE (NICE), .SYMMAX (SYMMAX),
               .RAWLIM (RAWLIM)) u_gz (
        .clk, .rst_n (c_rst_n), .start (c_start), .busy (c_busy), .s_valid (f_valid),
        .s_ready (c_sready), .s_data (f_dout[7:0]), .s_eof (f_dout[8]), .m_valid (c_mvalid),
        .m_ready (c_mready), .m_data (c_mdata), .m_last (c_mlast), .n_in (bytes_in), .n_cand,
        .n_stored, .n_fixed, .n_dyn
    );
    assign comp_busy = c_busy;

    // output ring: head = written, tail = released (the PC has it)
    logic [RW:0]   head, tail, fin_head;
    logic          fin;              // the last .gz byte is in the ring, at fin_head - 1
    logic [RW-1:0] r_ra;
    logic [7:0]    r_q;
    assign c_mready = (head - tail) != (RW+1)'(RING) && c_rst_n;
    dfl_ram #(.W (8), .DEPTH (RING)) u_ring (.clk, .we (c_mvalid && c_mready),
        .waddr (head[RW-1:0]), .wdata (c_mdata), .raddr (r_ra), .rdata (r_q));

    // ---- request parsing ----------------------------------------------------------------------------
    typedef enum logic [2:0] {A_NONE, A_START, A_SDUP, A_NEW, A_FULL, A_DUP} act_t;
    typedef enum logic [1:0] {P_RX, P_EOF, P_PREP, P_TX} ph_t;
    ph_t         ph;
    act_t        act;
    logic [10:0] bi;                 // byte index in the datagram
    logic [7:0]  op;
    logic [15:0] r_sid, r_seq;
    logic        r_last;
    logic        r_took;             // the 'D' has data or the last flag (not a poll)
    logic        mine;               // this datagram is for PORT
    logic [31:0] r_ip;
    logic [15:0] r_port;

    // job state
    logic        have;               // a job id is set
    logic [15:0] sid, exp;
    logic [10:0] L;                  // bytes in the last accepted reply, not yet released
    logic [7:0]  last_st;            // its status
    logic        eof_in;             // the file's end is in the input FIFO

    // the decision for a 'D', on its flags byte (bi 6)
    logic [10:0] dlen;
    assign dlen = m_tuser.len - 11'd7;
    act_t        dec;
    always_comb begin
        dec = A_NONE;
        if (have && r_sid == sid) begin
            if (r_seq == exp)
                // an empty piece (a poll) is always taken: it needs no room, and it is how
                // the PC drains the output ring while the input is full
                dec = ((dlen == '0 && !m_tdata[0]) ||
                       (IW+1)'(IN_DEPTH) - f_count > (IW+1)'(dlen)) ? A_NEW : A_FULL;
            else if (r_seq == exp - 16'd1) dec = A_DUP;
        end
    end
    logic beat;
    assign beat     = m_tvalid && m_tready;
    assign m_tready = ph == P_RX;

    // FIFO writes: the data of an accepted piece, then (after its last beat) the end marker
    assign f_wr  = (ph == P_RX && beat && mine && act == A_NEW && bi >= 11'd7 && !eof_in) ||
                   (ph == P_EOF);
    assign f_din = ph == P_EOF ? 9'h100 : {1'b0, m_tdata};

    // ---- replies --------------------------------------------------------------------------------------
    logic [10:0] tb;                 // byte index in the reply
    logic [10:0] tl;                 // .gz bytes in this reply
    logic [7:0]  t_st;
    logic        fire;
    assign fire     = s_tvalid && s_tready;
    assign s_tvalid = ph == P_TX;
    logic [10:0] tb_n;
    assign tb_n = fire ? tb + 11'd1 : tb;
    assign r_ra = RW'(tail + (RW+1)'(tb_n < 11'd7 ? 11'd0 : tb_n - 11'd7));
    always_comb begin
        case (tb)
            11'd0: s_tdata = 8'h7A;                       // 'z'
            11'd1: s_tdata = op;
            11'd2: s_tdata = r_sid[15:8];
            11'd3: s_tdata = r_sid[7:0];
            11'd5: s_tdata = r_seq[7:0];
            11'd4: s_tdata = op == 8'h53 ? t_st : r_seq[15:8];
            11'd6: s_tdata = t_st;
            default: s_tdata = r_q;
        endcase
    end
    assign s_tlast = op == 8'h53 ? tb == 11'd4 : tb == 11'd6 + tl;
    assign s_tuser = '{dip: r_ip, dport: r_port, sport: 16'(PORT)};

    logic [RW:0] avail;
    assign avail = head - tail;
    logic [10:0] tl_new;
    assign tl_new = (avail > (RW+1)'(MAXOUT)) ? 11'(MAXOUT) : 11'(avail);
    logic        job_done;           // fin, and everything up to fin_head goes in this reply
    assign job_done = fin && (tail + (RW+1)'(tl_new) == fin_head);

    logic [1:0] rst_seq;             // compressor soft reset, then start
    assign c_start = rst_seq == 2'd1;
    assign f_clear = !c_rst_n;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ph <= P_RX; act <= A_NONE; bi <= '0; op <= '0; r_sid <= '0; r_seq <= '0;
            r_last <= 1'b0; r_took <= 1'b0; mine <= 1'b0; r_ip <= '0; r_port <= '0; have <= 1'b0; sid <= '0;
            exp <= '0; L <= '0; last_st <= '0; eof_in <= 1'b0; tb <= '0; tl <= '0; t_st <= '0;
            head <= '0; tail <= '0; fin_head <= '0; fin <= 1'b0; c_rst_n <= 1'b1; rst_seq <= '0;
            job <= 1'b0; bytes_out <= '0; n_jobs <= '0; n_req <= '0; n_resend <= '0;
            n_full <= '0;
        end else begin
            // the compressor's soft reset (one clock) and start
            c_rst_n <= 1'b1;
            if (rst_seq != '0) rst_seq <= rst_seq - 2'd1;
            if (c_mvalid && c_mready) begin
                head <= head + 1'b1;
                bytes_out <= bytes_out + 32'd1;
                if (c_mlast) begin fin <= 1'b1; fin_head <= head + 1'b1; end
            end
            case (ph)
                P_RX: if (beat) begin
                    bi <= m_tlast ? 11'd0 : bi + 11'd1;
                    if (bi == '0) begin
                        mine   <= m_tuser.dport == 16'(PORT) && m_tdata == 8'h5A && m_tuser.len >= 11'd4;
                        act    <= A_NONE;
                        r_ip   <= m_tuser.sip;
                        r_port <= m_tuser.sport;
                    end
                    case (bi)
                        11'd1: op <= m_tdata;
                        11'd2: r_sid[15:8] <= m_tdata;
                        11'd3: r_sid[7:0]  <= m_tdata;
                        11'd4: r_seq[15:8] <= m_tdata;
                        11'd5: r_seq[7:0]  <= m_tdata;
                        default: ;
                    endcase
                    if (bi == 11'd3 && mine && op == 8'h53)
                        act <= (have && {r_sid[15:8], m_tdata} == sid && job) ? A_SDUP : A_START;
                    if (bi == 11'd6 && mine && op == 8'h44) begin
                        act    <= dec;
                        r_last <= m_tdata[0];
                        r_took <= dlen != '0 || m_tdata[0];
                        // the PC has the reply to exp - 1: release its bytes
                        if (dec == A_NEW || dec == A_FULL) begin
                            tail <= tail + (RW+1)'(L);
                            L    <= '0;
                        end
                    end
                    if (m_tlast) begin
                        // what to answer (the decision may be this very beat's)
                        act_t a;
                        a = act;
                        if (bi == '0 || !mine) a = A_NONE;
                        else if (bi == 11'd3 && op == 8'h53)
                            a = (have && {r_sid[15:8], m_tdata} == sid && job) ? A_SDUP : A_START;
                        else if (bi == 11'd6 && op == 8'h44) a = dec;
                        else if (op == 8'h53 && bi != 11'd3) a = A_NONE;
                        else if (op == 8'h44 && bi < 11'd6) a = A_NONE;
                        act <= a;
                        tb  <= '0;
                        if (a == A_NEW && (bi == 11'd6 ? m_tdata[0] : r_last) && !eof_in) ph <= P_EOF;
                        else if (a != A_NONE) ph <= P_PREP;
                    end
                end
                P_EOF: begin
                    eof_in <= 1'b1;
                    ph <= P_PREP;
                end
                // settle the reply (act is final here) and the job state it implies
                P_PREP: begin
                    ph <= P_TX;
                    case (act)
                        A_START: begin
                            have <= 1'b1; sid <= r_sid; exp <= '0; L <= '0; last_st <= '0;
                            eof_in <= 1'b0; fin <= 1'b0; head <= '0; tail <= '0;
                            c_rst_n <= 1'b0; rst_seq <= 2'd2; job <= 1'b1;
                            tl <= '0; t_st <= 8'd1;
                        end
                        A_SDUP: begin tl <= '0; t_st <= 8'd1; end
                        A_NEW: begin
                            exp <= exp + 16'd1;
                            tl <= tl_new; L <= tl_new;
                            t_st    <= {5'd0, r_took, job_done, 1'b1};
                            last_st <= {5'd0, r_took, job_done, 1'b1};
                            if (job_done && job) begin job <= 1'b0; n_jobs <= n_jobs + 16'd1; end
                        end
                        A_FULL: begin
                            tl <= '0; t_st <= 8'd0; n_full <= n_full + 16'd1;
                        end
                        default: begin   // A_DUP
                            tl <= L; t_st <= last_st; n_resend <= n_resend + 16'd1;
                        end
                    endcase
                end
                P_TX: if (fire) begin
                    tb <= tb + 11'd1;
                    if (s_tlast) begin
                        ph <= P_RX;
                        n_req <= n_req + 16'd1;
                    end
                end
                default: ph <= P_RX;
            endcase
        end
    end
endmodule
