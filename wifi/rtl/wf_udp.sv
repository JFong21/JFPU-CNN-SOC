// The receiver's network side, on netstack's UDP app interface (net_stack m_* / s_*).
//
// Samples in: datagrams to port 28100 (wifi/README.md "Protocol"):
//     'W' 'I'  flags (16 bits, bit 0 = a new stream starts)  sequence number (32 bits)
//     then I, Q, I, Q ... (int8, 20 Msample/s baseband)
// all big-endian. They go into a 4096-sample FIFO in front of the receiver. A datagram is taken
// whole or not at all: if the FIFO hasn't room for all of it when it arrives it is dropped
// (counted), the way a radio's converter loses samples when nobody reads them. m_tready is
// always 1, so the stack is never held up (it can't send while it is handing us a datagram).
// The other way round, the stack hands us nothing while we offer it a datagram (s_tvalid up),
// so a datagram (or the next piece of a long frame) only starts when no received frame waits
// in the stack (rx_pend low); otherwise frames sent back to back would starve the samples and
// the stack's two receive slots would overflow. And because the stack builds a frame while the
// last one is still on the wire, then waits (serving nobody) until the wire is free, the next
// datagram also waits until the last one has nearly gone out (hold: 4 clocks a byte).
// A jump in the sequence number counts the datagrams lost on the way; a datagram older than the
// next one expected (reordered or duplicated on the way) is dropped whole and counted as late,
// since its samples no longer fit where they belong.
//
// Frames out: for each report of the receiver, datagrams to the address and port the samples
// came from, source port 28100: a 24-byte header and up to 1024 PSDU bytes each.
//     'W' 'R' status mbps length(16) offset(16) start(32) cfo(32) frame#(32) signal(24) flags
//     flags bit 0 = the frame's last datagram
// Control: a datagram to port 28101 starting with 'Q' is answered (to its sender) with 'W' 'S'
// and twelve 32-bit counters (see the stats list below).
module wf_udp import wf_pkg::*; #(
    parameter logic [15:0] PORT  = 16'd28100,
    parameter logic [15:0] CPORT = 16'd28101,
    parameter int          CHUNK = 1024
)(
    input  logic                  clk,
    input  logic                  rst_n,
    // net_stack app side
    input  logic                  m_tvalid,
    output logic                  m_tready,
    input  logic [7:0]            m_tdata,
    input  logic                  m_tlast,
    input  net_pkg::udp_rx_meta_t m_tuser,
    input  logic                  rx_pend,     // the stack holds received frames for us
    output logic                  s_tvalid,
    input  logic                  s_tready,
    output logic [7:0]            s_tdata,
    output logic                  s_tlast,
    output net_pkg::udp_tx_meta_t s_tuser,
    // the receiver
    output logic                  rx_valid,
    input  logic                  rx_ready,
    output logic signed [7:0]     rx_i,
    output logic signed [7:0]     rx_q,
    input  logic                  rep_valid,
    input  logic [1:0]            rep_status,
    input  logic [5:0]            rep_mbps,
    input  logic [11:0]           rep_len,
    input  logic [SW-1:0]         rep_npk,
    input  logic signed [23:0]    rep_cfo,
    input  logic [23:0]           rep_signal,
    output logic                  rep_take,
    output logic [11:0]           ob_raddr,
    input  logic [7:0]            ob_rdata,
    input  logic [31:0]           n_samples,
    input  logic [31:0]           n_det,
    input  logic [31:0]           n_false,
    // counters for the board's display
    output logic [31:0]           n_ok,
    output logic [31:0]           n_fcs,
    output logic [31:0]           n_sig,
    output logic [31:0]           n_drop,
    output logic                  fifo_any
);
    localparam int FD = 4096;

    // ---- the sample FIFO --------------------------------------------------------------------------
    (* ram_style = "block" *) logic [15:0] fmem [FD];
    logic [12:0] wp, rp;                       // one extra bit: full vs empty
    logic        f_we;
    logic [15:0] f_wd;
    logic [12:0] f_used;
    assign f_used = wp - rp;
    // read side: a registered read, then an output register (first word fall through)
    logic [15:0] f_rd;
    logic        o_v, rd_pend;
    logic        f_re;
    assign f_re = (rp != wp) && !rd_pend && (!o_v || (rx_valid && rx_ready));
    always_ff @(posedge clk) begin
        if (f_we) fmem[wp[11:0]] <= f_wd;
        f_rd <= fmem[rp[11:0]];
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin rp <= '0; o_v <= 1'b0; rd_pend <= 1'b0; rx_i <= '0; rx_q <= '0; end
        else begin
            if (rx_valid && rx_ready) o_v <= 1'b0;
            if (f_re) begin rp <= rp + 1'b1; rd_pend <= 1'b1; end
            else rd_pend <= 1'b0;
            if (rd_pend) begin o_v <= 1'b1; rx_i <= $signed(f_rd[15:8]); rx_q <= $signed(f_rd[7:0]); end
        end
    end
    assign rx_valid = o_v;
    assign fifo_any = f_used != 0;

    // ---- datagrams in ---------------------------------------------------------------------------
    typedef enum logic [1:0] {R_FIRST, R_HDR, R_DATA, R_SKIP} rst_t;
    rst_t        rs;
    logic [2:0]  hi;                           // header byte number
    logic [7:0]  hb [8];
    logic [7:0]  ihold;
    logic        odd;
    logic [31:0] expect_seq, n_dgram, n_lost, n_bad, n_late;
    logic        have_seq;
    logic [31:0] rip, cip;                     // where samples / the last query came from
    logic [15:0] rport, cport;
    logic        q_req;                        // a statistics query is waiting
    typedef enum logic [1:0] {T_IDLE, T_REP, T_STAT} tst_t;
    tst_t        tx_st;                        // the sender (below)
    assign m_tready = 1'b1;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rs <= R_FIRST; hi <= '0; ihold <= '0; odd <= 1'b0; expect_seq <= '0; have_seq <= 1'b0;
            n_dgram <= '0; n_lost <= '0; n_bad <= '0; n_late <= '0; n_drop <= '0; rip <= '0; cip <= '0; rport <= '0; cport <= '0;
            wp <= '0; f_we <= 1'b0; f_wd <= '0; q_req <= 1'b0;
            for (int k = 0; k < 8; k++) hb[k] <= '0;
        end else begin
            f_we <= 1'b0;
            if (f_we) wp <= wp + 1'b1;
            // the sender takes the query now (a query arriving on this clock still counts)
            if (tx_st == T_IDLE && q_req && !rep_take && may_go) q_req <= 1'b0;
            if (m_tvalid) begin
                case (rs)
                    R_FIRST: begin
                        if (m_tuser.dport == PORT && m_tuser.len >= 11'd8) begin
                            // room for every sample in it? (the write in flight counts too)
                            if (13'(FD) - f_used - 13'(f_we) >= 13'((m_tuser.len - 11'd8) >> 1)) begin
                                rs <= R_HDR; hi <= 3'd1; hb[0] <= m_tdata;
                            end else begin rs <= R_SKIP; n_drop <= n_drop + 1'b1; end
                        end else if (m_tuser.dport == CPORT) begin
                            if (m_tdata == "Q") begin q_req <= 1'b1; cip <= m_tuser.sip; cport <= m_tuser.sport; end
                            rs <= R_SKIP;
                        end else rs <= R_SKIP;
                    end
                    R_HDR: begin
                        hb[hi] <= m_tdata;
                        hi <= hi + 1'b1;
                        if (hi == 3'd7) begin
                            automatic logic [31:0] sq = {hb[4], hb[5], hb[6], m_tdata};
                            automatic logic [31:0] gap = sq - expect_seq;   // signed: < 0 = late
                            automatic logic        track = have_seq && !hb[3][0];
                            if (hb[0] != "W" || hb[1] != "I") begin rs <= R_SKIP; n_bad <= n_bad + 1'b1; end
                            else if (track && gap[31]) begin rs <= R_SKIP; n_late <= n_late + 1'b1; end
                            else begin
                                rs <= R_DATA; odd <= 1'b0;
                                n_dgram <= n_dgram + 1'b1;
                                rip <= m_tuser.sip; rport <= m_tuser.sport;
                                if (track) n_lost <= n_lost + gap;
                                expect_seq <= sq + 1'b1; have_seq <= 1'b1;
                            end
                        end
                    end
                    R_DATA: begin
                        odd <= !odd;
                        if (!odd) ihold <= m_tdata;
                        else begin f_we <= 1'b1; f_wd <= {ihold, m_tdata}; end
                    end
                    default: ;
                endcase
                if (m_tlast) rs <= R_FIRST;
            end
        end
    end

    // ---- datagrams out ------------------------------------------------------------------------------
    logic [10:0] bi, blen;                     // byte index in the datagram, datagram length
    logic [11:0] off;                          // PSDU offset of this datagram
    logic [31:0] n_frame;
    logic        last_chunk;
    logic        fire;
    assign fire = s_tvalid && s_tready;
    logic [12:0] hold;                         // clocks until the last frame is off the wire
    logic        may_go;
    assign may_go = !rx_pend && hold == '0;
    // the PSDU byte for index bi + fire, so ob_rdata holds byte bi
    logic [10:0] bnext;
    assign bnext    = fire ? bi + 1'b1 : bi;
    assign ob_raddr = off + 12'(bnext) - 12'd24;

    logic [31:0] stv [12];
    assign stv = '{n_samples, n_det, n_false, n_sig, n_ok, n_fcs, n_dgram, n_lost, n_drop, n_bad, n_frame, n_late};

    logic [7:0] hdr_b;
    always_comb begin
        logic [31:0] cfo32;
        cfo32 = 32'(rep_cfo);
        case (bi[4:0])
            5'd0:  hdr_b = "W";
            5'd1:  hdr_b = "R";
            5'd2:  hdr_b = 8'(rep_status);
            5'd3:  hdr_b = 8'(rep_mbps);
            5'd4:  hdr_b = 8'(rep_len >> 8);
            5'd5:  hdr_b = rep_len[7:0];
            5'd6:  hdr_b = 8'(off >> 8);
            5'd7:  hdr_b = off[7:0];
            5'd8:  hdr_b = rep_npk[31:24];
            5'd9:  hdr_b = rep_npk[23:16];
            5'd10: hdr_b = rep_npk[15:8];
            5'd11: hdr_b = rep_npk[7:0];
            5'd12: hdr_b = cfo32[31:24];
            5'd13: hdr_b = cfo32[23:16];
            5'd14: hdr_b = cfo32[15:8];
            5'd15: hdr_b = cfo32[7:0];
            5'd16: hdr_b = n_frame[31:24];
            5'd17: hdr_b = n_frame[23:16];
            5'd18: hdr_b = n_frame[15:8];
            5'd19: hdr_b = n_frame[7:0];
            5'd20: hdr_b = rep_signal[23:16];
            5'd21: hdr_b = rep_signal[15:8];
            5'd22: hdr_b = rep_signal[7:0];
            default: hdr_b = {7'd0, last_chunk};
        endcase
    end
    logic [7:0] st_b;
    always_comb begin
        logic [5:0] w;
        logic [31:0] v;
        w = 6'((bi - 11'd2) >> 2);
        v = stv[(w < 12) ? w : 0];
        case (bi)
            11'd0:   st_b = "W";
            11'd1:   st_b = "S";
            default: st_b = v[8 * (3 - 32'((bi - 11'd2) & 11'd3)) +: 8];
        endcase
    end
    assign s_tdata = (tx_st == T_STAT) ? st_b : (bi < 11'd24 ? hdr_b : ob_rdata);
    assign s_tlast = bi == blen - 1'b1;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_st <= T_IDLE; s_tvalid <= 1'b0; s_tuser <= '0; bi <= '0; blen <= '0; off <= '0; n_frame <= '0;
            last_chunk <= 1'b0; rep_take <= 1'b0; hold <= '0; n_ok <= '0; n_fcs <= '0; n_sig <= '0;
        end else begin
            rep_take <= 1'b0;
            case (tx_st)
                T_IDLE: if (!rep_take && may_go) begin
                    if (q_req) begin
                        tx_st <= T_STAT; s_tvalid <= 1'b1; bi <= '0; blen <= 11'd50;
                        s_tuser <= '{cip, cport, PORT};
                    end else if (rep_valid && rport != 0) begin
                        tx_st <= T_REP; s_tvalid <= 1'b1; bi <= '0; off <= '0;
                        blen <= 11'd24 + 11'((rep_len > 12'(CHUNK)) ? 12'(CHUNK) : rep_len);
                        last_chunk <= rep_len <= 12'(CHUNK);
                        s_tuser <= '{rip, rport, PORT};
                    end
                end
                T_STAT: if (fire) begin
                    bi <= bi + 1'b1;
                    if (s_tlast) begin s_tvalid <= 1'b0; tx_st <= T_IDLE; end
                end
                T_REP: if (fire) begin
                    bi <= bi + 1'b1;
                    if (s_tlast) begin
                        if (last_chunk) begin
                            s_tvalid <= 1'b0; tx_st <= T_IDLE; rep_take <= 1'b1; n_frame <= n_frame + 1'b1;
                            case (rep_status)
                                ST_OK:   n_ok  <= n_ok + 1'b1;
                                ST_FCS:  n_fcs <= n_fcs + 1'b1;
                                default: n_sig <= n_sig + 1'b1;
                            endcase
                        end else begin
                            // the next datagram of this frame: drop s_tvalid for a clock (s_tuser stays)
                            automatic logic [11:0] noff = off + 12'(CHUNK);
                            automatic logic [11:0] left = rep_len - noff;
                            off <= noff; bi <= '0; s_tvalid <= 1'b0;
                            blen <= 11'd24 + 11'((left > 12'(CHUNK)) ? 12'(CHUNK) : left);
                            last_chunk <= left <= 12'(CHUNK);
                        end
                    end
                end
                default: tx_st <= T_IDLE;
            endcase
            // restart the next chunk one clock after the last one ended
            if (tx_st == T_REP && !s_tvalid && may_go) s_tvalid <= 1'b1;
            // a frame is the datagram + 66 bytes (headers, FCS, preamble, gap); the wire takes
            // 4 clocks a byte and the stack starts sending a little after the last byte
            if (fire && s_tlast) hold <= 13'(({2'b0, blen} + 13'd40) << 2);
            else if (hold != '0) hold <= hold - 1'b1;
        end
    end
endmodule
