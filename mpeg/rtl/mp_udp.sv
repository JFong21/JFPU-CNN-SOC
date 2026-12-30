// The player's network side, on netstack's UDP app interface (net_stack m_* / s_*).
//
// Stream in: datagrams to port 28200 (mpeg/README.md "Protocol"):
//     'M' 'V'  flags (16 bits, bit 0 = a new stream starts)  sequence number (32 bits)
//     then the MPEG-1 video stream's next bytes (any number, cut anywhere)
// all big-endian. The bytes go into a 16 KiB FIFO in front of the decoder. A datagram is taken
// whole or not at all: if the FIFO hasn't room for all of it, it is dropped (counted). The PC
// keeps the FIFO from filling (host/mp_send.py asks for the counters below), so drops are rare.
// Whatever is missing from the stream (a dropped datagram, a jump in the sequence number = lost
// on the way, a new stream) puts a gap mark in the FIFO before the next bytes: the decoder then
// abandons whatever it was parsing and looks for the next start code (mp_bits, mp_vld).
// A datagram older than the next one expected (reordered or repeated on the way) is dropped as
// late: its bytes no longer fit where they belong. m_tready is always 1.
//
// End of stream: a datagram to port 28201 starting with 'E', or the FIFO empty for TIMEOUT
// clocks after a stream datagram came (a paused or busy decoder that leaves data in the FIFO
// doesn't end the stream), puts one EOS entry in the FIFO, which the decoder reads as a gap mark
// and a sequence end code (mp_model.EOS): the last picture is finished (missing macroblocks
// concealed) and shown, and the references forgotten.
//
// Control: a datagram to port 28201 starting with 'Q' is answered (to its sender, from port
// 28201) with 'M' 'S' and sixteen 32-bit counters (the stv list below).
// The stack hands us nothing while we offer it a datagram, so a reply waits until no received
// frame waits in the stack (rx_pend) and the last one has gone out (hold), as in wifi/wf_udp.
module mp_udp #(
    parameter logic [15:0] PORT    = 16'd28200,
    parameter logic [15:0] CPORT   = 16'd28201,
    parameter int          FD      = 16384,         // FIFO entries (a power of 2)
    parameter int          TIMEOUT = 25_000_000     // 0.5 s at 50 MHz
)(
    input  logic                  clk,
    input  logic                  rst_n,
    // net_stack app side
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
    // to the decoder (mp_core): bytes, bit 8 = a gap mark
    output logic                  f_valid,
    output logic [8:0]            f_data,
    input  logic                  f_pop,
    // the decoder's counters, for the status reply
    input  logic [31:0]           n_bytes,
    input  logic [31:0]           n_pics,
    input  logic [31:0]           n_shown,
    input  logic [31:0]           n_err,
    input  logic [31:0]           n_skip,
    input  logic [31:0]           n_conc,
    input  logic [8:0]            seq_w,
    input  logic [7:0]            seq_h,
    // for the board's display
    output logic [31:0]           n_dgram,
    output logic [31:0]           n_lost,
    output logic [31:0]           n_drop,
    output logic [31:0]           n_late,
    output logic                  fifo_any
);
    localparam int AW = $clog2(FD);
    localparam logic [8:0] MARK = 9'h100, EOSE = 9'h101;   // FIFO entries other than bytes

    // ---- the FIFO -----------------------------------------------------------------------------
    (* ram_style = "block" *) logic [8:0] fmem [FD];
    logic [AW:0] wp, rp, f_used;                // one extra bit: full vs empty
    logic        f_we;
    logic [8:0]  f_wd;
    assign f_used = wp - rp;
    logic [8:0]  f_rd, o_d;
    logic        o_v, rd_pend, f_re, o_take;
    always_ff @(posedge clk) begin
        if (f_we) fmem[wp[AW-1:0]] <= f_wd;
        f_rd <= fmem[rp[AW-1:0]];
    end
    // read side: a registered read, then an output register; an EOS entry is played out as
    // a gap mark and 00 00 01 B7 before it leaves the output register
    logic [2:0] ei;
    logic [8:0] eos_e;
    always_comb begin
        case (ei)
            3'd0:    eos_e = MARK;
            3'd3:    eos_e = 9'h001;
            3'd4:    eos_e = 9'h0B7;
            default: eos_e = 9'h000;
        endcase
    end
    assign f_valid = o_v;
    assign f_data  = (o_d == EOSE) ? eos_e : o_d;
    assign o_take  = o_v && f_pop && (o_d != EOSE || ei == 3'd4);
    assign f_re    = (rp != wp) && !rd_pend && (!o_v || o_take);
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin rp <= '0; o_v <= 1'b0; o_d <= '0; rd_pend <= 1'b0; ei <= '0; end
        else begin
            if (o_v && f_pop && o_d == EOSE) ei <= (ei == 3'd4) ? 3'd0 : ei + 1'b1;
            if (o_take) o_v <= 1'b0;
            if (f_re) begin rp <= rp + 1'b1; rd_pend <= 1'b1; end
            else rd_pend <= 1'b0;
            if (rd_pend) begin o_v <= 1'b1; o_d <= f_rd; end
        end
    end
    assign fifo_any = f_used != 0 || o_v;

    // ---- datagrams in ---------------------------------------------------------------------------
    typedef enum logic [1:0] {R_FIRST, R_HDR, R_DATA, R_SKIP} rst_t;
    rst_t        rs;
    logic [2:0]  hi;                           // header byte number
    logic [7:0]  hb [8];
    logic [31:0] expect_seq, n_bad, n_seen, n_acc, n_eos;
    logic        have_seq, pend_gap, eos_req, armed;
    logic [31:0] cip;                          // where the last query came from
    logic [15:0] cport;
    logic        q_req;
    logic [$clog2(TIMEOUT + 1)-1:0] idle_t;
    logic [10:0] plen;                         // payload bytes of the datagram coming in
    typedef enum logic [0:0] {T_IDLE, T_STAT} tst_t;
    tst_t        tx_st;
    logic        may_go;
    assign m_tready = 1'b1;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rs <= R_FIRST; hi <= '0; expect_seq <= '0; have_seq <= 1'b0; pend_gap <= 1'b0;
            n_dgram <= '0; n_lost <= '0; n_bad <= '0; n_late <= '0; n_drop <= '0; n_seen <= '0;
            n_acc <= '0; n_eos <= '0; cip <= '0; cport <= '0; q_req <= 1'b0; eos_req <= 1'b0;
            armed <= 1'b0; idle_t <= '0; plen <= '0;
            wp <= '0; f_we <= 1'b0; f_wd <= '0;
            for (int k = 0; k < 8; k++) hb[k] <= '0;
        end else begin
            f_we <= 1'b0;
            if (f_we) wp <= wp + 1'b1;
            if (tx_st == T_IDLE && q_req && may_go) q_req <= 1'b0;
            // the end-of-stream timer: TIMEOUT clocks with the FIFO empty after a stream datagram
            // was taken. While the FIFO holds data the decoder simply hasn't wanted it yet (SW9
            // pause, or waiting for a free frame buffer), and the PC is waiting for room: that is
            // not the end of the stream, so the timer starts again.
            if (armed) begin
                if (fifo_any) idle_t <= $bits(idle_t)'(TIMEOUT);
                else if (idle_t == '0) begin armed <= 1'b0; eos_req <= 1'b1; end
                else idle_t <= idle_t - 1'b1;
            end
            // an EOS entry goes in on a clock with no byte arriving (so no other write)
            if (eos_req && !m_tvalid && rs != R_DATA && (AW+1)'(FD) - f_used - (AW+1)'(f_we) != '0) begin
                eos_req <= 1'b0; f_we <= 1'b1; f_wd <= EOSE; n_eos <= n_eos + 1'b1;
            end
            if (m_tvalid) begin
                case (rs)
                    R_FIRST: begin
                        if (m_tuser.dport == PORT && m_tuser.len >= 11'd8) begin
                            plen <= m_tuser.len - 11'd8;
                            rs <= R_HDR; hi <= 3'd1; hb[0] <= m_tdata;
                        end else if (m_tuser.dport == CPORT) begin
                            if (m_tdata == "Q") begin q_req <= 1'b1; cip <= m_tuser.sip; cport <= m_tuser.sport; end
                            if (m_tdata == "E") begin eos_req <= 1'b1; armed <= 1'b0; end
                            rs <= R_SKIP;
                        end else rs <= R_SKIP;
                    end
                    R_HDR: begin
                        hb[hi] <= m_tdata;
                        hi <= hi + 1'b1;
                        if (hi == 3'd7) begin
                            automatic logic [31:0] sq = {hb[4], hb[5], hb[6], m_tdata};
                            automatic logic [31:0] jump = sq - expect_seq;   // signed: < 0 = late
                            automatic logic        fresh = hb[3][0] || !have_seq;
                            automatic logic        mark = fresh || pend_gap || jump != 0;
                            // room for the bytes and a mark (a write in flight counts too)
                            automatic logic        room = (AW+1)'(FD) - f_used - (AW+1)'(f_we) - (AW+1)'(eos_req)
                                                          >= (AW+1)'(plen) + (AW+1)'(1);
                            if (hb[0] != "M" || hb[1] != "V") begin rs <= R_SKIP; n_bad <= n_bad + 1'b1; end
                            else begin
                                n_seen <= n_seen + 32'(plen);
                                if (!fresh && jump[31]) begin rs <= R_SKIP; n_late <= n_late + 1'b1; end
                                else begin
                                    if (!fresh) n_lost <= n_lost + jump;
                                    expect_seq <= sq + 1'b1; have_seq <= 1'b1;
                                    if (!room) begin
                                        rs <= R_SKIP; n_drop <= n_drop + 1'b1; pend_gap <= 1'b1;
                                        // a new stream's first datagram dropped: the old stream
                                        // still ends (else the new one's pictures could be
                                        // predicted from the old one's references)
                                        if (hb[3][0] && have_seq) eos_req <= 1'b1;
                                    end else begin
                                        rs <= R_DATA; n_dgram <= n_dgram + 1'b1; n_acc <= n_acc + 32'(plen);
                                        armed <= 1'b1; idle_t <= $bits(idle_t)'(TIMEOUT);
                                        pend_gap <= 1'b0;
                                        // an EOS waiting goes before these bytes; a new stream
                                        // ends the last one with an EOS too (it starts with a mark)
                                        if (eos_req || (hb[3][0] && have_seq)) begin
                                            f_we <= 1'b1; f_wd <= EOSE; eos_req <= 1'b0; n_eos <= n_eos + 1'b1;
                                        end else if (mark) begin f_we <= 1'b1; f_wd <= MARK; end
                                    end
                                end
                            end
                        end
                    end
                    R_DATA: begin
                        f_we <= 1'b1; f_wd <= {1'b0, m_tdata};
                    end
                    default: ;
                endcase
                if (m_tlast) rs <= R_FIRST;
            end
        end
    end

    // ---- status replies -----------------------------------------------------------------------
    logic [6:0] bi;
    logic       fire;
    assign fire = s_tvalid && s_tready;
    logic [12:0] hold;
    assign may_go = !rx_pend && hold == '0;

    logic [31:0] stv [16];
    assign stv = '{n_seen, n_acc, n_bytes, n_dgram, n_lost, n_drop, n_late, n_bad, n_eos,
                   n_pics, n_shown, n_err, n_skip, n_conc, {7'd0, seq_w, 8'd0, seq_h}, 32'(f_used)};
    always_comb begin
        logic [3:0]  w;
        logic [31:0] v;
        w = 4'((bi - 7'd2) >> 2);
        v = stv[w];
        case (bi)
            7'd0:    s_tdata = "M";
            7'd1:    s_tdata = "S";
            default: s_tdata = v[8 * (3 - 32'((bi - 7'd2) & 7'd3)) +: 8];
        endcase
    end
    assign s_tlast = bi == 7'd65;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_st <= T_IDLE; s_tvalid <= 1'b0; s_tuser <= '0; bi <= '0; hold <= '0;
        end else begin
            case (tx_st)
                T_IDLE: if (q_req && may_go) begin
                    tx_st <= T_STAT; s_tvalid <= 1'b1; bi <= '0; s_tuser <= '{cip, cport, CPORT};
                end
                default: if (fire) begin
                    bi <= bi + 1'b1;
                    if (s_tlast) begin s_tvalid <= 1'b0; tx_st <= T_IDLE; end
                end
            endcase
            // the frame is 66 + 66 bytes (headers, FCS, preamble, gap); 4 clocks a byte
            if (fire && s_tlast) hold <= 13'(132 * 4);
            else if (hold != '0) hold <= hold - 1'b1;
        end
    end
endmodule
