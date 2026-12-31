// The stabilizer's network side on netstack's UDP app interface: video in, counters out.
//
// Video: datagrams to port 28300, one line pair each (stab/README.md "Protocol"):
//     'V' 'S'  flags (bit 0: a new stream starts)  pair (0..119)  frame number (16 bits, big-endian)
//     then the pair's 960 bytes: luma rows 2p and 2p+1, chroma row p as (Cb, Cr) pairs
// A datagram of another length, with another magic or pair number is dropped (bad). A frame
// number other than the last one starts a new frame (vin_newf); one 1..64 frames older than the
// last one (reordered on the way; 16-bit serial-number order) is dropped as late. One further
// back means the sender restarted (its 'new stream' datagram lost): it starts a frame. Lost datagrams are
// just missing pairs: the frame buffer keeps what it had there.
//
// Control: a datagram to port 28301 starting with 'Q' is answered (to its sender, from port
// 28301) with 'V' 'S' 'R' and 18 32-bit counters, big-endian (stab/host/vs_send.py STATS).
// A reply waits until no received frame waits in the stack and the last one has gone out (as in
// mpeg/rtl/mp_udp.sv).
// The neural-network upscaler (sr/) reuses this with its own port, magic, pair count and length;
// the stereo depth camera (stereo/) too, with 240 rows (PW = 8 bits of row number).
module vs_udp import vs_pkg::*; #(
    parameter logic [15:0] PORT   = 16'd28300,
    parameter logic [15:0] CPORT  = 16'd28301,
    parameter logic [7:0]  MAGIC0 = "V",
    parameter logic [7:0]  MAGIC1 = "S",
    parameter int          NPAIR  = 120,
    parameter int          PBYTES = 960,       // bytes of a pair (the datagram has 6 more)
    parameter int          PW     = 7          // bits of vin_pair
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
    // the video input (vs_in)
    output logic                  vin_valid,
    output logic [7:0]            vin_data,
    output logic                  vin_sop,
    output logic [PW-1:0]         vin_pair,
    output logic                  vin_newf,
    output logic                  vin_news,
    // counters for the reply
    input  logic [31:0]           stv [18],
    output logic [31:0]           n_dgram,
    output logic [31:0]           n_bad,
    output logic [31:0]           n_late
);
    localparam logic [10:0] DLEN = 11'(PBYTES + 6);
    // a frame number at most 64 behind the last one is a late datagram; further behind, the
    // sender has started again (vs_send.py numbers each run from 0) without the 'new stream'
    // datagram reaching us, so it starts a frame instead of being dropped for up to 32768 frames
    localparam logic [15:0] LATE_WIN = 16'hFFC0;
    typedef enum logic [1:0] {R_FIRST, R_HDR, R_DATA, R_SKIP} rst_t;
    rst_t       rs;
    logic [2:0] hi;
    logic [7:0] hb [5];
    logic [15:0] last_f;
    logic        have_f, first_b;
    logic [31:0] cip;
    logic [15:0] cport;
    logic        q_req;
    typedef enum logic [0:0] {T_IDLE, T_STAT} tst_t;
    tst_t        tx_st;
    logic        may_go;
    assign m_tready = 1'b1;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rs <= R_FIRST; hi <= '0; last_f <= '0; have_f <= 1'b0; first_b <= 1'b0;
            for (int k = 0; k < 5; k++) hb[k] <= '0;
            cip <= '0; cport <= '0; q_req <= 1'b0; n_dgram <= '0; n_bad <= '0; n_late <= '0;
            vin_valid <= 1'b0; vin_data <= '0; vin_sop <= 1'b0; vin_pair <= '0; vin_newf <= 1'b0; vin_news <= 1'b0;
        end else begin
            vin_valid <= 1'b0; vin_sop <= 1'b0;
            if (tx_st == T_IDLE && q_req && may_go) q_req <= 1'b0;
            if (m_tvalid) begin
                case (rs)
                    R_FIRST: begin
                        if (m_tuser.dport == PORT) begin
                            hb[0] <= m_tdata; hi <= 3'd1;
                            if (m_tuser.len == DLEN) rs <= R_HDR;
                            else begin rs <= R_SKIP; n_bad <= n_bad + 1'b1; end
                        end else begin
                            if (m_tuser.dport == CPORT && m_tdata == "Q") begin
                                q_req <= 1'b1; cip <= m_tuser.sip; cport <= m_tuser.sport;
                            end
                            rs <= R_SKIP;
                        end
                    end
                    R_HDR: begin
                        hb[hi] <= m_tdata;
                        hi <= hi + 1'b1;
                        if (hi == 3'd5) begin
                            automatic logic [15:0] fr = {hb[4], m_tdata};
                            automatic logic [15:0] jump = fr - last_f;
                            automatic logic        news = hb[2][0];
                            if (hb[0] != MAGIC0 || hb[1] != MAGIC1 || hb[3] >= 8'(NPAIR)) begin
                                rs <= R_SKIP; n_bad <= n_bad + 1'b1;
                            end else if (have_f && !news && jump[15] && jump >= LATE_WIN) begin
                                rs <= R_SKIP; n_late <= n_late + 1'b1;
                            end else begin
                                rs <= R_DATA; first_b <= 1'b1; n_dgram <= n_dgram + 1'b1;
                                vin_pair <= PW'(hb[3]);
                                vin_newf <= news || !have_f || jump != 16'd0;
                                vin_news <= news;
                                last_f <= fr; have_f <= 1'b1;
                            end
                        end
                    end
                    R_DATA: begin
                        vin_valid <= 1'b1; vin_data <= m_tdata; vin_sop <= first_b; first_b <= 1'b0;
                    end
                    default: ;
                endcase
                if (m_tlast) rs <= R_FIRST;
            end
        end
    end

    // ---- status replies -----------------------------------------------------------------------
    logic [6:0]  bi;
    logic        fire;
    logic [12:0] hold;
    assign fire   = s_tvalid && s_tready;
    assign may_go = !rx_pend && hold == '0;
    localparam int NB = 3 + 18 * 4;          // 75 bytes
    always_comb begin
        automatic logic [6:0] o = bi - 7'd3;
        automatic logic [31:0] v = stv[5'(o >> 2)];
        case (bi)
            7'd0:    s_tdata = MAGIC0;
            7'd1:    s_tdata = MAGIC1;
            7'd2:    s_tdata = "R";
            default: s_tdata = v[8 * (3 - int'(o[1:0])) +: 8];
        endcase
    end
    assign s_tlast = bi == 7'(NB - 1);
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
            // the frame is 75 + 66 bytes (headers, FCS, preamble, gap): 4 clocks a byte
            if (fire && s_tlast) hold <= 13'(145 * 4);
            else if (hold != '0) hold <= hold - 1'b1;
        end
    end
endmodule
