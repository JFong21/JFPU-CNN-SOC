// The decoder's network side on netstack's UDP app interface: codewords in, counters out.
//
// Codewords: datagrams to port 28600, 980 bytes each (ldpc/README.md "Protocol"):
//     'L' 'D'  flags (bit 1: test payload)  rate (bits 1:0) | max iterations (bits 7:2, 0 = 64)
//     codeword number (16 bits, big-endian)  sequence number (16 bits)
//     then the 1944 channel values, two a byte, the even bit in the high nibble
// A datagram of another length or magic is dropped (bad). The values go to ld_in as they come.
// While no bank is free to load into, m_tready is held low at the start of a datagram, so the
// stack keeps it (and, with both its buffers full, drops what comes next): the decoder never
// loses a codeword it has started to take, and n_wait counts the clocks spent waiting.
//
// Control: a datagram to port 28601 starting with 'Q' is answered (to its sender, from port
// 28601) with 'L' 'D' 'R' and 18 32-bit counters, big-endian (ldpc/host/ld_send.py STATS).
// A reply waits until no received frame waits in the stack and the last one has gone out (as
// stab/rtl/vs_udp.sv, which this follows).
module ld_udp #(
    parameter logic [15:0] PORT  = 16'd28600,
    parameter logic [15:0] CPORT = 16'd28601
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
    // to the loader
    input  logic                  can_load,
    output logic                  vin_valid,
    output logic [7:0]            vin_data,
    output logic                  vin_sop,      // with the first value byte: the header below is valid
    output logic [1:0]            vin_rate,
    output logic [6:0]            vin_maxit,
    output logic                  vin_test,
    output logic [15:0]           vin_cw,
    output logic [15:0]           vin_seq,
    // counters for the reply
    input  logic [31:0]           stv [18],
    output logic [31:0]           n_dgram,
    output logic [31:0]           n_bad,
    output logic [31:0]           n_wait
);
    localparam logic [10:0] DLEN = 11'd980;
    typedef enum logic [1:0] {R_FIRST, R_HDR, R_DATA, R_SKIP} rst_t;
    rst_t        rs;
    logic [2:0]  hi;
    logic [7:0]  hb [7];
    logic        first_b;
    logic [31:0] cip;
    logic [15:0] cport;
    logic        q_req;
    typedef enum logic [0:0] {T_IDLE, T_STAT} tst_t;
    tst_t        tx_st;
    logic        may_go;
    assign m_tready = rs != R_FIRST || can_load;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rs <= R_FIRST; hi <= '0; first_b <= 1'b0;
            for (int k = 0; k < 7; k++) hb[k] <= '0;
            cip <= '0; cport <= '0; q_req <= 1'b0; n_dgram <= '0; n_bad <= '0; n_wait <= '0;
            vin_valid <= 1'b0; vin_data <= '0; vin_sop <= 1'b0; vin_rate <= '0; vin_maxit <= 7'd1;
            vin_test <= 1'b0; vin_cw <= '0; vin_seq <= '0;
        end else begin
            vin_valid <= 1'b0; vin_sop <= 1'b0;
            if (tx_st == T_IDLE && q_req && may_go) q_req <= 1'b0;
            if (m_tvalid && !m_tready) n_wait <= n_wait + 1'b1;
            if (m_tvalid && m_tready) begin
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
                        if (hi != 3'd7) hb[hi] <= m_tdata;
                        hi <= hi + 1'b1;
                        if (hi == 3'd7) begin
                            if (hb[0] != "L" || hb[1] != "D") begin
                                rs <= R_SKIP; n_bad <= n_bad + 1'b1;
                            end else begin
                                rs <= R_DATA; first_b <= 1'b1; n_dgram <= n_dgram + 1'b1;
                                vin_test  <= hb[2][1];
                                vin_rate  <= hb[3][1:0];
                                vin_maxit <= (hb[3][7:2] == 6'd0) ? 7'd64 : {1'b0, hb[3][7:2]};
                                vin_cw    <= {hb[4], hb[5]};
                                vin_seq   <= {hb[6], m_tdata};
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
            7'd0:    s_tdata = "L";
            7'd1:    s_tdata = "D";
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
