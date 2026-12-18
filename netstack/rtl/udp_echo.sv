// Example app on the stack's UDP streams: echo. A datagram to port PORT comes back to its
// sender's IP and port, from PORT, with the same payload. Datagrams to other ports are read
// and dropped (counted in other).
//
// It stores the whole payload first (one 2 KB buffer), then sends it, holding s_tvalid high
// from the first byte to the last: the stack serves a waiting send before it delivers the
// next received datagram, so the echo never deadlocks against it (net_engine.sv, "Order").
module udp_echo #(
    parameter logic [15:0] PORT  = 16'd7,        // the well-known echo port (RFC 862)
    parameter int          DEPTH = 2048          // payload buffer bytes (formal uses fewer)
)(
    input  logic                    clk,
    input  logic                    rst_n,
    // received datagrams
    input  logic                    m_tvalid,
    output logic                    m_tready,
    input  logic [7:0]              m_tdata,
    input  logic                    m_tlast,
    /* verilator lint_off UNUSEDSIGNAL */
    input  net_pkg::udp_rx_meta_t   m_tuser,     // len isn't needed: tlast ends it
    /* verilator lint_on UNUSEDSIGNAL */
    // datagrams to send
    output logic                    s_tvalid,
    input  logic                    s_tready,
    output logic [7:0]              s_tdata,
    output logic                    s_tlast,
    output net_pkg::udp_tx_meta_t   s_tuser,
    output logic [15:0]             echoed,
    output logic [15:0]             other
);
    localparam int AW = $clog2(DEPTH);
    typedef enum logic {RECV, SEND} st_t;
    st_t         st;
    logic [10:0] k;                      // RECV: bytes stored; SEND: the byte being offered
    logic [10:0] n;                      // SEND: bytes to send
    logic [7:0]  b0;                     // byte 0, offered straight from this register
    logic        rx_beat, tx_beat;

    assign m_tready = st == RECV;
    assign rx_beat  = m_tvalid && m_tready;
    assign s_tvalid = st == SEND;
    assign tx_beat  = s_tvalid && s_tready;
    assign s_tlast  = k == n - 11'd1;

    // payload buffer. Reads run one ahead: while byte k is offered, the RAM is reading k+1
    // if the handshake happens now, else k again, so rd_q always holds byte k
    logic [7:0]  mem [DEPTH];
    logic [7:0]  rd_q;
    logic [10:0] raddr;
    assign raddr   = tx_beat ? k + 11'd1 : k;
    assign s_tdata = (k == 11'd0) ? b0 : rd_q;
    always_ff @(posedge clk) begin
        if (rx_beat) mem[AW'(k)] <= m_tdata;
        rd_q <= mem[AW'(raddr)];
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= RECV; k <= '0; n <= '0; b0 <= '0; s_tuser <= '0; echoed <= '0; other <= '0;
        end else begin
            case (st)
                RECV: if (rx_beat) begin
                    if (k == 11'd0) b0 <= m_tdata;
                    k <= k + 11'd1;
                    if (m_tlast) begin
                        k <= '0;
                        if (m_tuser.dport == PORT) begin
                            n       <= k + 11'd1;
                            s_tuser <= '{dip: m_tuser.sip, dport: m_tuser.sport, sport: PORT};
                            st      <= SEND;
                        end else begin
                            other <= other + 16'd1;
                        end
                    end
                end
                SEND: if (tx_beat) begin
                    k <= k + 11'd1;
                    if (s_tlast) begin
                        k      <= '0;
                        echoed <= echoed + 16'd1;
                        st     <= RECV;
                    end
                end
                default: st <= RECV;
            endcase
        end
    end
endmodule
