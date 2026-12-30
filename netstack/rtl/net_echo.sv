// The board's design without its clocks and pins: the stack with the echo app on its UDP
// streams. Answers ARP and ping, echoes UDP datagrams sent to port 7. This is the toplevel
// of the cocotb tests (dv/test_net.py).
module net_echo #(
    parameter int          ARP_TIMEOUT = 5_000_000,
    parameter int          ARP_TRIES   = 3,
    parameter logic [15:0] ECHO_PORT   = 16'd7
)(
    input  logic             clk,
    input  logic             rst_n,
    input  logic [47:0]      my_mac,
    input  logic [31:0]      my_ip,
    input  logic             rmii_crs_dv,
    input  logic [1:0]       rmii_rxd,
    output logic             rmii_tx_en,
    output logic [1:0]       rmii_txd,
    output net_pkg::stats_t  stats,
    output logic [15:0]      echoed,
    output logic [15:0]      other
);
    import net_pkg::*;
    logic          m_tvalid, m_tready, m_tlast, s_tvalid, s_tready, s_tlast;
    logic [7:0]    m_tdata, s_tdata;
    udp_rx_meta_t  m_tuser;
    udp_tx_meta_t  s_tuser;

    net_stack #(.ARP_TIMEOUT (ARP_TIMEOUT), .ARP_TRIES (ARP_TRIES)) u_stack (
        .clk, .rst_n, .my_mac, .my_ip, .mc_ip (32'd0), .ts_now (80'd0), .rmii_crs_dv, .rmii_rxd, .rmii_tx_en, .rmii_txd,
        .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser,
        /* verilator lint_off PINCONNECTEMPTY */
        .m_tts (), .tx_ts_v (), .tx_ts (),
        .tm_tvalid (), .tm_tdata (), .tm_tlast (), .tm_tuser (), .ts_tready (), .tcp_rx (), .tcp_tx (), .rx_pend (),
        /* verilator lint_on PINCONNECTEMPTY */
        .tm_tready (1'b1), .ts_tvalid (1'b0), .ts_tdata (8'd0), .ts_tlast (1'b0), .ts_tuser ('0),
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser, .s_tsreq (1'b0), .stats,
        /* verilator lint_off PINCONNECTEMPTY */
        .rx_sof (), .rx_bv (), .rx_bd (), .rx_bn (), .rx_eof (), .rx_fcs_ok (), .rx_len ()   // (the ids/ sniffer's tap)
        /* verilator lint_on PINCONNECTEMPTY */
    );
    udp_echo #(.PORT (ECHO_PORT)) u_echo (
        .clk, .rst_n,
        .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser,
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser,
        .echoed, .other
    );
endmodule
