// The board's design without its clocks and pins, with PTP and a web server: the stack,
// ptp_clock (the board's time), ptp_slave on ports 319/320/1588, the echo app on every other
// UDP port, and tcp_server + http_status on TCP port HTTP_PORT. Answers ARP and ping, echoes
// UDP on port 7, keeps its clock on a PTP master's, and serves a live status page at
// http://<my_ip>/ (and the same numbers as JSON at /json). This is the toplevel of the PTP
// and web cocotb tests (dv/ptp_tb.sv, dv/web_tb.sv) and sits inside board/nexys_a7_net_top.sv.
module net_ptp #(
    parameter int          ARP_TIMEOUT    = 5_000_000,
    parameter int          ARP_TRIES      = 3,
    parameter logic [15:0] ECHO_PORT      = 16'd7,
    parameter logic [7:0]  DOMAIN         = 8'd0,
    parameter int          KP_Q16         = 3_940_650,
    parameter int          KI_Q16         = 1_688_850,
    parameter int          KF_Q16         = 5_629_500,
    parameter int          FEST           = 1,
    parameter int          FIRST_STEP_NS  = 100,
    parameter int          RELOCK_NS      = 1_000_000,
    parameter int          MAX_RATE       = 42_949_673,
    parameter int          MPD_SH         = 3,
    parameter int          PHY_RX_NS      = 0,
    parameter int          PHY_TX_NS      = 0,
    parameter int          DREQ_TIMEOUT   = 100_000_000,
    parameter int          MASTER_TIMEOUT = 200_000_000,
    parameter logic [15:0] STATUS_PORT    = 16'd1588,
    parameter logic [15:0] HTTP_PORT      = 16'd80,
    parameter int          EPOCH_LOG2     = 31,          // SYN cookie epoch: 2^31 clocks = 43 s
    parameter int          UPTIME_DIV     = 50_000_000   // clocks per second of the page's uptime
)(
    input  logic               clk,
    input  logic               rst_n,
    input  logic [47:0]        my_mac,
    input  logic [31:0]        my_ip,
    input  logic               rmii_crs_dv,
    input  logic [1:0]         rmii_rxd,
    output logic               rmii_tx_en,
    output logic [1:0]         rmii_txd,
    input  logic [15:0]        sw,               // shown on the web page (the board's switches)
    output net_pkg::stats_t    stats,
    output logic [15:0]        echoed,
    output logic [15:0]        other,
    // the board's PTP time and the servo
    output logic [47:0]        time_sec,
    output logic [31:0]        time_ns,
    output logic               pps,
    output logic [1:0]         servo,
    output logic               have_master,
    output logic signed [31:0] offset,
    output logic signed [31:0] mpd,
    output logic signed [31:0] rate,
    output logic [15:0]        n_sync,
    output logic [15:0]        n_dreq,
    output logic [15:0]        n_dresp,
    output logic [15:0]        n_step,
    // the web server
    output logic [15:0]        tcp_rx,           // TCP segments received
    output logic [15:0]        tcp_tx,           // and sent
    output logic [15:0]        n_conn,           // connections offered (SYN+ACKs)
    output logic [15:0]        n_page,           // pages served (200 OK)
    output logic [15:0]        n_404,
    output logic [15:0]        n_rst             // RSTs sent
);
    import net_pkg::*;
    logic          m_tvalid, m_tready, m_tlast, s_tvalid, s_tready, s_tlast, s_tsreq;
    logic [7:0]    m_tdata, s_tdata;
    udp_rx_meta_t  m_tuser;
    udp_tx_meta_t  s_tuser;
    logic [79:0]   m_tts, tx_ts;
    logic          tx_ts_v;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [31:0]   time_frac;
    /* verilator lint_on UNUSEDSIGNAL */

    logic               step;
    logic [47:0]        step_sec;
    logic signed [31:0] step_ns;
    ptp_clock u_clock (
        .clk, .rst_n, .rate, .step, .step_sec, .step_ns, .time_sec, .time_ns, .time_frac, .pps
    );

    logic          tm_tvalid, tm_tready, tm_tlast, ts_tvalid, ts_tready, ts_tlast;
    logic [7:0]    tm_tdata, ts_tdata;
    tcp_rx_meta_t  tm_tuser;
    tcp_tx_meta_t  ts_tuser;
    net_stack #(.TCP_EN (1), .ARP_TIMEOUT (ARP_TIMEOUT), .ARP_TRIES (ARP_TRIES)) u_stack (
        .clk, .rst_n, .my_mac, .my_ip, .mc_ip (32'hE000_0181), .ts_now ({time_sec, time_ns}),
        .rmii_crs_dv, .rmii_rxd, .rmii_tx_en, .rmii_txd,
        .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser, .m_tts,
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser, .s_tsreq, .tx_ts_v, .tx_ts,
        .tm_tvalid, .tm_tready, .tm_tdata, .tm_tlast, .tm_tuser,
        .ts_tvalid, .ts_tready, .ts_tdata, .ts_tlast, .ts_tuser,
        .stats, .tcp_rx, .tcp_tx, .rx_pend (),
        /* verilator lint_off PINCONNECTEMPTY */
        .rx_sof (), .rx_bv (), .rx_bd (), .rx_bn (), .rx_eof (), .rx_fcs_ok (), .rx_len ()   // (the ids/ sniffer's tap)
        /* verilator lint_on PINCONNECTEMPTY */
    );

    // ---- the web server -------------------------------------------------------------------
    logic        req_v, req_first, go, rsp_valid, rsp_ready, rsp_last;
    logic [7:0]  req_d, rsp_data;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [15:0] n_rsp;                  // = n_page + n_404
    logic        h_busy;
    /* verilator lint_on UNUSEDSIGNAL */
    tcp_server #(.PORT (HTTP_PORT), .EPOCH_LOG2 (EPOCH_LOG2), .OMAX (http_rom_pkg::MAX_LEN + 1)) u_tcp (
        .clk, .rst_n,
        .tm_tvalid, .tm_tready, .tm_tdata, .tm_tlast, .tm_tuser,
        .ts_tvalid, .ts_tready, .ts_tdata, .ts_tlast, .ts_tuser,
        .req_v, .req_first, .req_d, .go, .rsp_valid, .rsp_ready, .rsp_data, .rsp_last,
        .n_syn (n_conn), .n_rsp, .n_rst
    );
    // the page's numbers, in http/gen_rom.py's FIELDS order
    localparam int UW = $clog2(UPTIME_DIV);
    logic [UW-1:0] up_div;
    logic [31:0]   uptime;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            up_div <= '0; uptime <= '0;
        end else if (up_div == UW'(UPTIME_DIV - 1)) begin
            up_div <= '0; uptime <= uptime + 32'd1;
        end else begin
            up_div <= up_div + 1'b1;
        end
    end
    /* verilator lint_off UNUSEDSIGNAL */
    logic signed [47:0] ppb_w;           // ppb from the rate: 763 / 2^16 = 1 / 85.9
    /* verilator lint_on UNUSEDSIGNAL */
    assign ppb_w = (48'(rate) * 48'sd763) >>> 16;
    logic [15:0][31:0] val;
    always_ff @(posedge clk) begin       // registered: keeps the page's muxes off these paths
        val[0]  <= uptime;
        val[1]  <= 32'(stats.rx_ok);
        val[2]  <= 32'(stats.rx_bad);
        val[3]  <= 32'(stats.rx_drop);
        val[4]  <= 32'(stats.arp_tx);
        val[5]  <= 32'(stats.icmp_tx);
        val[6]  <= 32'(stats.udp_rx);
        val[7]  <= 32'(stats.udp_tx);
        val[8]  <= 32'(tcp_rx);
        val[9]  <= 32'(tcp_tx);
        val[10] <= 32'(n_page);
        val[11] <= offset;
        val[12] <= mpd;
        val[13] <= 32'(ppb_w);
        val[14] <= 32'(servo);
        val[15] <= 32'(sw);
    end
    http_status u_http (
        .clk, .rst_n, .req_v, .req_first, .req_d, .go, .busy (h_busy),
        .rsp_valid, .rsp_ready, .rsp_data, .rsp_last, .val, .n_ok (n_page), .n_404
    );

    logic          a_m_tvalid, a_m_tready, a_s_tvalid, a_s_tready, a_s_tlast, a_s_tsreq;
    logic [7:0]    a_s_tdata;
    udp_tx_meta_t  a_s_tuser;
    logic          b_m_tvalid, b_m_tready, b_s_tvalid, b_s_tready, b_s_tlast;
    logic [7:0]    b_s_tdata;
    udp_tx_meta_t  b_s_tuser;
    net_app_mux #(.A_PORT2 (STATUS_PORT)) u_mux (
        .clk, .rst_n,
        .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser,
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser, .s_tsreq,
        .a_m_tvalid, .a_m_tready, .a_s_tvalid, .a_s_tready, .a_s_tdata, .a_s_tlast, .a_s_tuser,
        .a_s_tsreq,
        .b_m_tvalid, .b_m_tready, .b_s_tvalid, .b_s_tready, .b_s_tdata, .b_s_tlast, .b_s_tuser
    );

    ptp_slave #(
        .DOMAIN (DOMAIN), .KP_Q16 (KP_Q16), .KI_Q16 (KI_Q16), .KF_Q16 (KF_Q16), .FEST (FEST),
        .FIRST_STEP_NS (FIRST_STEP_NS), .RELOCK_NS (RELOCK_NS), .MAX_RATE (MAX_RATE),
        .MPD_SH (MPD_SH), .PHY_RX_NS (PHY_RX_NS), .PHY_TX_NS (PHY_TX_NS),
        .DREQ_TIMEOUT (DREQ_TIMEOUT), .MASTER_TIMEOUT (MASTER_TIMEOUT), .STATUS_PORT (STATUS_PORT)
    ) u_ptp (
        .clk, .rst_n, .my_mac,
        .m_tvalid (a_m_tvalid), .m_tready (a_m_tready), .m_tdata, .m_tlast, .m_tuser, .m_tts,
        .s_tvalid (a_s_tvalid), .s_tready (a_s_tready), .s_tdata (a_s_tdata), .s_tlast (a_s_tlast),
        .s_tuser (a_s_tuser), .s_tsreq (a_s_tsreq), .tx_ts_v, .tx_ts,
        .now_sec (time_sec), .now_ns (time_ns), .rate, .step, .step_sec, .step_ns,
        .servo, .have_master, .offset, .mpd, .n_sync, .n_dreq, .n_dresp, .n_step
    );

    udp_echo #(.PORT (ECHO_PORT)) u_echo (
        .clk, .rst_n,
        .m_tvalid (b_m_tvalid), .m_tready (b_m_tready), .m_tdata, .m_tlast, .m_tuser,
        .s_tvalid (b_s_tvalid), .s_tready (b_s_tready), .s_tdata (b_s_tdata), .s_tlast (b_s_tlast),
        .s_tuser (b_s_tuser), .echoed, .other
    );
endmodule
