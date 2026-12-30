// The GPS build's slot 8 (soc_fabric GPS = 1): the receiver (gps_core) and where its samples
// come from.
//
//   RMII ─► net_stack (netstack/, eth_clk) ─► gps_udp ─► dual-clock FIFO ─► gps_core ◄─ Wishbone
//
// The board has no GPS radio: a PC plays a recording to it over Ethernet (host/gps_stream.py)
// at the real sample rate. The stack answers ARP and ping at IP / MAC below.
//
// Simulation only (+define+GPS_FILE_SRC): the samples come straight from a file through DPI
// (gps/dv/gps_src.cpp, file named by the GPS_FILE environment variable) as fast as gps_core takes
// them, and the source can wait (STATUS[5]), so the firmware may stop the stream while it
// searches. Ethernet still works, and is ignored.
module gps_unit #(
    parameter logic [31:0] IP   = 32'hC0A8_0714,       // 192.168.7.20
    parameter logic [47:0] MAC  = 48'h02_4A_46_50_00_14,
    parameter logic [15:0] PORT = 16'd1575,
    parameter int          PHY_RST_CYCLES = 1_000_000  // 20 ms of eth_clk: the PHY's reset pulse
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        stb,
    input  logic        we,
    /* verilator lint_off UNUSEDSIGNAL */   // adr[31:12]: the bus decodes the slot
    input  logic [31:0] adr,
    input  logic [3:0]  sel,
    /* verilator lint_on UNUSEDSIGNAL */
    input  logic [31:0] dat_w,
    output logic        ack,
    output logic [31:0] dat_r,
    // Ethernet (RMII, eth_clk = the PHY's 50 MHz reference clock)
    input  logic        eth_clk,
    input  logic        rmii_crs_dv,
    input  logic [1:0]  rmii_rxd,
    output logic        rmii_tx_en,
    output logic [1:0]  rmii_txd,
    output logic        phy_rst_n,
    output logic        mdc,
    output logic        mdio_o,
    output logic        mdio_oe,
    /* verilator lint_off UNUSEDSIGNAL */
    input  logic        mdio_i,
    /* verilator lint_on UNUSEDSIGNAL */
    output logic [gps_pkg::NCH-1:0] locked
);
    // ---- eth_clk domain: reset, PHY reset pulse, the stack, the UDP input
    logic [2:0] erst_sr;
    logic       erst_n;
    always_ff @(posedge eth_clk or negedge rst_n)
        if (!rst_n) erst_sr <= '0;
        else        erst_sr <= {erst_sr[1:0], 1'b1};
    assign erst_n = erst_sr[2];

    localparam int PW = $clog2(PHY_RST_CYCLES + 1);
    logic [PW-1:0] phy_cnt;
    always_ff @(posedge eth_clk or negedge erst_n) begin
        if (!erst_n) begin
            phy_cnt   <= '0;
            phy_rst_n <= 1'b0;
        end else begin
            if (phy_cnt != PW'(PHY_RST_CYCLES)) phy_cnt <= phy_cnt + 1'b1;
            phy_rst_n <= (phy_cnt == PW'(PHY_RST_CYCLES));
        end
    end
    assign mdc     = 1'b0;
    assign mdio_o  = 1'b0;
    assign mdio_oe = 1'b0;

    logic                  m_tvalid, m_tready, m_tlast;
    logic [7:0]            m_tdata;
    net_pkg::udp_rx_meta_t m_tuser;
    logic                  s_tready, tx_ts_v, tm_tvalid, tm_tlast, ts_tready;
    logic [79:0]           m_tts, tx_ts;
    logic [7:0]            tm_tdata;
    net_pkg::tcp_rx_meta_t tm_tuser;
    net_pkg::stats_t       stats;
    logic [15:0]           tcp_rx, tcp_tx;
    net_stack #(.TCP_EN (0)) u_net (
        .clk (eth_clk), .rst_n (erst_n), .my_mac (MAC), .my_ip (IP), .mc_ip (32'd0), .ts_now (80'd0),
        .rmii_crs_dv, .rmii_rxd, .rmii_tx_en, .rmii_txd,
        .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser, .m_tts,
        .s_tvalid (1'b0), .s_tready, .s_tdata (8'd0), .s_tlast (1'b0), .s_tuser ('0), .s_tsreq (1'b0),
        .tx_ts_v, .tx_ts,
        .tm_tvalid, .tm_tready (1'b1), .tm_tdata, .tm_tlast, .tm_tuser,
        .ts_tvalid (1'b0), .ts_tready, .ts_tdata (8'd0), .ts_tlast (1'b0), .ts_tuser ('0),
        .stats, .tcp_rx, .tcp_tx, .rx_pend (),
        /* verilator lint_off PINCONNECTEMPTY */
        .rx_sof (), .rx_bv (), .rx_bd (), .rx_bn (), .rx_eof (), .rx_fcs_ok (), .rx_len ()   // (the ids/ sniffer's tap)
        /* verilator lint_on PINCONNECTEMPTY */
    );

    logic        w_push, w_full;
    logic [7:0]  w_data;
    logic [15:0] pkts, lost, errs;
    gps_udp #(.PORT (PORT)) u_udp (
        .clk (eth_clk), .rst_n (erst_n), .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser,
        .w_push, .w_data, .w_full, .pkts, .lost, .errs
    );

    // ---- across to the receiver's clock
    logic        f_valid, f_pop;
    logic [7:0]  f_data;
    async_fifo #(.WIDTH (8), .DEPTH (2048)) u_fifo (
        .w_clk (eth_clk), .w_rst_n (erst_n), .w_push, .w_data, .w_full,
        .r_clk (clk), .r_rst_n (rst_n), .r_pop (f_pop), .r_data (f_data), .r_valid (f_valid)
    );

    // the statistics, Gray-coded across (each counts at most once per datagram)
    logic [47:0] st_g, st_s1, st_s2;
    function automatic logic [15:0] g2b(input logic [15:0] gg);
        logic [15:0] b;
        b[15] = gg[15];
        for (int i = 14; i >= 0; i--) b[i] = b[i + 1] ^ gg[i];
        return b;
    endfunction
    always_ff @(posedge eth_clk or negedge erst_n)
        if (!erst_n) st_g <= '0;
        else         st_g <= {pkts ^ (pkts >> 1), lost ^ (lost >> 1), errs ^ (errs >> 1)};
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) {st_s2, st_s1} <= '0;
        else        {st_s2, st_s1} <= {st_s1, st_g};

    // ---- the sample source
    logic        s_valid, s_ready, can_wait;
    logic [7:0]  s_data;
`ifdef GPS_FILE_SRC
    import "DPI-C" function int gps_src_byte();
    logic       fv;
    logic [7:0] fb;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fv <= 1'b0;
            fb <= '0;
        end else if (!fv || s_ready) begin
            automatic int b = gps_src_byte();
            fv <= (b >= 0);
            fb <= 8'(b);
        end
    end
    assign s_valid  = fv;
    assign s_data   = fb;
    assign f_pop    = f_valid;               // the network's samples are thrown away
    assign can_wait = 1'b1;
`else
    // two bytes of register between the FIFO and the receiver: the FIFO's memory read folds
    // into the first (a block RAM read, slow clock-to-out), so the channels start from the second
    logic       rv, rv2;
    logic [7:0] rb, rb2;
    logic       r_take, r2_take;
    assign r2_take = !rv2 || s_ready;
    assign r_take  = !rv || (r2_take && rv);
    assign f_pop   = f_valid && r_take;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rv <= 1'b0; rb <= '0; rv2 <= 1'b0; rb2 <= '0;
        end else begin
            if (r_take) begin
                rv <= f_valid;
                rb <= f_data;
            end
            if (r2_take) begin
                rv2 <= rv;
                rb2 <= rb;
            end
        end
    end
    assign s_valid  = rv2;
    assign s_data   = rb2;
    assign can_wait = 1'b0;
`endif

    gps_core u_core (
        .clk, .rst_n, .stb, .we, .adr (adr[11:0]), .dat_w, .ack, .dat_r,
        .s_valid, .s_data, .s_ready, .src_can_wait (can_wait),
        .src_stat0 ({g2b(st_s2[31:16]), g2b(st_s2[47:32])}), .src_stat1 ({16'd0, g2b(st_s2[15:0])}),
        .locked
    );
endmodule
