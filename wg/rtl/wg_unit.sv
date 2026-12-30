// The WireGuard build's slot 8 (soc_fabric WG = 1): a WireGuard endpoint on the RMII pins.
//
//   RMII ─► net_stack (netstack/, eth_clk: MAC, ARP, IPv4, ping, UDP) ─► wg_eth_rx ─► FIFO ─┐
//                                                                                           ▼
//   CPU ◄─ Wishbone ─► wg_engine (data plane: AEAD, replay, keypairs, inner ping/UDP echo) ◄┘
//                  └─► x25519_core (the handshake's Diffie-Hellman)
//   RMII ◄─ net_stack ◄─ wg_eth_tx ◄─ FIFO ◄─ wg_engine
//
// The outer stack answers ARP and ping at IP / MAC by itself; every UDP datagram to IP goes to
// the engine, which keeps those to its listen port (51820) and drops the rest.
//
// Address map (byte offsets in the slot):
//   0x0000-0x00FF  engine registers          0x0100-0x01FF  key RAM (write only)
//   0x0200-0x02FF  X25519                    0x0400-0x047F  keypair slots
//   0x0800-0x0FFF  MB_RX (read)              0x1000-0x17FF  MB_TX (read/write)
// X25519: 0x200 + 4i scalar word i (write), 0x220 + 4i u word i (write), 0x240 write: start,
// 0x244 read: busy, 0x260 + 4i out word i (read). Words little-endian as RFC 7748's bytes.
module wg_unit #(
    parameter logic [31:0] IP   = 32'hC0A8_0702,       // 192.168.7.2
    parameter logic [47:0] MAC  = 48'h02_4A_46_50_00_02,
    parameter int          PHY_RST_CYCLES = 1_000_000, // 20 ms of eth_clk: the PHY's reset pulse
    parameter int          ARP_TIMEOUT    = 5_000_000
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        stb,
    input  logic        we,
    /* verilator lint_off UNUSEDSIGNAL */   // adr[31:16]: the bus decodes the slot
    input  logic [31:0] adr,
    /* verilator lint_on UNUSEDSIGNAL */
    input  logic [3:0]  sel,
    input  logic [31:0] dat_w,
    output logic        ack,
    output logic [31:0] dat_r,
    output logic        irq,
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
    input  logic        mdio_i
    /* verilator lint_on UNUSEDSIGNAL */
);
    // ---- eth_clk domain: reset, the PHY's reset pulse, the stack ---------------------------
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
    logic                  s_tvalid, s_tready, s_tlast;
    logic [7:0]            s_tdata;
    net_pkg::udp_tx_meta_t s_tuser;
    /* verilator lint_off UNUSEDSIGNAL */
    logic                  tx_ts_v, tm_tvalid, tm_tlast, ts_tready;
    logic [79:0]           m_tts, tx_ts;
    logic [7:0]            tm_tdata;
    net_pkg::tcp_rx_meta_t tm_tuser;
    net_pkg::stats_t       stats;
    logic [15:0]           tcp_rx, tcp_tx;
    /* verilator lint_on UNUSEDSIGNAL */
    net_stack #(.TCP_EN (0), .ARP_TIMEOUT (ARP_TIMEOUT)) u_net (
        .clk (eth_clk), .rst_n (erst_n), .my_mac (MAC), .my_ip (IP), .mc_ip (32'd0), .ts_now (80'd0),
        .rmii_crs_dv, .rmii_rxd, .rmii_tx_en, .rmii_txd,
        .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser, .m_tts,
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser, .s_tsreq (1'b0),
        .tx_ts_v, .tx_ts,
        .tm_tvalid, .tm_tready (1'b1), .tm_tdata, .tm_tlast, .tm_tuser,
        .ts_tvalid (1'b0), .ts_tready, .ts_tdata (8'd0), .ts_tlast (1'b0), .ts_tuser ('0),
        .stats, .tcp_rx, .tcp_tx, .rx_pend (),
        /* verilator lint_off PINCONNECTEMPTY */
        .rx_sof (), .rx_bv (), .rx_bd (), .rx_bn (), .rx_eof (), .rx_fcs_ok (), .rx_len ()   // (the ids/ sniffer's tap)
        /* verilator lint_on PINCONNECTEMPTY */
    );

    // ---- received datagrams: metadata bytes, then the payload, into the FIFO ---------------
    logic       rw_push, rw_full;
    logic [8:0] rw_data;
    logic       r_in;                     // inside a datagram's payload
    logic [3:0] r_mi;                     // metadata byte
    logic [79:0] r_meta;
    assign r_meta   = {m_tuser.sip, m_tuser.sport, m_tuser.dport, 5'd0, m_tuser.len};
    assign m_tready = r_in && !rw_full;
    assign rw_push  = m_tvalid && !rw_full;
    assign rw_data  = r_in ? {m_tlast, m_tdata} : {1'b0, r_meta[79 - 8*r_mi -: 8]};
    always_ff @(posedge eth_clk or negedge erst_n) begin
        if (!erst_n) begin
            r_in <= 1'b0; r_mi <= '0;
        end else if (m_tvalid && !rw_full) begin
            if (!r_in) begin
                r_mi <= r_mi + 4'd1;
                if (r_mi == 4'd9) begin r_in <= 1'b1; r_mi <= '0; end
            end else if (m_tlast) begin
                r_in <= 1'b0;
            end
        end
    end

    logic       rx_valid, rx_pop;
    logic [8:0] rx_q;
    async_fifo #(.WIDTH (9), .DEPTH (64)) u_rx_fifo (
        .w_clk (eth_clk), .w_rst_n (erst_n), .w_push (rw_push), .w_data (rw_data), .w_full (rw_full),
        .r_clk (clk), .r_rst_n (rst_n), .r_pop (rx_pop), .r_data (rx_q), .r_valid (rx_valid)
    );

    // ---- datagrams to send: the FIFO's metadata bytes into s_tuser, then the payload --------
    logic       tx_push, tx_full, tx_last;
    logic [7:0] tx_data;
    logic       tr_valid, tr_pop;
    logic [8:0] tr_q;
    async_fifo #(.WIDTH (9), .DEPTH (64)) u_tx_fifo (
        .w_clk (clk), .w_rst_n (rst_n), .w_push (tx_push), .w_data ({tx_last, tx_data}), .w_full (tx_full),
        .r_clk (eth_clk), .r_rst_n (erst_n), .r_pop (tr_pop), .r_data (tr_q), .r_valid (tr_valid)
    );
    logic       t_in;
    logic [2:0] t_mi;
    logic [63:0] t_meta;
    assign s_tvalid = t_in && tr_valid;
    assign s_tdata  = tr_q[7:0];
    assign s_tlast  = tr_q[8];
    assign s_tuser  = '{dip: t_meta[63:32], dport: t_meta[31:16], sport: t_meta[15:0]};
    assign tr_pop   = tr_valid && (!t_in || s_tready);
    always_ff @(posedge eth_clk or negedge erst_n) begin
        if (!erst_n) begin
            t_in <= 1'b0; t_mi <= '0; t_meta <= '0;
        end else if (tr_pop) begin
            if (!t_in) begin
                t_meta[63 - 8*t_mi -: 8] <= tr_q[7:0];
                t_mi <= t_mi + 3'd1;
                if (t_mi == 3'd7) t_in <= 1'b1;
            end else if (tr_q[8]) begin
                t_in <= 1'b0;
            end
        end
    end

    // ---- clk domain: the engine and X25519 ---------------------------------------------------
    logic        e_stb, e_ack, x_sel;
    logic [31:0] e_dat;
    assign x_sel = adr[15:8] == 8'h02;
    assign e_stb = stb && adr[15:13] == 3'd0 && !x_sel;
    wg_engine u_engine (
        .clk, .rst_n,
        .rx_valid, .rx_data (rx_q[7:0]), .rx_last (rx_q[8]), .rx_pop,
        .tx_push, .tx_data, .tx_last, .tx_full,
        .stb (e_stb), .we, .adr (adr[12:0]), .sel, .dat_w, .ack (e_ack), .dat_r (e_dat), .irq
    );

    logic [255:0] x_k, x_u, x_out;
    logic         x_start, x_busy, x_done;
    x25519_core u_x25519 (
        .clk, .rst_n, .start (x_start), .scalar (x_k), .u (x_u), .busy (x_busy), .done (x_done),
        .out (x_out)
    );
    assign x_start = stb && we && x_sel && adr[7:2] == 6'h10;
    always_ff @(posedge clk) begin
        if (stb && we && x_sel && adr[7:5] == 3'd0) x_k[32 * adr[4:2] +: 32] <= dat_w;
        if (stb && we && x_sel && adr[7:5] == 3'd1) x_u[32 * adr[4:2] +: 32] <= dat_w;
    end

    // reads: the engine answers its own the next clock; X25519 and anything else from here
    logic        o_ack, o_eng;
    logic [31:0] o_dat;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            o_ack <= 1'b0; o_eng <= 1'b0; o_dat <= '0;
        end else begin
            o_ack <= stb && !e_stb;
            o_eng <= e_stb;
            o_dat <= '0;
            if (x_sel && adr[7:2] == 6'h11) o_dat <= {31'd0, x_busy};
            if (x_sel && adr[7:5] == 3'd3)  o_dat <= x_out[32 * adr[4:2] +: 32];
        end
    end
    assign ack   = o_ack | e_ack;
    assign dat_r = o_eng ? e_dat : o_dat;

    /* verilator lint_off UNUSEDSIGNAL */
    logic x_done_unused;
    assign x_done_unused = x_done;
    /* verilator lint_on UNUSEDSIGNAL */
endmodule
