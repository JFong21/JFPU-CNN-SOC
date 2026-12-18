// A UDP/IP stack in hardware, no CPU: RMII MAC with FCS, ARP (answers, asks, caches),
// IPv4, ICMP echo (ping) and UDP in both directions, all on the PHY's 50 MHz clock.
//
//   RMII RX -> rmii_rx -> net_rx -> RX buffer (2 x 2 KB) -> net_engine -> m_* (to the app)
//                         (parse,                              |   ^
//                          checksums)                          v   s_* (from the app)
//   RMII TX <- rmii_tx <- TX buffer (2 x 2 KB) <---------------+
//
// The app sees bytes as AXI-Stream (tvalid/tready/tdata/tlast) with the IPs and ports in
// tuser. See docs/learn/07-the-rtl.md for a walk through every block.
module net_stack #(
    parameter int ARP_TIMEOUT = 5_000_000,
    parameter int ARP_TRIES   = 3,
    parameter int MIN_FRAME   = 64,
    parameter int MIN_LEN     = 60
)(
    input  logic                    clk,         // 50 MHz RMII reference clock
    input  logic                    rst_n,
    input  logic [47:0]             my_mac,      // first byte on the wire in [47:40]
    input  logic [31:0]             my_ip,       // 192.168.7.10 = 32'hC0A8_070A
    // RMII
    input  logic                    rmii_crs_dv,
    input  logic [1:0]              rmii_rxd,
    output logic                    rmii_tx_en,
    output logic [1:0]              rmii_txd,
    // app
    output logic                    m_tvalid,
    input  logic                    m_tready,
    output logic [7:0]              m_tdata,
    output logic                    m_tlast,
    output net_pkg::udp_rx_meta_t   m_tuser,
    input  logic                    s_tvalid,
    output logic                    s_tready,
    input  logic [7:0]              s_tdata,
    input  logic                    s_tlast,
    input  net_pkg::udp_tx_meta_t   s_tuser,
    output net_pkg::stats_t         stats
);
    import net_pkg::*;

    logic        sof, bv, eof, fcs_ok;
    logic [7:0]  bd;
    logic [10:0] bn, rlen;
    rmii_rx #(.MIN_FRAME (MIN_FRAME)) u_rmii_rx (
        .clk, .rst_n, .crs_dv (rmii_crs_dv), .rxd (rmii_rxd),
        .sof, .bv, .bd, .bn, .eof, .fcs_ok, .len (rlen)
    );

    logic        rb_we, rel, rel_slot, older, arp_pend, arp_rel;
    desc_t       arp_desc;
    logic [11:0] rb_waddr, rb_raddr;
    logic [7:0]  rb_wdata, rb_rdata;
    logic [1:0]  pend;
    desc_t [1:0] desc;
    net_rx u_net_rx (
        .clk, .rst_n, .my_mac, .my_ip,
        .sof, .bv, .bd, .bn, .eof, .fcs_ok, .len (rlen),
        .buf_we (rb_we), .buf_waddr (rb_waddr), .buf_wdata (rb_wdata),
        .pend, .older, .desc, .rel, .rel_slot, .arp_pend, .arp_desc, .arp_rel,
        .rx_ok (stats.rx_ok), .rx_bad (stats.rx_bad), .rx_drop (stats.rx_drop)
    );
    net_ram #(.DEPTH (4096)) u_rx_buf (
        .clk, .we (rb_we), .waddr (rb_waddr), .wdata (rb_wdata), .raddr (rb_raddr), .rdata (rb_rdata)
    );

    logic        tb_we, tx_start, tx_busy;
    logic [11:0] tb_waddr;
    logic [10:0] tb_raddr, tx_len;
    logic        tx_half;                // the half rmii_tx is sending: the engine's at start
    logic [7:0]  tb_wdata, tb_rdata;
    net_engine #(.ARP_TIMEOUT (ARP_TIMEOUT), .ARP_TRIES (ARP_TRIES)) u_engine (
        .clk, .rst_n, .my_mac, .my_ip,
        .pend, .older, .desc, .rel, .rel_slot, .arp_pend, .arp_desc, .arp_rel,
        .rb_addr (rb_raddr), .rb_data (rb_rdata),
        .tb_we, .tb_addr (tb_waddr), .tb_data (tb_wdata),
        .tx_start, .tx_len, .tx_busy,
        .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser,
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser,
        .arp_tx (stats.arp_tx), .icmp_tx (stats.icmp_tx), .udp_rx (stats.udp_rx),
        .udp_tx (stats.udp_tx), .udp_drop (stats.udp_drop)
    );
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)        tx_half <= 1'b0;
        else if (tx_start) tx_half <= tb_waddr[11];
    net_ram #(.DEPTH (4096)) u_tx_buf (
        .clk, .we (tb_we), .waddr (tb_waddr), .wdata (tb_wdata), .raddr ({tx_half, tb_raddr}),
        .rdata (tb_rdata)
    );

    rmii_tx #(.MIN_LEN (MIN_LEN)) u_rmii_tx (
        .clk, .rst_n, .start (tx_start), .len (tx_len), .busy (tx_busy),
        /* verilator lint_off PINCONNECTEMPTY */ .done (), /* verilator lint_on PINCONNECTEMPTY */
        .rd_addr (tb_raddr), .rd_data (tb_rdata), .tx_en (rmii_tx_en), .txd (rmii_txd)
    );
endmodule

