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
//
// Hardware timestamps (for PTP, docs/learn/11-ptp.md): every received frame is stamped with
// ts_now at its SFD, and a datagram given to the app carries its stamp in m_tts. A datagram
// the app sends with s_tsreq is stamped as its first dibit goes out: tx_ts_v and tx_ts. The
// stamps are taken right at the RMII pins, so the only error is the PHY's own latency and
// the 20 ns clock (see rmii_rx/rmii_tx sfd). ts_now = {seconds[47:0], ns[31:0]}; tie it to 0
// when nothing needs it and synthesis removes the lot.
//
// TCP (TCP_EN = 1): segments to my_ip go to a TCP app on tm_* and the app's segments come back
// on ts_*, in the same style as UDP (net_pkg tcp_rx_meta_t / tcp_tx_meta_t). The stack keeps
// no connection state; tcp_server.sv does. With TCP_EN = 0 a TCP segment is dropped like any
// unknown protocol: tie tm_tready high and ts_tvalid low.
module net_stack #(
    parameter int TCP_EN      = 0,
    parameter int ARP_TIMEOUT = 5_000_000,
    parameter int ARP_TRIES   = 3,
    parameter int MIN_FRAME   = 64,
    parameter int MIN_LEN     = 60
)(
    input  logic                    clk,         // 50 MHz RMII reference clock
    input  logic                    rst_n,
    input  logic [47:0]             my_mac,      // first byte on the wire in [47:40]
    input  logic [31:0]             my_ip,       // 192.168.7.10 = 32'hC0A8_070A
    input  logic [31:0]             mc_ip,       // also take UDP to this multicast group (0: none)
    input  logic [79:0]             ts_now,      // ptp_clock's time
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
    output logic [79:0]             m_tts,       // with m_*: when the datagram's frame arrived
    input  logic                    s_tvalid,
    output logic                    s_tready,
    input  logic [7:0]              s_tdata,
    input  logic                    s_tlast,
    input  net_pkg::udp_tx_meta_t   s_tuser,
    input  logic                    s_tsreq,     // with s_*: timestamp this datagram's frame
    output logic                    tx_ts_v,     // pulse: tx_ts is a timestamped frame's
    output logic [79:0]             tx_ts,
    // TCP app
    output logic                    tm_tvalid,
    input  logic                    tm_tready,
    output logic [7:0]              tm_tdata,
    output logic                    tm_tlast,
    output net_pkg::tcp_rx_meta_t   tm_tuser,
    input  logic                    ts_tvalid,
    output logic                    ts_tready,
    input  logic [7:0]              ts_tdata,
    input  logic                    ts_tlast,
    input  net_pkg::tcp_tx_meta_t   ts_tuser,
    output net_pkg::stats_t         stats,
    output logic [15:0]             tcp_rx,      // segments given to the TCP app
    output logic [15:0]             tcp_tx,      // segments sent for it
    output logic                    rx_pend,     // received frames wait in the buffer for the engine:
                                                 // an app that can choose when to send may let them go first
    output logic                    tx_wire,     // a frame is going out on the wire: a datagram handed
                                                 // over now would, once built, wait for it, and the
                                                 // engine serves no received frame while it waits
    // every received frame's bytes as rmii_rx gives them (whoever it is for), for a passive
    // sniffer beside the stack (ids/): sof, a byte per bv (offset bn), eof with fcs_ok and len
    output logic                    rx_sof,
    output logic                    rx_bv,
    output logic [7:0]              rx_bd,
    output logic [10:0]             rx_bn,
    output logic                    rx_eof,
    output logic                    rx_fcs_ok,
    output logic [10:0]             rx_len
);
    import net_pkg::*;

    logic        sof, bv, eof, fcs_ok, rx_sfd;
    logic [7:0]  bd;
    logic [10:0] bn, rlen;
    rmii_rx #(.MIN_FRAME (MIN_FRAME)) u_rmii_rx (
        .clk, .rst_n, .crs_dv (rmii_crs_dv), .rxd (rmii_rxd),
        .sof, .sfd (rx_sfd), .bv, .bd, .bn, .eof, .fcs_ok, .len (rlen)
    );
    assign {rx_sof, rx_bv, rx_bd, rx_bn, rx_eof, rx_fcs_ok, rx_len} = {sof, bv, bd, bn, eof, fcs_ok, rlen};
    logic [79:0] rx_ts;
    always_ff @(posedge clk) if (rx_sfd) rx_ts <= ts_now;

    logic        rb_we, rel, rel_slot, older, arp_pend, arp_rel;
    desc_t       arp_desc;
    logic [11:0] rb_waddr, rb_raddr;
    logic [7:0]  rb_wdata, rb_rdata;
    logic [1:0]  pend;
    assign rx_pend = pend != 2'b00;
    desc_t [1:0] desc;
    logic [1:0][79:0] slot_ts;
    net_rx #(.TCP_EN (TCP_EN)) u_net_rx (
        .clk, .rst_n, .my_mac, .my_ip, .mc_ip, .rx_ts, .slot_ts,
        .sof, .bv, .bd, .bn, .eof, .fcs_ok, .len (rlen),
        .buf_we (rb_we), .buf_waddr (rb_waddr), .buf_wdata (rb_wdata),
        .pend, .older, .desc, .rel, .rel_slot, .arp_pend, .arp_desc, .arp_rel,
        .rx_ok (stats.rx_ok), .rx_bad (stats.rx_bad), .rx_drop (stats.rx_drop)
    );
    net_ram #(.DEPTH (4096)) u_rx_buf (
        .clk, .we (rb_we), .waddr (rb_waddr), .wdata (rb_wdata), .raddr (rb_raddr), .rdata (rb_rdata)
    );

    logic        tb_we, tx_start, tx_busy, tx_tag, tx_tag_q, tx_sfd;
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
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser, .s_tsreq, .tx_tag,
        .tm_tvalid, .tm_tready, .tm_tdata, .tm_tlast, .tm_tuser,
        .ts_tvalid, .ts_tready, .ts_tdata, .ts_tlast, .ts_tuser, .tcp_rx, .tcp_tx,
        .arp_tx (stats.arp_tx), .icmp_tx (stats.icmp_tx), .udp_rx (stats.udp_rx),
        .udp_tx (stats.udp_tx), .udp_drop (stats.udp_drop)
    );
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)        begin tx_half <= 1'b0; tx_tag_q <= 1'b0; end
        else if (tx_start) begin tx_half <= tb_waddr[11]; tx_tag_q <= tx_tag; end
    // the delivered datagram's slot is the one the engine will release (rel_slot = its job's)
    assign m_tts = slot_ts[rel_slot];
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            tx_ts_v <= 1'b0; tx_ts <= '0;
        end else begin
            tx_ts_v <= tx_sfd && tx_tag_q;
            if (tx_sfd) tx_ts <= ts_now;
        end
    net_ram #(.DEPTH (4096)) u_tx_buf (
        .clk, .we (tb_we), .waddr (tb_waddr), .wdata (tb_wdata), .raddr ({tx_half, tb_raddr}),
        .rdata (tb_rdata)
    );

    assign tx_wire = tx_busy;
    rmii_tx #(.MIN_LEN (MIN_LEN)) u_rmii_tx (
        .clk, .rst_n, .start (tx_start), .len (tx_len), .busy (tx_busy), .sfd (tx_sfd),
        /* verilator lint_off PINCONNECTEMPTY */ .done (), /* verilator lint_on PINCONNECTEMPTY */
        .rd_addr (tb_raddr), .rd_data (tb_rdata), .tx_en (rmii_tx_en), .txd (rmii_txd)
    );
endmodule

