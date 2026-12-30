// The hardware network threat detector, all of it but the Ethernet stack: a passive sniffer
// on the RMII receiver's byte stream and a UDP control/alert service on netstack's app ports.
//
//   rmii_rx bytes -> ids_cap (ring + descriptors) -> ids_parse (headers, TCP flow table)
//                 -> ids_match (shift-and over every rule, reporter) -> alerts
//   netstack m_* -> ids_ctl (rule writes, commit, counters)  -> netstack s_* (replies, alerts)
//
// No CPU anywhere. docs/learn/79-network-threat-detector.md, ids/model/ids_model.py (the spec).
module ids_engine #(
    parameter int NPOS = 1024,           // shift-and positions (all rules' characters together)
    parameter int FB   = 8,              // flow table: 2^FB TCP directions
    parameter int NWB  = 2,              // in sets of 2^NWB ways
    parameter int RL   = 14,             // capture ring: 2^RL bytes
    parameter int AF   = 9               // alert FIFO: 2^AF records
)(
    input  logic                     clk,
    input  logic                     rst_n,
    input  logic [47:0]              my_mac,
    // the RMII receiver's bytes (net_stack's tap)
    input  logic                     rx_sof,
    input  logic                     rx_bv,
    input  logic [7:0]               rx_bd,
    input  logic [10:0]              rx_bn,
    input  logic                     rx_eof,
    input  logic                     rx_fcs_ok,
    input  logic [10:0]              rx_len,
    // netstack's UDP app side
    input  logic                     m_tvalid,
    output logic                     m_tready,
    input  logic [7:0]               m_tdata,
    input  logic                     m_tlast,
    input  net_pkg::udp_rx_meta_t    m_tuser,
    output logic                     s_tvalid,
    input  logic                     s_tready,
    output logic [7:0]               s_tdata,
    output logic                     s_tlast,
    output net_pkg::udp_tx_meta_t    s_tuser,
    output logic [ids_pkg::NSTAT-1:0][31:0] stats,
    output logic                     idle,      // nothing waiting anywhere (tests)
    output logic                     alert_pulse
);
    import ids_pkg::*;
    localparam int WB = $clog2(NPOS / 64);

    logic          d_v, d_pop, r_en;
    logic [RL-1:0] d_start, r_addr;
    logic [10:0]   d_len;
    logic [31:0]   d_fno;
    logic [7:0]    r_data;
    ids_cap #(.RL (RL)) u_cap (
        .clk, .rst_n, .my_mac, .sof (rx_sof), .bv (rx_bv), .bd (rx_bd), .bn (rx_bn), .eof (rx_eof),
        .fcs_ok (rx_fcs_ok), .len (rx_len), .ren (r_en), .raddr (r_addr), .rdata (r_data),
        .d_v, .d_start, .d_len, .d_fno, .d_pop,
        .n_frames (stats[S_FRAMES]), .n_drop (stats[S_RING_DROP]), .n_bad (stats[S_BAD_FCS])
    );

    logic          commit_req, commit_go, commit_busy, commit_done;
    logic          p_idle, ctl_empty;
    logic          pkt_start, d_clear, ld_v, b_v, b_first, b_room, m_idle, g_v, a_v;
    pkt_t          pkt;
    logic [WB-1:0] ld_w, st_w;
    logic [63:0]   ld_d, st_d;
    logic [7:0]    b_d;
    logic [31:0]   b_off;
    alert_t        g_d, a_d;
    ids_parse #(.NPOS (NPOS), .FB (FB), .NWB (NWB), .RL (RL)) u_parse (
        .clk, .rst_n, .d_v, .d_start, .d_len, .d_fno, .d_pop, .r_en, .r_addr, .r_data,
        .commit_req (commit_req && ctl_empty), .commit_go, .commit_busy, .commit_done,
        .pkt_start, .pkt, .d_clear, .ld_v, .ld_w, .ld_d, .st_w, .st_d,
        .b_v, .b_d, .b_first, .b_off, .b_room, .m_idle, .p_idle, .g_v, .g_d,
        .n_inspected (stats[S_INSPECTED]), .n_bytes (stats[S_BYTES]), .n_skipped (stats[S_SKIPPED]),
        .n_frag (stats[S_FRAG]), .n_malformed (stats[S_MALFORMED]), .n_gaps (stats[S_GAPS]),
        .n_trimmed (stats[S_TRIMMED]), .n_flows (stats[S_FLOWS]), .n_evict (stats[S_EVICT])
    );

    logic        wr_v;
    logic [31:0] wr_a;
    logic [7:0]  wr_d;
    ids_match #(.NPOS (NPOS)) u_match (
        .clk, .rst_n, .wr_v, .wr_a, .wr_d, .commit (commit_go), .commit_busy,
        .pkt_start, .pkt, .d_clear, .ld_v, .ld_w, .ld_d, .st_w, .st_d,
        .b_v, .b_d, .b_first, .b_off, .b_room, .idle (m_idle), .a_v, .a_d
    );

    /* verilator lint_off UNUSEDSIGNAL */
    logic coll_set;
    /* verilator lint_on UNUSEDSIGNAL */
    ids_ctl #(.AF (AF)) u_ctl (
        .clk, .rst_n, .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser,
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser, .wr_v, .wr_a, .wr_d,
        .commit_req, .commit_done, .a_v, .a_d, .g_v, .g_d, .stats,
        .n_alerts (stats[S_ALERTS]), .n_lost (stats[S_LOST]), .n_dgrams (stats[S_DGRAMS]),
        .n_gen (stats[S_GEN]), .coll_set, .empty (ctl_empty)
    );

    assign idle = !d_v && m_idle && ctl_empty && !commit_req && p_idle;
    assign alert_pulse = a_v || g_v;
endmodule
