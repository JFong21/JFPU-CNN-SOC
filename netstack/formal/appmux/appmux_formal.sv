// Formal harness for net_app_mux, two apps on one stack. The solver plays both apps (each
// keeps its s_* steady while valid, as the stack's contract asks of an app) and the stack
// (s_tready and m_* anything at all). Proved for any number of cycles:
//   p_hold     what the stack sees on s_* stays still while s_tvalid is up and s_tready isn't
//   p_route    a beat the stack takes is exactly one app's beat, the one whose data it saw
//   p_whole    a datagram reaches the stack in one piece: no beat of the other app between
//              its first beat and its last
//   p_tsreq    only app A (PTP) can ask for a transmit timestamp
//   p_rx       a received datagram goes to exactly one app, by port, and its tready is that
//              app's
// Covers: A waiting behind B's datagram, and B waiting behind A's.
module appmux_formal (
    input logic        clk,
    input logic        rst_n,
    input logic        m_tvalid,
    input logic [7:0]  m_tdata,
    input logic        m_tlast,
    input logic [74:0] m_tuser,
    input logic        s_tready,
    input logic        a_m_tready,
    input logic        a_s_tvalid,
    input logic [7:0]  a_s_tdata,
    input logic        a_s_tlast,
    input logic [63:0] a_s_tuser,
    input logic        a_s_tsreq,
    input logic        b_m_tready,
    input logic        b_s_tvalid,
    input logic [7:0]  b_s_tdata,
    input logic        b_s_tlast,
    input logic [63:0] b_s_tuser
);
    import net_pkg::*;
    logic init = 1'b1;
    always @(posedge clk) init <= 1'b0;
    always @(*) if (init) assume (!rst_n);

    logic         m_tready, s_tvalid, s_tlast, s_tsreq, a_m_tvalid, b_m_tvalid, a_s_tready, b_s_tready;
    logic [7:0]   s_tdata;
    udp_tx_meta_t s_tuser;
    net_app_mux dut (
        .clk, .rst_n, .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser (udp_rx_meta_t'(m_tuser)),
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser, .s_tsreq,
        .a_m_tvalid, .a_m_tready, .a_s_tvalid, .a_s_tready, .a_s_tdata, .a_s_tlast,
        .a_s_tuser (udp_tx_meta_t'(a_s_tuser)), .a_s_tsreq,
        .b_m_tvalid, .b_m_tready, .b_s_tvalid, .b_s_tready, .b_s_tdata, .b_s_tlast,
        .b_s_tuser (udp_tx_meta_t'(b_s_tuser))
    );

    // ---- the apps keep their offer still until it's taken --------------------------------------
    logic        a_w, b_w;
    logic [74:0] a_q, b_q;               // {tdata, tlast, tuser, tsreq, 0}
    always_ff @(posedge clk) begin
        a_w <= rst_n && a_s_tvalid && !a_s_tready;
        b_w <= rst_n && b_s_tvalid && !b_s_tready;
        a_q <= {a_s_tdata, a_s_tlast, a_s_tuser, a_s_tsreq, 1'b0};
        b_q <= {b_s_tdata, b_s_tlast, b_s_tuser, 2'b0};
    end
    always @(*) if (!init && rst_n) begin
        if (a_w) assume (a_s_tvalid && {a_s_tdata, a_s_tlast, a_s_tuser, a_s_tsreq, 1'b0} == a_q);
        if (b_w) assume (b_s_tvalid && {b_s_tdata, b_s_tlast, b_s_tuser, 2'b0} == b_q);
    end

    // ---- properties ----------------------------------------------------------------------------
    logic        s_w, beat, in_pkt, pkt_b, to_a;
    logic [74:0] s_q;
    logic [15:0] dport;
    assign dport = udp_rx_meta_t'(m_tuser).dport;
    assign to_a  = dport == 16'd319 || dport == 16'd320 || dport == 16'd1588;
    assign beat  = s_tvalid && s_tready;
    always_ff @(posedge clk) begin
        s_w <= rst_n && s_tvalid && !s_tready;
        s_q <= {s_tdata, s_tlast, s_tuser, s_tsreq, 1'b0};
        if (!rst_n) in_pkt <= 1'b0;
        else if (beat) begin
            in_pkt <= !s_tlast;
            pkt_b  <= b_s_tready;
        end
    end
    always @(*) if (!init && rst_n) begin
        if (s_w) p_hold: assert (s_tvalid && {s_tdata, s_tlast, s_tuser, s_tsreq, 1'b0} == s_q);
        p_route: assert (!(a_s_tready && b_s_tready) &&
                         (!beat || (a_s_tready && a_s_tvalid && s_tdata == a_s_tdata &&
                                    s_tlast == a_s_tlast && s_tuser == a_s_tuser) ||
                                   (b_s_tready && b_s_tvalid && s_tdata == b_s_tdata &&
                                    s_tlast == b_s_tlast && s_tuser == b_s_tuser)) &&
                         (!(a_s_tvalid && a_s_tready) || beat) &&
                         (!(b_s_tvalid && b_s_tready) || beat));
        if (in_pkt && beat) p_whole: assert (b_s_tready == pkt_b);
        p_tsreq: assert (!s_tsreq || (a_s_tsreq && !b_s_tready));
        p_rx: assert (!(a_m_tvalid && b_m_tvalid) && (a_m_tvalid || b_m_tvalid) == m_tvalid &&
                      a_m_tvalid == (m_tvalid && to_a) &&
                      m_tready == (to_a ? a_m_tready : b_m_tready));
        // for the induction: inside a datagram the mux is held on the app it came from
        if (in_pkt) p_own: assert (dut.own && dut.own_b == pkt_b);
    end
    always @(*) if (!init && rst_n) begin
        c_a_waits: cover (in_pkt && pkt_b && a_s_tvalid && beat && s_tlast);
        c_b_waits: cover (in_pkt && !pkt_b && b_s_tvalid && beat && s_tlast);
    end
endmodule
