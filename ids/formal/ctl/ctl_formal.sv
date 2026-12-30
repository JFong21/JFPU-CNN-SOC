// formal/ctl: the UDP side (rtl/ids_ctl.sv) with anything at all coming in (control bytes,
// alerts, commit answers, a stack that takes bytes when it likes): every datagram out keeps its
// addresses and its bytes still while it waits (the stack's rules), an alert datagram is the
// 12-byte header + exactly the count of 24-byte records it says (1..32), a reply is as long as
// its kind, and the records are the alerts pushed, in order, none twice (k-induction).
module ctl_formal #(
    parameter int AF = 2
)(
    input logic                    clk,
    input logic                    m_tvalid, m_tlast,
    input logic [7:0]              m_tdata,
    input net_pkg::udp_rx_meta_t   m_tuser,
    input logic                    s_tready,
    input logic                    commit_done,
    input logic                    a_v, g_v,
    input ids_pkg::alert_t         a_d, g_d,
    input logic [ids_pkg::NSTAT-1:0][31:0] stats
);
    import ids_pkg::*;
    localparam int N = 1 << AF;
    logic rst_n = 1'b0;
    always_ff @(posedge clk) rst_n <= 1'b1;

    logic m_tready, s_tvalid, s_tlast, wr_v, commit_req, coll_set, empty;
    logic [7:0] s_tdata, wr_d;
    logic [31:0] wr_a, n_alerts, n_lost, n_dgrams, n_gen;
    net_pkg::udp_tx_meta_t s_tuser;
    ids_ctl #(.AF (AF)) dut (
        .clk, .rst_n, .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser,
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser, .wr_v, .wr_a, .wr_d,
        .commit_req, .commit_done, .a_v, .a_d, .g_v, .g_d, .stats,
        .n_alerts, .n_lost, .n_dgrams, .n_gen, .coll_set, .empty
    );
    always_comb begin
        assume (!(a_v && g_v));                          // the parser only alerts while the matcher is idle
        if (!commit_req) assume (!commit_done);
        if (!rst_n) assume (!m_tvalid && !a_v && !g_v);
    end

    // ---- the stack's rules on the way out ----
    logic        hold, in_dg;
    logic [7:0]  h_d;
    logic        h_l;
    net_pkg::udp_tx_meta_t h_u;
    logic [10:0] beats;                                  // bytes of the datagram going out so far
    logic        is_alert;
    logic [7:0]  cnt;
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            hold <= 1'b0; in_dg <= 1'b0; beats <= '0; is_alert <= 1'b0; cnt <= '0;
        end else begin
            hold <= s_tvalid && !s_tready;
            h_d <= s_tdata; h_l <= s_tlast;
            if (s_tvalid && s_tready) begin
                if (!in_dg) begin h_u <= s_tuser; is_alert <= dut.ts == 2'd2; end
                if (beats == 11'd3) cnt <= s_tdata;
                in_dg <= !s_tlast;
                beats <= s_tlast ? 11'd0 : beats + 1'b1;
            end
        end
    end
    always_comb if (rst_n) begin
        if (hold) p_hold: assert (s_tvalid && s_tdata == h_d && s_tlast == h_l);
        if (in_dg) p_user: assert (s_tuser == h_u);
        p_in: assert (in_dg == (beats != 0));
        // the byte counter and the transmitter agree (what the induction needs)
        if (dut.ts == 2'd0) p_idle: assert (beats == 0);
        if (dut.ts == 2'd1) p_rep: assert (beats == 11'(dut.tj) && dut.tj < dut.rlen);
        if (dut.ts == 2'd2) p_hdr: assert (beats == 11'(dut.tj) && dut.tj <= 7'd11 &&
                                          dut.tleft == dut.tn && dut.tn >= 6'd1 && dut.tn <= 6'd32 &&
                                          (beats == 0 || is_alert) && (beats <= 11'd3 || cnt == 8'(dut.tn)));
        if (dut.ts == 2'd1) p_rep2: assert (beats == 0 || !is_alert);
        if (dut.ts == 2'd3) p_rec: assert (dut.tj <= 7'd23 && dut.tleft < dut.tn && dut.tn <= 6'd32 &&
                                          beats == 11'd12 + 11'd24 * 11'(dut.tn - 6'd1 - dut.tleft) + 11'(dut.tj) &&
                                          is_alert && cnt == 8'(dut.tn));
        if (dut.ts == 2'd1 || dut.ts == 2'd2) p_kind: assert (!in_dg || is_alert == (dut.ts == 2'd2));
        // an alert datagram's length is its count's; a reply's its kind's
        if (s_tvalid && s_tready && s_tlast && dut.ts == 2'd3) p_len: assert (beats + 1'b1 == 11'd12 + 11'd24 * 11'(cnt));
        if (s_tvalid && s_tlast && dut.ts == 2'd1)
            p_rlen: assert (beats + 1'b1 == (dut.tx_kind == "w" ? 11'd7 : dut.tx_kind == "c" ? 11'd5 :
                                             dut.tx_kind == "s" ? 11'd65 : 11'd2));
        p_fn: assert (dut.fn <= (AF+1)'(N));
        if (dut.ts == 2'd2 || dut.ts == 2'd3) p_have: assert (32'(dut.tleft) <= 32'(dut.fn) && 32'(dut.tn) <= 32'(N));
        p_fw: assert (dut.fw == dut.fr + AF'(dut.fn));
    end

    // ---- the records are the alerts pushed, in order ----
    alert_t      sh [N];
    logic [AF-1:0] sw, sr;
    always_ff @(posedge clk) begin
        if (!rst_n) begin sw <= '0; sr <= '0; end
        else begin
            if (dut.push) begin sh[sw] <= a_v ? a_d : g_d; sw <= sw + 1'b1; end
            if (dut.take) sr <= sr + 1'b1;
        end
    end
    always_comb if (rst_n) begin
        p_sw: assert (sw == dut.fw && sr == dut.fr);
        for (int k = 0; k < N; k++)
            if ((AF+1)'(k) < dut.fn) assert (dut.u_fifo.mem[AF'(dut.fr + AF'(k))] == sh[AF'(dut.fr + AF'(k))]);
        if (dut.take) p_rec_ok: assert (dut.fq == sh[sr]);
    end
    always_comb if (rst_n) cover (s_tvalid && s_tready && s_tlast && dut.ts == 2'd3 && cnt == 8'd1);
endmodule
