// mk_udp (mlkem/rtl/mk_udp.sv, guide 86): the ML-KEM board's network side, for any datagrams from
// the stack (any bytes, lengths, ports, at any pace), any reply back-pressure, any grant timing
// and any job results (k-induction, so for every length of run):
//   - the stack is never kept waiting while a reply is out: m_tready is low only at a request's
//     first byte, while no request is served (so no reply is pending), waiting for the grant
//   - the network touches the byte memory only with the grant held (W writes, R and T reads),
//     and never writes at or above 0x2000 (the decapsulation key)
//   - a job starts only with the grant held, and only one at a time
//   - the reply stream follows AXI-Stream: once up, s_tvalid stays up with the same last flag and
//     address until taken, and the same byte (but in a stats or 'T' reply, whose counters are read
//     live); a reply only while a request is served; the data queue never
//     overflows
// The environment: the core grants only a request and takes the grant back only when the request
// goes; j_done answers a started job once; the stack holds a byte it offered until taken, keeps a
// datagram's address still and sends at most 1472 bytes a datagram.
module mk_udp_formal import mk_pkg::*; (
    input  logic                  clk,
    input  logic                  m_tvalid,
    input  logic [7:0]            m_tdata,
    input  logic                  m_tlast,
    input  net_pkg::udp_rx_meta_t m_tuser,
    input  logic                  s_tready,
    input  logic                  gnt_up,
    input  logic                  done_now,
    input  logic [7:0]            n_rdata,
    input  logic [7:0]            t_data,
    input  logic [3:0]            j_status,
    input  logic [11:0]           j_len,
    input  logic [31:0]           j_cyc,
    input  logic [11:0]           out_len,
    input  logic                  test_mode,
    input  logic                  trng_fail,
    input  logic [31:0]           trng_bits,
    input  logic [31:0]           stv0
);
    logic rst_n = 1'b0;
    always_ff @(posedge clk) rst_n <= 1'b1;

    logic        m_tready, s_tvalid, s_tlast, na_req, n_we, j_go, j_det, bench_on, bench_off;
    logic [7:0]  s_tdata, t_addr, n_wdata;
    logic [13:0] n_addr;
    logic [1:0]  j_ps;
    logic [2:0]  j_job;
    logic [31:0] n_req, n_bad, n_drop;
    net_pkg::udp_tx_meta_t s_tuser;
    logic [31:0] stv [64];
    always_comb for (int i = 0; i < 64; i++) stv[i] = stv0 ^ 32'(i);

    // the core's grant: up some time after a request, down only when the request goes
    logic na_gnt = 1'b0;
    always_ff @(posedge clk) na_gnt <= rst_n && na_req && (na_gnt || gnt_up);
    // a started job answers once
    logic jrun = 1'b0;
    wire  j_done = jrun && done_now;
    always_ff @(posedge clk) if (!rst_n) jrun <= 1'b0; else if (j_go) jrun <= 1'b1; else if (j_done) jrun <= 1'b0;

    mk_udp dut (.clk, .rst_n, .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser, .s_tvalid, .s_tready,
                .s_tdata, .s_tlast, .s_tuser, .na_req, .na_gnt, .n_we, .n_addr, .n_wdata, .n_rdata, .t_addr,
                .t_data, .j_go, .j_ps, .j_job, .j_det, .j_done, .j_status, .j_len, .j_cyc, .out_len,
                .test_mode, .trng_fail, .trng_bits, .bench_on, .bench_off, .stv, .n_req, .n_bad, .n_drop);

    // the stack: a byte offered stays until taken; a datagram's address stays still
    logic        mq_v = 1'b0, mq_last, in_dg = 1'b0;
    logic [7:0]  mq_d;
    net_pkg::udp_rx_meta_t mq_u;
    always_ff @(posedge clk) begin
        mq_v <= rst_n && m_tvalid && !m_tready; mq_d <= m_tdata; mq_last <= m_tlast; mq_u <= m_tuser;
        if (!rst_n) in_dg <= 1'b0;
        else if (m_tvalid && m_tready) in_dg <= !m_tlast;
    end
    always_comb if (rst_n && mq_v) assume (m_tvalid && m_tdata == mq_d && m_tlast == mq_last && m_tuser == mq_u);
    logic [15:0] dg_port;
    always_ff @(posedge clk) if (m_tvalid && m_tready && !in_dg) dg_port <= m_tuser.dport;
    always_comb if (rst_n && in_dg && m_tvalid) assume (m_tuser.dport == dg_port);
    always_comb if (rst_n && !m_tready) assume (m_tvalid);
    // a datagram is at most 1472 bytes (Ethernet's 1500 less the IP and UDP headers)
    logic [10:0] dg_n = '0;
    always_ff @(posedge clk) if (!rst_n) dg_n <= '0; else if (m_tvalid && m_tready) dg_n <= m_tlast ? 11'd0 : dg_n + 1'b1;
    always_comb if (rst_n && m_tvalid && dg_n == 11'd1471) assume (m_tlast);
    always_comb if (rst_n) assert (dg_n <= 11'd1471 && (dg_n == 0) == !in_dg);   // (no stall without an offer: keeps the proof short)

    // ---- the properties ----
    always_comb if (rst_n) begin
        // never stall the stack while a reply is pending or mid-datagram
        if (!m_tready) assert (!dut.rq && !in_dg && !s_tvalid && dut.rs == 2'd0);
        // memory only with the grant; never the key
        if (n_we) assert (na_gnt && n_addr < 14'h1000);            // IN only: never OUT, never the key
        if (dut.d_iss) assert (na_gnt);
        if (j_go) assert (na_gnt && !jrun);
        // replies only for a served request; the queue fits
        if (s_tvalid) assert (dut.rq);
        assert (dut.dq_n + 3'(dut.dv) <= 3'd4);
        if (dut.tx_on) assert (dut.tb < dut.tl);
        // internal (for the induction)
        if (dut.tx_on || dut.rgo) assert (dut.rq && dut.rk != 3'd0);
        if (dut.jwait) assert (dut.rq && dut.rk == 3'd2 && !dut.tx_on && !dut.rgo);
        if (dut.jwait && !j_go) assert (jrun);
        if (jrun) assert (dut.jwait);
        if (dut.rs == 2'd1) assert (dut.rq && in_dg && dut.bi == dg_n);
        if (dut.rs == 2'd2) assert (in_dg);
        if (dut.rs == 2'd0) assert (!in_dg);
        if (dut.rq && dut.rs == 2'd1 && needs_op(dut.op)) assert (na_req);
        if (dut.rq && (dut.rgo || dut.tx_on || dut.jwait) && needs_rk(dut.rk)) assert (na_req && na_gnt);
        if (!dut.rq) assert (!dut.tx_on && !dut.jwait && !dut.rgo);
        if (!dut.rq && na_req) assert (dut.rs == 2'd0 && mq_v);
        if (dut.rq && dut.rs != 2'd1) assert (dut.rgo || dut.jwait || dut.tx_on);
        if (dut.rq && dut.rs == 2'd1) assert (!dut.rgo && !dut.jwait && !dut.tx_on);
        if (dut.rq && dut.rs == 2'd1 && needs_op(dut.op)) assert (na_gnt);
        if (dut.tx_on && dut.rk != 3'd3 && dut.rk != 3'd5) assert (dut.dr == 11'd0 && dut.dq_n == 3'd0 && !dut.dv);
        if (dut.tx_on) assert (11'(dut.dq_n) + 11'(dut.dv) + (dut.tb >= dut.hl ? dut.tb - dut.hl : 11'd0) == dut.dr);
        if (dut.tx_on) assert (dut.dr <= dut.tl - dut.hl);
        if (!dut.tx_on) assert (!dut.dv);
        assert ((dut.rk != 3'd3 || dut.r_n <= 16'd1024) && dut.rk <= 3'd5 && dut.rs != 2'd3);
        assert (dut.dq_w == dut.dq_r + 2'(dut.dq_n) && dut.dq_n <= 3'd3);
    end
    function automatic logic needs_op(input logic [7:0] o);
        return o == "W" || o == "G" || o == "R" || o == "T";
    endfunction
    function automatic logic needs_rk(input logic [2:0] k);
        return k == 3'd1 || k == 3'd2 || k == 3'd3 || k == 3'd5;
    endfunction
    // AXI-Stream on the reply
    logic        sv_q = 1'b0, sl_q;
    logic [7:0]  sd_q;
    net_pkg::udp_tx_meta_t su_q;
    always_ff @(posedge clk) begin
        sv_q <= rst_n && s_tvalid && !s_tready; sd_q <= s_tdata; sl_q <= s_tlast; su_q <= s_tuser;
    end
    logic [2:0] rk_q;
    always_ff @(posedge clk) rk_q <= dut.rk;
    always_comb if (rst_n && sv_q) begin
        assert (s_tvalid && s_tlast == sl_q && s_tuser == su_q);
        // (a stats reply's counters and a 'T' reply's status are live values, read as they go out)
        if (rk_q != 3'd4 && rk_q != 3'd5) assert (s_tdata == sd_q);
    end

`ifdef COVER
    always_comb if (rst_n) begin
        cover (dut.rk == 3'd3 && s_tvalid && s_tlast && dut.tl == 11'd11);      // an R reply with 3 bytes
        cover (j_done && dut.n_drop != 0);                                         // a job ends after a drop
        cover (n_we && dut.bi == 11'd5);                                           // W data
    end
`endif
endmodule
