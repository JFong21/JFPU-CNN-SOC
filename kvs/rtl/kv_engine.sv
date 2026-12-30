// The hardware memcached server: everything between the UDP stack and DDR2.
//
//   stack m_* -> kv_rx (2 request slots) -> kv_cmd (text protocol) -> kv_tx (2 answer halves) -> stack s_*
//                                             |  ^
//                                             v  |  one operation at a time
//                                           kv_store -> ddr_bridge command port -> MIG -> DDR2
//
// and the stats counters. now_s is memcached's "current time" in seconds (the top counts it;
// it starts at 2, like memcached's process_started trick, see kv_model.KVS).
module kv_engine #(
    parameter int HB     = 20,
    parameter int PW     = 16,
    parameter int NPAGES = 112,
    parameter int SWEEP  = 16
)(
    input  logic                   clk,
    input  logic                   rst_n,
    input  logic [31:0]            now_s,
    // the stack's UDP side
    input  logic                   m_tvalid,
    output logic                   m_tready,
    input  logic [7:0]             m_tdata,
    input  logic                   m_tlast,
    input  net_pkg::udp_rx_meta_t  m_tuser,
    output logic                   s_tvalid,
    input  logic                   s_tready,
    output logic [7:0]             s_tdata,
    output logic                   s_tlast,
    output net_pkg::udp_tx_meta_t  s_tuser,
    input  logic                   rx_pend,
    input  logic                   tx_wire,
    // ddr_bridge
    input  logic                   calib,
    output logic                   c_valid,
    input  logic                   c_ready,
    output logic                   c_we,
    output logic [22:0]            c_addr,
    output logic [127:0]           c_wdata,
    output logic [15:0]            c_wbe,
    input  logic                   r_valid,
    input  logic [127:0]           r_data,
    // status
    output logic                   ready,       // index cleared, serving
    output logic                   busy,        // a request is being worked on or answered
    output logic [15:0]            n_req,       // requests taken (wraps)
    output logic [15:0]            n_sent,      // datagrams sent (wraps)
    output logic [kv_pkg::NCTR-1:0][31:0] stats // the counters (kv_pkg::ctr_t order)
);
    import kv_pkg::*;

    logic        rq_full, rq_done, ev_drop;
    logic [10:0] rq_len, rq_raddr;
    logic [15:0] rq_id, rq_sport;
    logic [31:0] rq_sip;
    logic [7:0]  rq_rdata;
    logic        rs_free, rs_we, rs_commit, ev_sent, cmd_idle;
    logic [13:0] rs_waddr, rs_len;
    logic [7:0]  rs_wdata;

    kv_rx u_rx (
        .clk, .rst_n, .m_tvalid, .m_tready, .m_tdata, .m_tlast, .m_tuser,
        .rq_full, .rq_len, .rq_id, .rq_sip, .rq_sport, .rq_done, .rq_raddr, .rq_rdata, .ev_drop
    );

    kv_tx u_tx (
        .clk, .rst_n, .rs_free, .rs_we, .rs_waddr, .rs_wdata, .rs_commit, .rs_len,
        .rs_id (rq_id), .rs_dip (rq_sip), .rs_dport (rq_sport),
        .s_tvalid, .s_tready, .s_tdata, .s_tlast, .s_tuser, .rx_pend, .tx_wire, .ev_sent
    );

    // kv_cmd <-> kv_store
    logic        op_v, st_done, st_busy, hit, oom, val_v, val_rdy;
    op_t         op;
    logic [7:0]  klen, w_ref, it_ref, val_d, pages_used;
    logic [31:0] ha, hb, w_exptime, w_flags, it_exptime, it_flags;
    logic [3:0]  kb_row;
    logic [6:0]  bb_row;
    logic [127:0] kb_q, bb_q;
    logic [11:0] size;
    logic [22:0] protect, addr, it_addr, alloc_addr;
    logic [63:0] w_cas, it_cas, flush_cas;
    logic [15:0] w_vlen, it_vlen;
    logic        ev_curr_inc, ev_curr_dec, ev_total, ev_evict, ev_reclaim, ev_conflict;
    logic        ev_expired, ev_flushed;
    logic [NCTR-1:0]       ev;
    logic [NCTR-1:0][31:0] ctr;

    kv_cmd #(.HB(HB), .PW(PW), .NPAGES(NPAGES)) u_cmd (
        .clk, .rst_n, .now_s, .store_ready (ready),
        .rq_full, .rq_len, .rq_done, .rq_raddr, .rq_rdata,
        .rs_free, .rs_we, .rs_waddr, .rs_wdata, .rs_commit, .rs_len,
        .op_v, .op, .st_done, .klen, .ha, .hb, .kb_row, .kb_q, .size, .protect, .addr,
        .w_exptime, .w_flags, .w_cas, .w_vlen, .w_ref, .bb_row, .bb_q, .flush_cas,
        .hit, .oom, .it_addr, .alloc_addr, .it_exptime, .it_flags, .it_cas, .it_vlen, .it_ref,
        .val_v, .val_d, .val_rdy, .ev, .ctr, .pages_used, .idle (cmd_idle)
    );
    assign busy = !cmd_idle || rq_full || !rs_free || s_tvalid || u_tx.full != 2'b00;

    kv_store #(.HB(HB), .PW(PW), .NPAGES(NPAGES), .SWEEP(SWEEP)) u_store (
        .clk, .rst_n, .calib, .ready, .op_v, .op, .busy (st_busy), .done (st_done),
        .klen, .ha, .hb, .kb_row, .kb_q, .size, .protect, .addr,
        .w_exptime, .w_flags, .w_cas, .w_vlen, .w_ref, .bb_row, .bb_q, .now_s, .flush_cas,
        .hit, .oom, .it_addr, .alloc_addr, .it_exptime, .it_flags, .it_cas, .it_vlen, .it_ref,
        .val_v, .val_d, .val_rdy,
        .ev_curr_inc, .ev_curr_dec, .ev_total, .ev_evict, .ev_reclaim, .ev_conflict,
        .ev_expired, .ev_flushed, .pages_used,
        .c_valid, .c_ready, .c_we, .c_addr, .c_wdata, .c_wbe, .r_valid, .r_data
    );

    assign stats = ctr;
    // the stats counters (32 bits, wrapping, like memcached's own on the wire)
    logic [NCTR-1:0] inc;
    always_comb begin
        for (int i = 0; i < NCTR; i++) begin
            inc[i] = ev[i];
            case (5'(i))
                C_CURR_ITEMS:   inc[i] = 1'b0;
                C_TOTAL_ITEMS:  inc[i] = ev_total;
                C_GET_EXPIRED:  inc[i] = ev_expired;
                C_GET_FLUSHED:  inc[i] = ev_flushed;
                C_EVICTIONS:    inc[i] = ev_evict;
                C_RECLAIMED:    inc[i] = ev_reclaim;
                C_CONFLICT_EVICTIONS: inc[i] = ev_conflict;
                C_RX_DROPPED:   inc[i] = ev_drop;
                default: ;
            endcase
        end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ctr <= '0; n_req <= '0; n_sent <= '0;
        end else begin
            for (int i = 0; i < NCTR; i++) if (inc[i]) ctr[i] <= ctr[i] + 32'd1;
            ctr[C_CURR_ITEMS] <= ctr[C_CURR_ITEMS] + 32'(ev_curr_inc) - 32'(ev_curr_dec);
            if (rq_done) n_req <= n_req + 1'b1;
            if (ev_sent) n_sent <= n_sent + 1'b1;
        end
    end
endmodule
