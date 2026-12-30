// The parser: takes captured frames from the ring (ids_cap), finds the TCP or UDP payload,
// keeps each TCP direction's stream state in the flow table and feeds the payload bytes to the
// matcher (ids_match). One frame at a time, 1 byte per clock:
//
//   IDLE -> HDR (read the headers, up to the TCP flags) -> CLS (classify, count)
//     UDP: fresh state, scan the payload
//     TCP: FLOW (look the 4-tuple up: hit, new or evict; in order, retransmit or hole)
//          -> GAP alert? -> LOAD the saved state (NPOS/64 words) or start fresh -> SCAN
//          -> DRAIN (matcher done) -> STORE the state back (or drop the entry on FIN/RST)
//   -> DONE (free the frame)
//
// A commit (ids_ctl) waits in IDLE until no frame is waiting and the matcher is idle; then the
// matcher swaps rule banks and every flow is forgotten (its match bits mean nothing under the
// new rules). The model, ids_model.py IDS.frame/tcp/scan, is the spec for every decision here.
module ids_parse #(
    parameter int NPOS = 1024,
    parameter int FB   = 8,              // flow table: 2^FB entries
    parameter int RL   = 14
)(
    input  logic                clk,
    input  logic                rst_n,
    // frames
    input  logic                d_v,
    input  logic [RL-1:0]       d_start,
    input  logic [10:0]         d_len,
    input  logic [31:0]         d_fno,
    output logic                d_pop,          // (while in DONE: the next clock sees the next frame)
    output logic                r_en,
    output logic [RL-1:0]       r_addr,
    input  logic [7:0]          r_data,
    // commit
    input  logic                commit_req,
    output logic                commit_go,      // pulse: the matcher swaps banks now
    input  logic                commit_busy,
    output logic                commit_done,    // pulse: swapped, flows forgotten
    // matcher
    output logic                pkt_start,
    output ids_pkg::pkt_t       pkt,
    output logic                d_clear,
    output logic                ld_v,
    output logic [$clog2(NPOS/64)-1:0] ld_w,
    output logic [63:0]         ld_d,
    output logic [$clog2(NPOS/64)-1:0] st_w,
    input  logic [63:0]         st_d,
    output logic                b_v,            // straight from the ring: 1 clock after r_en
    output logic [7:0]          b_d,
    output logic                b_first,
    output logic [31:0]         b_off,
    input  logic                b_room,
    input  logic                m_idle,
    output logic                p_idle,         // waiting for a frame
    // a gap alert
    output logic                g_v,
    output ids_pkg::alert_t     g_d,
    // counters
    output logic [31:0]         n_inspected, n_bytes, n_skipped, n_frag, n_malformed,
    output logic [31:0]         n_gaps, n_trimmed, n_flows, n_evict
);
    import ids_pkg::*;
    localparam int NW = NPOS / 64;
    localparam int WB = $clog2(NW);

    typedef enum logic [3:0] {IDLE, CWAIT, HDR, CLS, FLOW, GAP, LOAD, SCAN, DRAIN, STORE, DONE} st_t;
    st_t st;

    // ---- header bytes as they come back from the ring ---------------------------------------------
    logic [7:0]  ri;                     // next byte to read
    logic        q_v;                    // r_data is byte qi
    logic [7:0]  qi;
    logic [7:0]  hdr_end;                // bytes needed
    logic [7:0]  et_hi, o, l4;
    logic        vlan, ipv4;
    logic [3:0]  ver, ihl, doff;
    logic [15:0] tot;
    logic [13:0] frag;                   // MF and the offset (the top two flag bits don't matter)
    logic [7:0]  proto;
    logic [2:0]  flags;                  // RST SYN FIN
    logic [31:0] sip, dip, seq;
    logic [15:0] sport, dport;

    // ---- the flow table ------------------------------------------------------------------------------------
    logic [(1 << FB)-1:0] fvalid;
    logic [FB-1:0]        h;
    flow_t                fm_q, fm_w;
    logic                 fm_we, fm_re;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [167:0]         fm_rd;          // (the top bits are padding)
    logic [31:0]          hx;             // (FB bits used)
    /* verilator lint_on UNUSEDSIGNAL */
    ids_ram #(.W (168), .DEPTH (1 << FB)) u_meta (
        .clk, .we ({21{fm_we}}), .waddr (h), .wdata (168'(fm_w)), .ren (fm_re), .raddr (h),
        .rdata (fm_rd)
    );
    assign fm_q = flow_t'(fm_rd[$bits(flow_t)-1:0]);
    logic          dr_re, dr_q, dr_we;
    logic [WB-1:0] dw, dw_q;
    logic [63:0]   dr_d;
    ids_ram #(.W (64), .DEPTH ((1 << FB) * NW)) u_dstate (
        .clk, .we ({8{dr_we}}), .waddr ({h, dw}), .wdata (st_d), .ren (dr_re), .raddr ({h, dw}),
        .rdata (dr_d)
    );
    assign st_w = dw;
    assign ld_v = dr_q;
    assign ld_w = dw_q;
    assign ld_d = dr_d;

    // ---- the packet's decisions ------------------------------------------------------------------------------
    logic [11:0] pay;                    // byte offset of the payload in the frame
    logic [10:0] plen, skip;
    logic        syn, fin, rst, is_tcp;
    logic [31:0] s0, e_nxt, e_base, n_nxt;
    logic        e_anch;
    // the current packet's scan
    logic [RL-1:0] sa;                   // ring address of the next payload byte to read
    logic [10:0]   left;                 // payload bytes still to read
    logic [31:0]   so;                   // stream offset of the next byte read
    logic          s_anch;
    logic          sq_v;                 // a payload byte comes back from the ring now
    logic [31:0]   sq_o;

    // combinational helpers for CLS / FLOW
    logic [11:0] c_end, c_pay_t, c_pay_u;
    assign c_end   = 12'(o) + 12'(tot);
    assign c_pay_t = 12'(l4) + {6'd0, doff, 2'b00};
    assign c_pay_u = 12'(l4) + 12'd8;
    assign hx = flow_hash32(sip, dip, sport, dport);
    logic        f_hit, f_init, f_gap;
    logic [31:0] f_s0, f_nxt, f_base, f_delta, f_neg;
    logic        f_anch;
    always_comb begin
        f_hit   = fvalid[h] && fm_q.sip == sip && fm_q.dip == dip && fm_q.sport == sport && fm_q.dport == dport;
        f_init  = syn || !f_hit;
        f_s0    = seq + 32'(syn);
        f_nxt   = f_init ? f_s0 : fm_q.nxt;
        f_base  = f_init ? f_s0 : fm_q.base;
        f_anch  = f_init ? syn : fm_q.anch;
        f_delta = f_s0 - f_nxt;
        f_neg   = -f_delta;
        f_gap   = plen != '0 && f_delta != '0 && !f_delta[31];
    end

    // payload bytes back from the ring go to the matcher
    assign b_v     = sq_v;
    assign b_d     = r_data;
    assign b_off   = sq_o;
    assign b_first = s_anch && sq_o == '0;
    assign d_pop   = st == DONE;
    assign p_idle  = st == IDLE;
    assign r_addr = st == SCAN ? sa : d_start + RL'(ri);
    assign r_en   = (st == HDR && ri < hdr_end) || (st == SCAN && left != '0 && b_room);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= IDLE; ri <= '0; q_v <= 1'b0; qi <= '0; hdr_end <= '0; et_hi <= '0; o <= '0; l4 <= '0;
            vlan <= 1'b0; ipv4 <= 1'b0; ver <= '0; ihl <= '0; doff <= '0; tot <= '0; frag <= '0;
            proto <= '0; flags <= '0; sip <= '0; dip <= '0; seq <= '0; sport <= '0; dport <= '0;
            fvalid <= '0; h <= '0; fm_w <= '0; fm_we <= 1'b0; fm_re <= 1'b0;
            dr_re <= 1'b0; dr_q <= 1'b0; dr_we <= 1'b0; dw <= '0; dw_q <= '0;
            pay <= '0; plen <= '0; skip <= '0; syn <= 1'b0; fin <= 1'b0; rst <= 1'b0;
            is_tcp <= 1'b0; s0 <= '0; e_nxt <= '0; e_base <= '0; n_nxt <= '0; e_anch <= 1'b0;
            sa <= '0; left <= '0; so <= '0; s_anch <= 1'b0; sq_v <= 1'b0; sq_o <= '0;
            commit_go <= 1'b0; commit_done <= 1'b0; pkt_start <= 1'b0; pkt <= '0;
            d_clear <= 1'b0; g_v <= 1'b0; g_d <= '0;
            n_inspected <= '0; n_bytes <= '0; n_skipped <= '0; n_frag <= '0; n_malformed <= '0;
            n_gaps <= '0; n_trimmed <= '0; n_flows <= '0; n_evict <= '0;
        end else begin
            commit_go <= 1'b0; commit_done <= 1'b0; pkt_start <= 1'b0; d_clear <= 1'b0;
            g_v <= 1'b0; fm_we <= 1'b0; fm_re <= 1'b0; dr_we <= 1'b0;
            dr_q <= dr_re; dw_q <= dw;
            q_v <= r_en && st == HDR;
            qi  <= ri;
            sq_v <= r_en && st == SCAN;
            sq_o <= so;

            case (st)
                IDLE: begin
                    if (commit_req && !commit_done && !d_v && m_idle) begin   // (the request drops a clock after done)
                        commit_go <= 1'b1;
                        st <= CWAIT;
                    end else if (d_v) begin
                        ri <= '0; hdr_end <= 8'd255; vlan <= 1'b0; l4 <= 8'd255; o <= 8'd14;
                        st <= HDR;
                    end
                end
                CWAIT: if (!commit_busy && !commit_go) begin
                    fvalid <= '0;
                    commit_done <= 1'b1;
                    st <= IDLE;
                end
                HDR: begin
                    if (r_en) ri <= ri + 1'b1;
                    if (q_v) begin
                        if (qi == 8'd12 || (vlan && qi == 8'd16)) et_hi <= r_data;
                        if (qi == 8'd13 || (vlan && qi == 8'd17)) begin
                            ipv4 <= {et_hi, r_data} == 16'h0800;
                            if (qi == 8'd13 && {et_hi, r_data} == 16'h8100) begin vlan <= 1'b1; o <= 8'd18; end
                            else if ({et_hi, r_data} != 16'h0800) hdr_end <= qi + 1'b1;
                        end
                        if (qi == o) begin
                            ver <= r_data[7:4]; ihl <= r_data[3:0];
                            l4 <= o + {2'b0, r_data[3:0], 2'b00};
                            hdr_end <= o + {2'b0, r_data[3:0], 2'b00} + 8'd14;
                        end
                        if (qi == o + 8'd2)  tot[15:8]  <= r_data;
                        if (qi == o + 8'd3)  tot[7:0]   <= r_data;
                        if (qi == o + 8'd6)  frag[13:8] <= r_data[5:0];
                        if (qi == o + 8'd7)  frag[7:0]  <= r_data;
                        if (qi == o + 8'd9)  proto      <= r_data;
                        if (qi >= o + 8'd12 && qi < o + 8'd16) sip <= {sip[23:0], r_data};
                        if (qi >= o + 8'd16 && qi < o + 8'd20) dip <= {dip[23:0], r_data};
                        if (qi == l4 || qi == l4 + 8'd1) sport <= {sport[7:0], r_data};
                        if (qi == l4 + 8'd2 || qi == l4 + 8'd3) dport <= {dport[7:0], r_data};
                        if (qi >= l4 + 8'd4 && qi < l4 + 8'd8) seq <= {seq[23:0], r_data};
                        if (qi == l4 + 8'd12) doff <= r_data[7:4];
                        if (qi == l4 + 8'd13) flags <= r_data[2:0];
                        if (qi + 8'd1 >= hdr_end) st <= CLS;
                    end
                end
                CLS: begin
                    // the order of these checks is the model's
                    is_tcp <= proto == 8'd6;
                    syn <= flags[1]; fin <= flags[0]; rst <= flags[2];
                    h <= FB'(hx);
                    pkt <= '{sip: sip, dip: dip, sport: sport, dport: dport, proto: proto, fno: d_fno};
                    st <= DONE;
                    if (!ipv4) n_skipped <= n_skipped + 1'b1;
                    else if (ver != 4'd4 || ihl < 4'd5 || tot < {10'd0, ihl, 2'b00} || c_end > 12'(d_len))
                        n_malformed <= n_malformed + 1'b1;
                    else if (proto != 8'd6 && proto != 8'd17) n_skipped <= n_skipped + 1'b1;
                    else if (frag[13:0] != '0) n_frag <= n_frag + 1'b1;
                    else if (proto == 8'd17) begin
                        if (tot < {10'd0, ihl, 2'b00} + 16'd8) n_malformed <= n_malformed + 1'b1;
                        else begin
                            n_inspected <= n_inspected + 1'b1;
                            pay <= c_pay_u; plen <= 11'(c_end - c_pay_u);
                            sa <= d_start + RL'(c_pay_u); left <= 11'(c_end - c_pay_u); so <= '0; s_anch <= 1'b1;
                            n_bytes <= n_bytes + 32'(c_end) - 32'(c_pay_u);
                            pkt_start <= 1'b1; d_clear <= 1'b1;
                            st <= SCAN;
                        end
                    end else begin
                        if (tot < {10'd0, ihl, 2'b00} + 16'd20 || doff < 4'd5 || c_pay_t > c_end)
                            n_malformed <= n_malformed + 1'b1;
                        else begin
                            n_inspected <= n_inspected + 1'b1;
                            pay <= c_pay_t; plen <= 11'(c_end - c_pay_t);
                            fm_re <= 1'b1;
                            st <= FLOW;
                        end
                    end
                end
                FLOW: if (!fm_re) begin                       // the entry is on fm_q now
                    if (f_init) begin
                        n_flows <= n_flows + 1'b1;
                        if (fvalid[h] && !f_hit) n_evict <= n_evict + 1'b1;
                    end
                    s0 <= f_s0; e_nxt <= f_nxt; e_base <= f_base; e_anch <= f_anch;
                    skip <= '0;
                    if (plen != '0 && f_delta != '0 && f_delta[31]) begin
                        skip <= (f_neg >= 32'(plen)) ? plen : 11'(f_neg);
                        n_trimmed <= n_trimmed + ((f_neg >= 32'(plen)) ? 32'(plen) : f_neg);
                    end
                    pkt_start <= 1'b1;
                    if (f_gap) begin
                        n_gaps <= n_gaps + 1'b1;
                        g_v <= 1'b1;
                        g_d <= '{kind: K_GAP, proto: 8'd6, rid: 16'd0, sip: sip, dip: dip, sport: sport,
                                 dport: dport, off: f_s0 - f_base, fno: d_fno};
                        e_nxt <= f_s0;
                    end
                    if (f_init || f_gap) begin
                        d_clear <= 1'b1;
                        st <= GAP;                            // (nothing to load)
                    end else begin
                        dr_re <= 1'b1; dw <= '0;
                        st <= LOAD;
                    end
                end
                LOAD: begin
                    if (dr_re) begin
                        if (dw == WB'(NW - 1)) dr_re <= 1'b0;
                        else dw <= dw + 1'b1;
                    end else if (!dr_q) st <= GAP;
                end
                GAP: begin                                    // start the scan (if anything is new)
                    sa <= d_start + RL'(pay) + RL'(skip);
                    left <= plen - skip;
                    so <= s0 + 32'(skip) - e_base;
                    s_anch <= e_anch;
                    n_bytes <= n_bytes + 32'(plen) - 32'(skip);
                    n_nxt <= (plen != '0 && skip < plen) ? s0 + 32'(plen) : e_nxt;
                    st <= SCAN;
                end
                SCAN: begin
                    if (r_en) begin
                        sa <= sa + 1'b1;
                        left <= left - 1'b1;
                        so <= so + 1'b1;
                    end
                    if (left == '0 && !r_en) st <= DRAIN;
                end
                DRAIN: if (!sq_v && m_idle) begin
                    dw <= '0;
                    if (!is_tcp) st <= DONE;
                    else if (fin || rst) begin
                        fvalid[h] <= 1'b0;
                        st <= DONE;
                    end else begin
                        fvalid[h] <= 1'b1;
                        fm_w <= '{sip: sip, dip: dip, sport: sport, dport: dport, nxt: n_nxt, base: e_base, anch: e_anch};
                        fm_we <= 1'b1;
                        dr_we <= 1'b1;
                        st <= STORE;
                    end
                end
                STORE: begin
                    if (dw == WB'(NW - 1)) st <= DONE;
                    else begin
                        dw <= dw + 1'b1;
                        dr_we <= 1'b1;
                    end
                end
                default: st <= IDLE;                          // DONE: d_pop
            endcase
        end
    end
endmodule
