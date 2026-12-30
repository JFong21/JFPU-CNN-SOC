// The detector's UDP side, on netstack's app streams: control datagrams in (port 9300: rule
// image writes, commit, counters; ids_model.py IDS.control is the spec) and datagrams out
// (each command's reply, then the alerts). Alerts from the matcher and the parser wait in a
// FIFO of 2^AF records and go to the collector (set by the commit) up to MAX_REC per datagram,
// as many as are waiting when the transmitter is free. With no collector, or the FIFO full, an
// alert is counted in "lost" (sent in every alert datagram's header) instead.
// m_tready is always high: netstack's engine must never wait inside a datagram (its contract),
// so a reply is a pending flag, sent when the transmitter is free.
module ids_ctl #(
    parameter int AF = 9                 // alert FIFO: 2^AF records
)(
    input  logic                     clk,
    input  logic                     rst_n,
    // netstack's UDP app side
    input  logic                     m_tvalid,
    output logic                     m_tready,
    input  logic [7:0]               m_tdata,
    input  logic                     m_tlast,
    /* verilator lint_off UNUSEDSIGNAL */
    input  net_pkg::udp_rx_meta_t    m_tuser,    // (len isn't needed: tlast ends a datagram)
    /* verilator lint_on UNUSEDSIGNAL */
    output logic                     s_tvalid,
    input  logic                     s_tready,
    output logic [7:0]               s_tdata,
    output logic                     s_tlast,
    output net_pkg::udp_tx_meta_t    s_tuser,
    // rule image writes
    output logic                     wr_v,
    output logic [31:0]              wr_a,
    output logic [7:0]               wr_d,
    // commit
    output logic                     commit_req,
    input  logic                     commit_done,
    // alerts in
    input  logic                     a_v,
    input  ids_pkg::alert_t          a_d,
    input  logic                     g_v,
    input  ids_pkg::alert_t          g_d,
    // counters: all of them in (for 'S'), this block's own out
    input  logic [ids_pkg::NSTAT-1:0][31:0] stats,
    output logic [31:0]              n_alerts, n_lost, n_dgrams, n_gen,
    output logic                     coll_set,
    output logic                     empty      // no alert waiting or going out
);
    import ids_pkg::*;
    import net_pkg::*;
    assign m_tready = 1'b1;

    // ---- control datagrams in ---------------------------------------------------------------------------
    logic [10:0] k;                      // byte index in the datagram
    logic [7:0]  cmd;
    logic [31:0] arg, ip, wp;
    logic [15:0] port;
    logic        ours;
    assign ours = m_tuser.dport == CTL_PORT;
    logic        beat;
    assign beat = m_tvalid && ours;
    // the byte as it completes a field
    logic [31:0] arg_n;
    assign arg_n = {arg[23:0], m_tdata};
    assign wr_v = beat && cmd == "W" && k >= 11'd5;
    assign wr_a = wp;
    assign wr_d = m_tdata;

    // the reply waiting to go out
    logic        rp_pend;
    logic [7:0]  rp_kind, rp_b1;
    logic [31:0] rp_arg, rp_ip;
    logic [15:0] rp_n, rp_port;
    // the collector (latched when a commit is done)
    logic [31:0] coll_ip;
    logic [15:0] coll_port;
    // a commit waiting for the parser
    logic        c_wait;
    logic [31:0] c_ip;
    logic [15:0] c_port;

    // ---- the alert FIFO ----------------------------------------------------------------------------------
    logic [AF:0]   fn;
    logic [AF-1:0] fw, fr;
    logic          push, take;
    alert_t        fq, fin;
    assign fin  = a_v ? a_d : g_d;
    assign push = (a_v || g_v) && coll_set && fn != (AF+1)'(1 << AF);
    ids_ram #(.W ($bits(alert_t)), .DEPTH (1 << AF)) u_fifo (
        .clk, .we ({($bits(alert_t)/8){push}}), .waddr (fw), .wdata (fin), .ren (1'b1), .raddr (fr), .rdata (fq)
    );

    // ---- transmitter ------------------------------------------------------------------------------------
    typedef enum logic [1:0] {T_IDLE, T_REPLY, T_HDR, T_REC} tst_t;
    tst_t        ts;
    logic [6:0]  tj;                     // byte in the reply / header / record
    logic [5:0]  tn, tleft;              // records in this datagram / still to load
    logic [191:0] rec;
    logic [31:0] seq;
    logic [7:0]  rb, hb;
    logic [7:0]  tx_kind, tx_b1;         // the reply being sent (a new command may overwrite rp_*)
    logic [31:0] tx_arg;
    logic [15:0] tx_n;
    logic [NSTAT-1:0][31:0] tx_st;       // the counters as they were when the reply started
    logic [31:0] tx_lost;                // (bytes held still while the stack makes them wait)
    logic        rp_take;
    assign rp_take = ts == T_IDLE && rp_pend;
    logic [6:0]  rlen;
    logic [3:0]  si;
    logic [31:0] sv;
    always_comb begin
        // reply bytes
        rlen = tx_kind == "w" ? 7'd7 : tx_kind == "c" ? 7'd5 : tx_kind == "s" ? 7'(1 + 4 * NSTAT) : 7'd2;
        si = 4'((tj - 7'd1) >> 2);
        sv = tx_st[si];
        case (tj)
            7'd0: rb = tx_kind;
            7'd1: rb = tx_kind == "e" ? tx_b1 : tx_kind == "s" ? sv[31:24] : tx_arg[31:24];
            7'd2: rb = tx_kind == "s" ? sv[23:16] : tx_arg[23:16];
            7'd3: rb = tx_kind == "s" ? sv[15:8]  : tx_arg[15:8];
            7'd4: rb = tx_kind == "s" ? sv[7:0]   : tx_arg[7:0];
            7'd5: rb = tx_kind == "s" ? sv[31:24] : tx_n[15:8];
            7'd6: rb = tx_kind == "s" ? sv[23:16] : tx_n[7:0];
            default: rb = sv[8 * (3 - ((tj - 7'd1) & 7'd3)) +: 8];
        endcase
        case (tj)
            7'd0: hb = 8'h49; 7'd1: hb = 8'h44; 7'd2: hb = 8'h00; 7'd3: hb = 8'(tn);
            7'd4: hb = seq[31:24]; 7'd5: hb = seq[23:16]; 7'd6: hb = seq[15:8]; 7'd7: hb = seq[7:0];
            7'd8: hb = tx_lost[31:24]; 7'd9: hb = tx_lost[23:16]; 7'd10: hb = tx_lost[15:8]; default: hb = tx_lost[7:0];
        endcase
    end
    assign s_tvalid = ts != T_IDLE;
    assign s_tdata  = ts == T_REPLY ? rb : ts == T_HDR ? hb : rec[191:184];
    assign s_tlast  = ts == T_REPLY ? tj == rlen - 7'd1 : ts == T_REC && tj == 7'd23 && tleft == '0;
    assign empty    = fn == '0 && ts != T_HDR && ts != T_REC;
    logic go;
    assign go = s_tvalid && s_tready;
    assign take = (ts == T_HDR && go && tj == 7'd11) || (ts == T_REC && go && tj == 7'd23 && tleft != '0);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            k <= '0; cmd <= '0; arg <= '0; ip <= '0; port <= '0; wp <= '0;
            rp_pend <= 1'b0; rp_kind <= '0; rp_b1 <= '0; rp_arg <= '0; rp_ip <= '0; rp_n <= '0; rp_port <= '0;
            c_wait <= 1'b0; c_ip <= '0; c_port <= '0; commit_req <= 1'b0;
            coll_set <= 1'b0; s_tuser <= '0;
            fn <= '0; fw <= '0; fr <= '0;
            tx_kind <= '0; tx_b1 <= '0; tx_arg <= '0; tx_n <= '0; tx_st <= '0; tx_lost <= '0;
            ts <= T_IDLE; tj <= '0; tn <= '0; tleft <= '0; rec <= '0; seq <= '0;
            n_alerts <= '0; n_lost <= '0; n_dgrams <= '0; n_gen <= '0;
        end else begin
            if (rp_take) begin
                rp_pend <= 1'b0;
                tx_kind <= rp_kind; tx_b1 <= rp_b1; tx_arg <= rp_arg; tx_n <= rp_n; tx_st <= stats;
            end
            // ---- receive ----
            if (beat) begin
                k <= m_tlast ? 11'd0 : k + 1'b1;
                if (k == 11'd0) cmd <= m_tdata;
                if (k >= 11'd1 && k <= 11'd4) arg <= arg_n;
                if (k == 11'd4) wp <= arg_n;
                if (wr_v) wp <= wp + 1'b1;
                if (k >= 11'd5 && k <= 11'd8) ip <= {ip[23:0], m_tdata};
                if (k == 11'd9 || k == 11'd10) port <= {port[7:0], m_tdata};
                if (m_tlast) begin
                    // what the whole datagram asked for (the fields as they stand with this byte)
                    automatic logic [7:0]  c  = k == 11'd0 ? m_tdata : cmd;
                    automatic logic [31:0] a  = k == 11'd4 ? arg_n : arg;
                    automatic logic [31:0] ci = k == 11'd8 ? {ip[23:0], m_tdata} : ip;
                    automatic logic [15:0] cp = k == 11'd10 ? {port[7:0], m_tdata} : port;
                    rp_ip <= m_tuser.sip; rp_port <= m_tuser.sport;
                    rp_pend <= 1'b1;
                    rp_kind <= "e"; rp_b1 <= c;
                    if (c == "W" && k >= 11'd4) begin
                        rp_kind <= "w"; rp_arg <= a; rp_n <= 16'(k) - 16'd4;
                    end else if (c == "S") rp_kind <= "s";
                    else if (c == "C" && k >= 11'd4) begin
                        if (a == n_gen) begin rp_kind <= "c"; rp_arg <= n_gen; end
                        else if (a == n_gen + 1'b1 && !c_wait) begin
                            rp_pend <= 1'b0;             // answered once the commit is done
                            c_wait <= 1'b1; commit_req <= 1'b1;
                            if (k >= 11'd10 && ci != '0) begin c_ip <= ci; c_port <= cp; end
                            else begin c_ip <= m_tuser.sip; c_port <= m_tuser.sport; end
                        end else if (c_wait) rp_pend <= 1'b0;
                    end
                end
            end
            if (commit_done && c_wait) begin
                c_wait <= 1'b0; commit_req <= 1'b0;
                n_gen <= n_gen + 1'b1;
                coll_set <= 1'b1;
                rp_pend <= 1'b1; rp_kind <= "c"; rp_arg <= n_gen + 1'b1;
            end

            // ---- the alert FIFO ----
            if (a_v || g_v) begin
                if (push) n_alerts <= n_alerts + 1'b1;
                else      n_lost   <= n_lost + 1'b1;
            end
            if (push) fw <= fw + 1'b1;
            if (take) fr <= fr + 1'b1;
            fn <= fn + (AF+1)'(push) - (AF+1)'(take);

            // ---- transmit ----
            if (go) tj <= tj + 1'b1;
            case (ts)
                T_IDLE: begin
                    tj <= '0;
                    if (rp_take) begin
                        ts <= T_REPLY;
                        s_tuser <= '{dip: rp_ip, dport: rp_port, sport: CTL_PORT};
                    end else if (fn != '0 && coll_set) begin
                        ts <= T_HDR;
                        tx_lost <= n_lost;
                        tn <= 32'(fn) > 32'(MAX_REC) ? 6'(MAX_REC) : 6'(fn);
                        tleft <= 32'(fn) > 32'(MAX_REC) ? 6'(MAX_REC) : 6'(fn);
                        s_tuser <= '{dip: coll_ip, dport: coll_port, sport: CTL_PORT};
                    end
                end
                T_REPLY: if (go && s_tlast) ts <= T_IDLE;
                T_HDR: if (go && tj == 7'd11) begin
                    rec <= fq; tleft <= tleft - 1'b1; tj <= '0; ts <= T_REC;
                end
                default: if (go) begin                 // T_REC
                    rec <= {rec[183:0], 8'd0};
                    if (tj == 7'd23) begin
                        tj <= '0;
                        if (tleft == '0) begin
                            ts <= T_IDLE;
                            seq <= seq + 1'b1;
                            n_dgrams <= n_dgrams + 1'b1;
                        end else begin
                            rec <= fq; tleft <= tleft - 1'b1;
                        end
                    end
                end
            endcase
        end
    end
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin coll_ip <= '0; coll_port <= '0; end
        else if (commit_done && c_wait) begin coll_ip <= c_ip; coll_port <= c_port; end
endmodule
