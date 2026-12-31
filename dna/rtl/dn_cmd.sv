// The PC's requests (dna/model/dn_model.py "the protocol"), from dn_udp's receive FIFO: each
// datagram arrives as the sender's IP (4 bytes) and port (2), then its payload; the FIFO entry is
// {first, last, byte}.
//   'W'  reference bytes -> the reference memory (dn_ref), then an ack
//   'L'  the reference length -> reflen (and the coverage plot restarts), then an ack
//   'Q'  a query -> the pending slot (fields + qbuf) for dn_engine
//   'S'  -> a statistics reply
// A bad datagram (magic, type, length, field ranges, a write past the memory) is counted and
// gets no answer; the PC tries again. A query waits (the FIFO stops) while the slot is full, a
// write or a new length while a query waits or runs, and everything while an answer of this block
// waits for dn_tx: the stack holds the next datagrams meanwhile and drops them when its buffers are
// full. So the board does what the PC asks in the order it asks.
module dn_cmd #(
    parameter int REF_AW = 20
)(
    input  logic                 clk,
    input  logic                 rst_n,
    input  logic                 r_valid,
    input  logic [9:0]           r_data,
    output logic                 r_pop,
    input  logic                 eng_busy,       // dn_engine is working on a query
    // the reference
    output logic                 rf_we,
    output logic [REF_AW-3:0]    rf_wa,
    output logic [7:0]           rf_wd,
    output logic [REF_AW:0]      reflen,
    output logic                 cov_clr,
    // the pending query
    output logic                 q_pend,
    input  logic                 q_take,
    input  logic [6:0]           q_ra,
    output logic [2:0]           q_rd,
    output logic [7:0]           q_m,
    output dn_pkg::score_t       q_sc,
    output logic [3:0]           q_ma,
    output logic [2:0]           q_flags,
    output logic [15:0]          q_id,
    output logic [31:0]          q_rs,
    output logic [31:0]          q_rlen,
    output logic [31:0]          q_ip,
    output logic [15:0]          q_port,
    // answers (held until dn_tx has sent them)
    output logic                 ack_v,
    input  logic                 ack_done,
    output logic [7:0]           ack_type,
    output logic [31:0]          ack_word,
    output logic [15:0]          ack_nb,
    output logic                 st_v,
    input  logic                 st_done,
    output logic [31:0]          a_ip,
    output logic [15:0]          a_port,
    // counters
    output logic [31:0]          n_dgram,
    output logic [31:0]          n_bad,
    output logic [31:0]          n_refb
);
    localparam logic [REF_AW:0] CAP = (REF_AW+1)'(1) << REF_AW;
    logic        first, last;
    logic [7:0]  by;
    assign {first, last, by} = r_data;
    logic [10:0] b, idx;                  // the byte's place in the datagram (prefix included)
    assign idx = first ? 11'd0 : b;
    logic [31:0] sip, w32, off;
    logic [15:0] sport;
    logic [7:0]  typ;
    logic        bad;
    logic [REF_AW-3:0] wa0;
    logic [2:0]  qbuf [128];
    logic [4:0]  go_r, ge_r, mi_r, mn_r;
    logic [7:0]  ma_r, m_r;
    assign q_rd = qbuf[q_ra];

    // stop: an answer is waiting, a query's fields would overwrite the pending one, or a change to
    // the reference would land under a query that came before it (so everything happens in the
    // order the PC sent it)
    logic stall;
    assign stall = ack_v || st_v || (!first && idx >= 11'd9 &&
                   ((typ == "Q" && q_pend) || ((typ == "W" || typ == "L") && (q_pend || eng_busy))));
    assign r_pop = r_valid && !stall;

    function automatic logic [2:0] code(input logic [7:0] c);
        case (c)
            "A", "a": return 3'd0;
            "C", "c": return 3'd1;
            "G", "g": return 3'd2;
            "T", "t": return 3'd3;
            default:  return 3'd4;
        endcase
    endfunction

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            b <= '0; off <= '0; sip <= '0; sport <= '0; typ <= '0; bad <= 1'b0; w32 <= '0; wa0 <= '0;
            rf_we <= 1'b0; rf_wa <= '0; rf_wd <= '0; reflen <= '0; cov_clr <= 1'b0;
            q_pend <= 1'b0; q_m <= 8'd1; q_sc <= '0; q_ma <= '0; q_flags <= '0; q_id <= '0; q_rs <= '0;
            q_rlen <= '0; q_ip <= '0; q_port <= '0; go_r <= '0; ge_r <= '0; mi_r <= '0; mn_r <= '0; ma_r <= '0;
            m_r <= '0; ack_v <= 1'b0; ack_type <= '0; ack_word <= '0; ack_nb <= '0; st_v <= 1'b0;
            a_ip <= '0; a_port <= '0; n_dgram <= '0; n_bad <= '0; n_refb <= '0;
        end else begin
            rf_we <= 1'b0; cov_clr <= 1'b0;
            if (q_take) q_pend <= 1'b0;
            if (ack_done) ack_v <= 1'b0;
            if (st_done) st_v <= 1'b0;
            if (r_pop) begin
                automatic logic bd = first ? 1'b0 : bad;
                automatic logic [31:0] w = {w32[23:0], by};
                b <= idx + 1'b1;
                w32 <= w;
                case (idx)
                    11'd0, 11'd1, 11'd2, 11'd3: sip <= {sip[23:0], by};
                    11'd4, 11'd5: sport <= {sport[7:0], by};
                    11'd6: if (by != "D") bd = 1'b1;
                    11'd7: if (by != "N") bd = 1'b1;
                    11'd13: off <= w;
                    11'd8: begin
                        typ <= by;
                        if (by != "W" && by != "L" && by != "Q" && by != "S") bd = 1'b1;
                    end
                    default: ;
                endcase
                // the type's fields (payload byte idx - 6)
                if (idx >= 11'd9 && !bd)
                    case (typ)
                        "W": begin
                            if (idx == 11'd14) begin            // first data byte: the start is known
                                if (off[1:0] != 2'd0 || 33'(off) >= 33'(CAP)) bd = 1'b1;
                                wa0 <= (REF_AW-2)'(off >> 2);
                            end
                            if (idx >= 11'd14 && !bd) begin
                                automatic logic [10:0] k = idx - 11'd14;
                                automatic logic [REF_AW-1:0] a = (idx == 11'd14) ? REF_AW'(off >> 2) : REF_AW'(wa0) + REF_AW'(k);
                                if (k >= 11'd1400 || a >= REF_AW'(CAP >> 2)) bd = 1'b1;
                                else begin
                                    rf_we <= 1'b1; rf_wa <= (REF_AW-2)'(a); rf_wd <= by;
                                end
                            end
                        end
                        "Q": case (idx)
                            11'd9:  q_flags <= by[2:0];
                            11'd10: q_id[15:8] <= by;
                            11'd11: q_id[7:0] <= by;
                            11'd12: ma_r <= by;
                            11'd13: begin mi_r <= by[4:0]; if (by > 8'd31) bd = 1'b1; end
                            11'd14: begin go_r <= by[4:0]; if (by > 8'd31) bd = 1'b1; end
                            11'd15: begin ge_r <= by[4:0]; if (by > 8'd31) bd = 1'b1; end
                            11'd16: begin mn_r <= by[4:0]; if (by > 8'd31) bd = 1'b1; end
                            11'd17: m_r <= by;
                            11'd21: q_rs <= w;
                            11'd25: q_rlen <= w;
                            default: if (idx >= 11'd26 && idx < 11'd154) qbuf[7'(idx - 11'd26)] <= code(by);
                        endcase
                        default: ;
                    endcase
                bad <= bd;
                if (last) begin
                    automatic logic ok = !bd && idx >= 11'd8;
                    case (typ)
                        "W": ok = ok && idx >= 11'd13;
                        "L": ok = ok && idx == 11'd13 && 33'(w) <= 33'(CAP);
                        "Q": ok = ok && ma_r <= 8'd15 && m_r >= 8'd1 && m_r <= 8'(dn_pkg::NPE) &&
                                  idx == 11'd25 + 11'(m_r);
                        default: ;
                    endcase
                    if (idx == 11'd8) ok = !bd && by == "S";       // a type and nothing else: only 'S'
                    if (!ok) n_bad <= n_bad + 1'b1;
                    else begin
                        n_dgram <= n_dgram + 1'b1;
                        case (idx == 11'd8 ? by : typ)
                            "W": begin
                                ack_v <= 1'b1; ack_type <= "W"; ack_word <= (idx == 11'd13) ? w : off;
                                ack_nb <= (idx == 11'd13) ? 16'd0 : 16'(idx - 11'd13);
                                n_refb <= n_refb + ((idx == 11'd13) ? 32'd0 : 32'(idx - 11'd13));
                                a_ip <= sip; a_port <= sport;
                            end
                            "L": begin
                                reflen <= (REF_AW+1)'(w); cov_clr <= 1'b1;
                                ack_v <= 1'b1; ack_type <= "L"; ack_word <= w; ack_nb <= '0;
                                a_ip <= sip; a_port <= sport;
                            end
                            "Q": begin
                                q_pend <= 1'b1; q_m <= m_r; q_ma <= ma_r[3:0];
                                q_sc <= '{ma: ma_r[3:0], mi: mi_r, goe: 6'(go_r) + 6'(ge_r), ge: ge_r, mn: mn_r};
                                q_ip <= sip; q_port <= sport;
                            end
                            default: begin st_v <= 1'b1; a_ip <= sip; a_port <= sport; end
                        endcase
                    end
                end
            end
        end
    end
endmodule
