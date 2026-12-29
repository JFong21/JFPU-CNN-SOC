// LZ77 match finder for DEFLATE: greedy, hash chains, the algorithm of deflate/model/dfl_model.py
// (lz77()) exactly. Bytes in (one a clock while there is room), symbols out: a literal, or a
// (length, distance) pair, then an end marker after the input's end marker.
//
// Memories (all block RAM, one write and one registered read port each):
//   hist   2**WB bytes: the history; matches compare against it. Port B is lent to the block
//          unit (h_addr/h_data) while the matcher is held between positions (stored blocks)
//   look   512 bytes: a copy of the bytes from the matcher's position on (the look-ahead), so a
//          compare reads both sides on one clock while the input writes the history
//   hring  512 hashes: the hash of the 3 bytes at each look-ahead position, made as the bytes
//          arrive
//   head   2**HB 16-bit positions: the newest position with each hash (cleared at start)
//   prev   2**WB 16-bit positions: the position before p with p's hash, at p mod 2**WB
// The input stays less than 512 bytes ahead of the matcher, so a match may reach back
// DMAX = 2**WB - 512 bytes. A position is matched once 260 bytes are ahead of it (258 to
// compare, 2 more so every position inside a match has its hash), or the input has ended.
//
// Per position: 3 clocks to insert it and fetch the first candidate, then for each candidate
// 1 clock + 1 clock per 4 bytes compared (hist and look read 4 bytes a clock, dfl_ram4); the positions inside a match are inserted one a clock.
module dfl_lz77 #(
    parameter int WB       = 15,     // history 2**WB bytes
    parameter int HB       = 15,     // hash bits
    parameter int MAXCHAIN = 16,     // candidates looked at per position
    parameter int NICE     = 258     // a match this long ends the search
)(
    input  logic          clk,
    input  logic          rst_n,
    input  logic          start,     // begin a new input (after reset or the end marker)
    output logic          busy,      // clearing the hash table, or an input in progress
    // input bytes; a beat with s_eof is the end marker (no data)
    input  logic          s_valid,
    output logic          s_ready,
    input  logic [7:0]    s_data,
    input  logic          s_eof,
    // symbols: m_lit = 1 a literal m_data; else length m_data + 3, distance m_dist + 1.
    // m_eof: the end marker (after the last symbol)
    output logic          m_valid,
    input  logic          m_ready,
    output logic          m_lit,
    output logic [7:0]    m_data,
    output logic [14:0]   m_dist,
    output logic          m_eof,
    // hold the matcher between positions; then the history's read port is h_addr -> h_data
    // (one clock later)
    input  logic          hold,
    input  logic          hold_now,  // hold, or the symbol being taken now ends a block
    output logic          hold_ack,
    input  logic [WB-1:0] h_addr,
    output logic [7:0]    h_data,
    output logic [31:0]   n_in,      // bytes taken (ISIZE)
    output logic [31:0]   n_cand     // candidates compared (wraps), for the speed figures
);
    localparam int DMAX = (1 << WB) - 512;
    localparam int CW   = $clog2(MAXCHAIN + 1);

    typedef enum logic [3:0] {S_CLR, S_IDLE, S_H1, S_H2, S_CAND, S_CMP, S_OUT, S_INS, S_EOF, S_FIN}
        st_t;
    st_t st;

    logic [31:0] wr, pos;
    logic        eof_seen;
    logic [7:0]  b1, b2;                 // the last two bytes in
    logic [HB:0] clr;

    // ---- memories ------------------------------------------------------------------------------
    logic          hist_we, look_we, hring_we, head_we, prev_we;
    logic [WB-1:0] hist_ra, prev_wa, prev_ra;
    logic [8:0]    look_ra, hring_wa, hring_ra;
    logic [HB-1:0] hring_wd, hring_q, head_wa, head_ra;
    logic [31:0]   hist_q, look_q;   // 4 bytes from the read address on
    logic [15:0]   head_wd, head_q, prev_wd, prev_q;

    dfl_ram4 #(.DEPTH (1 << WB)) u_hist (.clk, .we (hist_we), .waddr (wr[WB-1:0]),
        .wdata (s_data), .raddr (hist_ra), .rdata (hist_q));
    dfl_ram4 #(.DEPTH (512))     u_look (.clk, .we (look_we), .waddr (wr[8:0]),
        .wdata (s_data), .raddr (look_ra), .rdata (look_q));
    dfl_ram #(.W (HB), .DEPTH (512))     u_hring (.clk, .we (hring_we), .waddr (hring_wa),
        .wdata (hring_wd), .raddr (hring_ra), .rdata (hring_q));
    dfl_ram #(.W (16), .DEPTH (1 << HB)) u_head  (.clk, .we (head_we), .waddr (head_wa),
        .wdata (head_wd), .raddr (head_ra), .rdata (head_q));
    dfl_ram #(.W (16), .DEPTH (1 << WB)) u_prev  (.clk, .we (prev_we), .waddr (prev_wa),
        .wdata (prev_wd), .raddr (prev_ra), .rdata (prev_q));

    // ---- input side -----------------------------------------------------------------------------
    logic [9:0] ahead;                   // wr - pos, 0..512
    assign ahead   = wr[9:0] - pos[9:0];
    assign s_ready = st != S_CLR && st != S_FIN && !eof_seen && ahead < 10'd512;
    logic take;
    assign take     = s_valid && s_ready && !s_eof;
    assign hist_we  = take;
    assign look_we  = take;
    assign hring_we = take && wr[31:1] != '0;
    assign hring_wa = 9'(wr - 32'd2);
    assign hring_wd = HB'(({8'd0, b2} << 10) ^ ({8'd0, b1} << 5) ^ {10'd0, s_data});
    assign n_in     = wr;
    assign busy     = st != S_FIN;

    // ---- matcher ----------------------------------------------------------------------------
    logic [8:0]  avail;
    logic        short;                  // fewer than 3 bytes left: a literal, no insert
    logic [7:0]  lit;
    logic [HB-1:0] hsh;
    logic [15:0] cand, nextc, lastd, curd;
    logic [CW-1:0] chain;
    logic [8:0]  best, L;
    logic [15:0] bestd;
    logic [WB-1:0] qa;
    logic [8:0]  la;
    logic        first;

    // candidate check (S_CAND)
    logic [15:0] d;
    logic        dvalid;
    logic [15:0] cc;                 // the candidate: the old head in S_H2, else the chain's
    assign cc     = st == S_H2 ? head_q : cand;
    assign d      = pos[15:0] - cc;
    assign dvalid = d != 16'd0 && d <= 16'(DMAX) && (pos[31:16] != '0 || d <= pos[15:0]) &&
                    d > lastd && chain != CW'(MAXCHAIN);
    logic [WB-1:0] q;
    assign q = pos[WB-1:0] - d[WB-1:0];

    // compare (S_CMP): 4 bytes a clock; ne = how many lead bytes match (0..4), lf = the match
    // length if it ends here (never past avail)
    logic [2:0]  ne;
    logic [8:0]  left, lf;
    logic        more;               // all 4 matched and there's more to compare
    logic [15:0] nc;
    always_comb begin
        ne = 3'd4;
        for (int b = 3; b >= 0; b--) if (hist_q[8*b +: 8] != look_q[8*b +: 8]) ne = 3'(b);
    end
    assign left = avail - L;
    assign more = ne == 3'd4 && left > 9'd4;
    assign lf   = L + ((9'(ne) < left) ? 9'(ne) : left);
    assign nc = first ? prev_q : nextc;

    // insert pipeline (S_INS): stage 1 reads the hash, 2 reads head, 3 writes head and prev
    logic [31:0]   ik, iend;             // next position to issue, end
    logic          i1_v, i2_v, w_v;
    logic [15:0]   i1_k, i2_k, w_k;
    logic [HB-1:0] i2_h, w_h;
    logic          issue;
    logic [15:0]   ic;                   // old head for stage 3 (forwarded)
    assign issue = st == S_INS && ik != iend && !(eof_seen && (wr - ik) < 32'd3);
    assign ic    = (w_v && w_h == i2_h) ? w_k : head_q;

    always_comb begin
        hist_ra  = q;
        look_ra  = pos[8:0];
        hring_ra = pos[8:0];
        head_ra  = hring_q;
        prev_ra  = q;
        head_we  = 1'b0;
        head_wa  = hsh;
        head_wd  = pos[15:0];
        prev_we  = 1'b0;
        prev_wa  = pos[WB-1:0];
        prev_wd  = head_q;
        case (st)
            S_CLR: begin head_we = 1'b1; head_wa = clr[HB-1:0]; head_wd = '0; end
            S_IDLE, S_FIN: hist_ra = h_addr;
            S_H2: begin head_we = 1'b1; prev_we = 1'b1; end
            S_OUT: begin look_ra = pos[8:0] + 9'd1; hring_ra = pos[8:0] + 9'd1; end
            S_CMP: begin hist_ra = qa; look_ra = la; end
            S_INS: begin
                hring_ra = ik[8:0];
                head_we  = i2_v;
                head_wa  = i2_h;
                head_wd  = i2_k;
                prev_we  = i2_v;
                prev_wa  = i2_k[WB-1:0];
                prev_wd  = ic;
            end
            default: ;
        endcase
    end
    // in S_INS the head read is stage 2's (hring_q of the position issued last clock), and
    // stage 3 writes on the clock its head word arrives: i2_* below hold stage 3's position
    assign h_data   = hist_q[7:0];
    assign hold_ack = hold && (st == S_IDLE || st == S_FIN);

    assign m_valid = st == S_OUT || st == S_EOF;
    assign m_eof   = st == S_EOF;
    assign m_lit   = best < 9'd3;
    assign m_data  = m_lit ? lit : 8'(best - 9'd3);
    assign m_dist  = 15'(bestd - 16'd1);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_FIN; clr <= '0; wr <= '0; pos <= '0; eof_seen <= 1'b0; b1 <= '0; b2 <= '0;
            avail <= '0; short <= 1'b0; lit <= '0; hsh <= '0; cand <= '0; nextc <= '0;
            lastd <= '0; curd <= '0; chain <= '0; best <= '0; L <= '0; bestd <= '0; qa <= '0;
            la <= '0; first <= 1'b0; ik <= '0; iend <= '0; i1_v <= 1'b0; i2_v <= 1'b0;
            w_v <= 1'b0; i1_k <= '0; i2_k <= '0; w_k <= '0; i2_h <= '0; w_h <= '0;
            n_cand <= '0;
        end else begin
            if (take) begin
                wr <= wr + 32'd1;
                b2 <= b1;
                b1 <= s_data;
            end
            if (s_valid && s_ready && s_eof) eof_seen <= 1'b1;
            case (st)
                S_CLR: begin
                    clr <= clr + 1'b1;
                    if (clr == (HB+1)'((1 << HB) - 1)) st <= S_IDLE;
                end
                S_IDLE: if (!hold) begin
                    if (eof_seen && ahead == '0) st <= S_EOF;
                    else if (ahead != '0 && (eof_seen || ahead >= 10'd260)) begin
                        avail <= ahead > 10'd258 ? 9'd258 : 9'(ahead);
                        short <= ahead < 10'd3;
                        st    <= S_H1;
                    end
                end
                S_H1: begin
                    lit <= look_q[7:0];
                    hsh <= hring_q;
                    best <= 9'd2;
                    lastd <= '0;
                    chain <= '0;
                    st  <= short ? S_OUT : S_H2;
                end
                S_H2, S_CAND: begin
                    if (!dvalid) st <= S_OUT;
                    else begin
                        qa    <= q + WB'(4);
                        la    <= pos[8:0] + 9'd4;
                        L     <= '0;
                        lastd <= d;
                        curd  <= d;
                        chain <= chain + 1'b1;
                        first <= 1'b1;
                        n_cand <= n_cand + 32'd1;
                        st    <= S_CMP;
                    end
                end
                S_CMP: begin
                    first <= 1'b0;
                    if (first) nextc <= prev_q;
                    if (more) begin
                        qa <= qa + WB'(4);
                        la <= la + 9'd4;
                        L  <= L + 9'd4;
                    end else begin
                        if (lf > best) begin
                            best  <= lf;
                            bestd <= curd;
                        end
                        if (lf > best && (lf >= 9'(NICE) || lf == avail)) st <= S_OUT;
                        else begin
                            cand <= nc;
                            st   <= S_CAND;
                        end
                    end
                end
                S_OUT: if (m_ready) begin
                    if (best >= 9'd3) begin
                        ik   <= pos + 32'd1;
                        iend <= pos + {23'd0, best};
                        pos  <= pos + {23'd0, best};
                        st   <= S_INS;
                    end else begin
                        // a literal: start the next position now unless held (hold_now
                        // includes a block ending on this very symbol)
                        pos <= pos + 32'd1;
                        st  <= S_IDLE;
                        if (!hold_now) begin
                            if (eof_seen && ahead == 10'd1) st <= S_EOF;
                            else if (ahead != 10'd1 && (eof_seen || ahead >= 10'd261)) begin
                                avail <= ahead > 10'd259 ? 9'd258 : 9'(ahead - 10'd1);
                                short <= ahead < 10'd4;
                                st    <= S_H1;
                            end
                        end
                    end
                end
                S_INS: begin
                    // stage 1 -> 2 -> 3
                    i1_v <= issue;
                    i1_k <= ik[15:0];
                    if (issue) ik <= ik + 32'd1;
                    i2_v <= i1_v;
                    i2_k <= i1_k;
                    i2_h <= hring_q;
                    w_v  <= i2_v;
                    w_k  <= i2_k;
                    w_h  <= i2_h;
                    if (!issue && !i1_v && !i2_v) begin
                        w_v <= 1'b0;
                        st  <= S_IDLE;
                    end
                end
                S_EOF: if (m_ready) st <= S_FIN;
                S_FIN: ;
                default: st <= S_CLR;
            endcase
            if (start && (st == S_FIN)) begin
                st <= S_CLR; clr <= '0; wr <= '0; pos <= '0; eof_seen <= 1'b0;
            end
        end
    end
endmodule
