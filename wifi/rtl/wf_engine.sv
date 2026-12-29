// Symbol engine of the 802.11a/g receiver: for each packet the front end found, reads 64-sample
// windows out of the sample ring (the two long training symbols, SIGNAL, the DATA symbols),
// removes the CFO, runs them through the FFT, estimates the channel from the long training and
// turns every SIGNAL/DATA symbol into soft bits for the decoder. The arithmetic is wf_model.py's
// Receiver.packet (window, H, symbol, demap), value for value.
//
//   feeder   window w starts at s0 + {0, 64, 144, 224, 304, ...} (s0 = peak - 130: BACKOFF
//            samples into each cyclic prefix). Each sample is derotated by the NCO phase
//            -cfo (m - s0) (2^-24 turn, 10-bit sine table, Q11) and rounded >> 7 to 13 bits.
//            A window starts when its samples are in the ring, the FFT's block counter is
//            right, a result bank is free and (SIGNAL/DATA) the decoder has a free soft bank.
//            DATA windows wait for the decoder's verdict on SIGNAL.
//   results  the FFT's bit-reversed outputs, rounded >> 3 and saturated to 16 bits, go into
//            one of two 64-entry banks (Y RAM) by bin.
//   eq       long training 2: H = (Y1 + Y2) L / 2 per used bin, and the packet's shift
//            r = max(msb(sum |H|^2 >> 6) - 12, 0). SIGNAL/DATA: Z = Y conj(H) >> r (18 bits);
//            the pilots' sum (times their signs) gives the common phase (CORDIC); every data
//            subcarrier is rotated back by it, and demapped against thresholds made from
//            |H|^2 >> r; six 6-bit soft values per subcarrier into the soft RAM (2 banks x 48).
module wf_engine import wf_pkg::*; (
    input  logic               clk,
    input  logic               rst_n,
    // from/to the front end
    input  logic               pkt_valid,
    output logic               pkt_ready,
    input  logic [SW-1:0]      pkt_npk,
    input  logic signed [23:0] pkt_cfo,
    output logic               end_valid,
    output logic [SW-1:0]      end_idx,
    output logic               low_valid,
    output logic [SW-1:0]      eng_low,
    input  logic [SW-1:0]      n_acc,
    // the sample ring's read port (data one clock after the address)
    output logic [9:0]         ring_raddr,
    input  logic [15:0]        ring_rdata,
    // the decoder
    input  logic               dec_ready,      // idle, with an output buffer: may start a packet
    output logic               dec_start,      // a packet begins (npk, cfo for its report)
    output logic [SW-1:0]      dec_npk,
    output logic signed [23:0] dec_cfo,
    output logic               sym_valid,      // a symbol's soft bits are in soft bank sym_bank
    output logic               sym_bank,
    input  logic               bank_free,      // the decoder is done with its oldest bank
    input  logic               sig_done,       // the SIGNAL field is decoded
    input  logic               sig_ok,
    input  logic [2:0]         sig_nbpsc,
    input  logic [15:0]        sig_nsym,
    input  logic [6:0]         soft_raddr,     // {bank, subcarrier}
    output logic [35:0]        soft_rdata,     // six soft values, value b in [6b+5:6b]
    output logic               busy
);
    // ---- the FFT -------------------------------------------------------------------------------
    logic [5:0]         f_cnt, f_pos;
    logic               f_in_v, f_out_v;
    logic signed [12:0] f_in_r, f_in_i;
    logic signed [18:0] f_out_r, f_out_i;
    wf_fft u_fft (.clk, .rst_n, .in_cnt (f_cnt), .in_valid (f_in_v), .in_r (f_in_r), .in_i (f_in_i),
                  .out_valid (f_out_v), .out_pos (f_pos), .out_r (f_out_r), .out_i (f_out_i));

    // ---- feeder ---------------------------------------------------------------------------------
    // window kinds
    localparam logic [1:0] W_LTS1 = 2'd0, W_LTS2 = 2'd1, W_SIG = 2'd2, W_DATA = 2'd3;
    localparam int LATD = 4;                  // ring address -> FFT input

    typedef enum logic [2:0] {F_IDLE, F_NEXT, F_RUN, F_SIGW, F_DRAIN} fst_t;
    fst_t                fst;
    logic [SW-1:0]       npk, s0, wstart, m;
    logic signed [23:0]  cfo;
    logic [23:0]         ph;                  // NCO phase of sample m
    logic [1:0]          wkind;
    logic [15:0]         wdata_i, nsym;       // DATA window number, symbols in the packet
    logic [6:0]          wpol;                // its pilot polarity index
    logic [5:0]          wk;                  // sample within the window
    logic [1:0]          y_free;              // result banks free
    logic [1:0]          s_free;              // soft banks free
    logic                y_wb, s_wb;          // next result / soft bank to fill
    logic [2:0]          nbpsc;
    logic                sig_seen;
    logic                post_idle;
    // descriptors of the windows in flight (FFT + eq), oldest first
    logic [1:0]          q_kind [2];
    logic [6:0]          q_pol  [2];
    logic                q_wp, q_rp;
    logic [1:0]          q_n;

    logic avail, can_go;
    assign avail  = (n_acc - wstart) >= SW'(64) && !((n_acc - wstart) >> (SW - 1));
    assign can_go = avail && f_cnt == 6'(64 - LATD) && y_free != 0 && q_n != 2'd2 &&
                    (wkind == W_LTS1 || wkind == W_LTS2 || s_free != 0);

    // derotation pipeline: address (c0) -> ring data + sine table (c1) -> products (c2) -> round (c3) -> FFT
    logic        d1_v, d2_v, d3_v;
    logic [9:0]  tidx;
    logic signed [11:0] cs1, sn1;
    logic signed [20:0] pr1, pr2, pr3, pr4;
    logic signed [12:0] d3_r, d3_i;
    assign tidx = 10'((ph + 24'd8192) >> 14);
    always_ff @(posedge clk) begin
        cs1 <= COS_T[tidx];
        sn1 <= SIN_T[tidx];
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            d1_v <= 1'b0; d2_v <= 1'b0; d3_v <= 1'b0; pr1 <= '0; pr2 <= '0; pr3 <= '0; pr4 <= '0; d3_r <= '0; d3_i <= '0;
        end else begin
            d1_v <= fst == F_RUN;
            d2_v <= d1_v;
            d3_v <= d2_v;
            // x (int8 pair from the ring) times (cos + j sin)
            pr1 <= $signed(ring_rdata[15:8]) * cs1;  pr2 <= $signed(ring_rdata[7:0]) * sn1;
            pr3 <= $signed(ring_rdata[15:8]) * sn1;  pr4 <= $signed(ring_rdata[7:0]) * cs1;
            d3_r <= 13'((pr1 - pr2 + 21'sd64) >>> 7);
            d3_i <= 13'((pr3 + pr4 + 21'sd64) >>> 7);
        end
    end
    assign f_in_v = d3_v;
    assign f_in_r = d3_r;
    assign f_in_i = d3_i;
    assign ring_raddr = m[9:0];

    // results / eq side handshakes
    logic y_release2, y_release1;            // the eq frees two (after H) or one result bank
    logic s_take, eq_done_sym;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fst <= F_IDLE; npk <= '0; s0 <= '0; wstart <= '0; m <= '0; cfo <= '0; ph <= '0; wkind <= W_LTS1;
            wdata_i <= '0; nsym <= '0; wpol <= '0; wk <= '0; y_free <= 2'd2; s_free <= 2'd2; y_wb <= 1'b0;
            s_wb <= 1'b0; nbpsc <= 3'd1; sig_seen <= 1'b0; pkt_ready <= 1'b0; end_valid <= 1'b0; end_idx <= '0;
            dec_start <= 1'b0; dec_npk <= '0; dec_cfo <= '0; q_wp <= 1'b0; q_n <= '0;
            for (int k = 0; k < 2; k++) begin q_kind[k] <= '0; q_pol[k] <= '0; end
        end else begin
            pkt_ready <= 1'b0;
            end_valid <= 1'b0;
            dec_start <= 1'b0;
            case (fst)
                F_IDLE: if (pkt_valid && !pkt_ready && dec_ready && post_idle) begin
                    pkt_ready <= 1'b1;
                    npk <= pkt_npk; cfo <= pkt_cfo;
                    s0  <= pkt_npk - SW'(127 + BACKOFF);
                    wstart <= pkt_npk - SW'(127 + BACKOFF);
                    m   <= pkt_npk - SW'(127 + BACKOFF);
                    ph  <= '0; wkind <= W_LTS1; wdata_i <= '0; sig_seen <= 1'b0;
                    dec_start <= 1'b1; dec_npk <= pkt_npk; dec_cfo <= pkt_cfo;
                    fst <= F_NEXT;
                end
                F_NEXT: if (can_go) begin
                    fst <= F_RUN; wk <= '0;
                    q_kind[q_wp] <= wkind;
                    q_pol[q_wp]  <= (wkind == W_DATA) ? wpol : 7'd0;
                    q_wp <= !q_wp;
                end
                F_RUN: begin
                    m  <= m + 1'b1;
                    ph <= ph - 24'(cfo);
                    wk <= wk + 1'b1;
                    if (wk == 6'd63) begin
                        // the next window: contiguous after the first long training, else past a cyclic prefix
                        if (wkind == W_LTS1) begin
                            wkind <= W_LTS2; wstart <= m + 1'b1; fst <= F_NEXT;
                        end else begin
                            m      <= m + SW'(17);
                            ph     <= ph - 24'(cfo) - (24'(cfo) <<< 4);
                            wstart <= m + SW'(17);
                            if (wkind == W_LTS2) begin wkind <= W_SIG; fst <= F_NEXT; end
                            else if (wkind == W_SIG) begin wkind <= W_DATA; wpol <= 7'd1; fst <= F_SIGW; end
                            else if (wdata_i + 1'b1 == nsym) fst <= F_DRAIN;
                            else begin
                                wdata_i <= wdata_i + 1'b1;
                                wpol    <= (wpol == 7'd126) ? 7'd0 : wpol + 1'b1;
                                fst     <= F_NEXT;
                            end
                        end
                    end
                end
                F_SIGW: if (sig_done) begin
                    sig_seen  <= 1'b1;
                    end_valid <= 1'b1;
                    if (sig_ok) begin
                        nbpsc   <= sig_nbpsc; nsym <= sig_nsym;
                        end_idx <= npk + SW'(80) + SW'(80) * SW'(sig_nsym);
                        fst     <= F_NEXT;
                    end else begin
                        end_idx <= npk + SW'(80);
                        fst     <= F_DRAIN;
                    end
                end
                F_DRAIN: if (post_idle) fst <= F_IDLE;
                default: fst <= F_IDLE;
            endcase
            // bank accounting (feeder takes, eq / decoder give back)
            y_free <= y_free - ((fst == F_NEXT && can_go) ? 2'd1 : 2'd0) + (y_release2 ? 2'd2 : 2'd0)
                             + (y_release1 ? 2'd1 : 2'd0);
            s_free <= s_free - ((fst == F_NEXT && can_go && (wkind == W_SIG || wkind == W_DATA)) ? 2'd1 : 2'd0)
                             + (bank_free ? 2'd1 : 2'd0);
            q_n    <= q_n + ((fst == F_NEXT && can_go) ? 2'd1 : 2'd0) - (eq_done_sym ? 2'd1 : 2'd0);
        end
    end
    assign low_valid = fst != F_IDLE;
    assign eng_low   = wstart;
    assign busy      = fst != F_IDLE || !post_idle;

    // ---- result banks ---------------------------------------------------------------------------
    logic signed [15:0] y_r [128];
    logic signed [15:0] y_i [128];
    logic               yw_bank;
    logic [5:0]         yw_cnt;
    logic               win_done;             // a window's 64 results are in (pulse)
    function automatic logic signed [15:0] r3sat(input logic signed [18:0] v);
        logic signed [18:0] t;
        t = (v + 19'sd4) >>> 3;
        return (t > 19'sd32767) ? 16'sd32767 : (t < -19'sd32768) ? -16'sd32768 : 16'(t);
    endfunction
    function automatic logic [5:0] brev(input logic [5:0] v);
        return {v[0], v[1], v[2], v[3], v[4], v[5]};
    endfunction
    always_ff @(posedge clk) begin
        if (f_out_v) begin
            y_r[{yw_bank, brev(f_pos)}] <= r3sat(f_out_r);
            y_i[{yw_bank, brev(f_pos)}] <= r3sat(f_out_i);
        end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin yw_bank <= 1'b0; yw_cnt <= '0; win_done <= 1'b0; end
        else begin
            win_done <= f_out_v && yw_cnt == 6'd63;
            if (f_out_v) begin
                yw_cnt <= yw_cnt + 1'b1;
                if (yw_cnt == 6'd63) yw_bank <= !yw_bank;
            end
        end
    end

    // ---- channel estimate, equaliser, demapper -----------------------------------------------------
    logic signed [16:0] h_r [64];
    logic signed [16:0] h_i [64];
    logic [1:0]         n_done;               // windows whose results are complete, not yet eq'd
    logic               yr_bank;              // the bank the eq works on
    typedef enum logic [3:0] {E_IDLE, E_LTS1, E_H, E_HSUM, E_PIL, E_PIL2, E_CORD, E_TRIG, E_DATA, E_WAIT, E_FIN} est_t;
    est_t               est;
    logic [6:0]         ei;                   // bin / step counter
    logic [39:0]        asum;
    logic [4:0]         rsh;                  // the packet's shift r
    logic [1:0]         kind_now;
    logic [6:0]         pol_now;
    logic signed [20:0] psum_r, psum_i;
    logic               cor_start, cor_done;
    logic signed [15:0] cor_a;
    logic signed [11:0] rc, rs;               // the rotation back (cos, sin)
    logic               eq_issue;             // a bin goes into the eq pipeline this clock
    logic [5:0]         eq_bin;
    logic               eq_pilot;             // ... and it is a pilot
    logic               eq_neg;               // pilot sign negative
    logic [5:0]         eq_d;                 // data subcarrier number
    logic               s_wbank;              // soft bank being written

    wf_cordic u_cordic (.clk, .rst_n, .start (cor_start), .x_in (24'(psum_r)), .y_in (24'(psum_i)),
                        .done (cor_done), .angle (cor_a));

    assign kind_now = q_kind[q_rp];
    assign pol_now  = q_pol[q_rp];

    // H for long training 2 (one bin a clock, bins 0..63; the unused ones are never read)
    logic signed [16:0] hs_r, hs_i;
    always_comb begin
        hs_r = 17'(y_r[{1'b0, ei[5:0]}]) + 17'(y_r[{1'b1, ei[5:0]}]);
        hs_i = 17'(y_i[{1'b0, ei[5:0]}]) + 17'(y_i[{1'b1, ei[5:0]}]);
        if (LTS_NEG[ei[5:0]]) begin hs_r = -hs_r; hs_i = -hs_i; end
    end
    logic [33:0] hsq;
    assign hsq = 34'(h_r[ei[5:0]] * h_r[ei[5:0]]) + 34'(h_i[ei[5:0]] * h_i[ei[5:0]]);

    always_ff @(posedge clk)
        if (est == E_H && LTS_USED[ei[5:0]]) begin
            h_r[ei[5:0]] <= hs_r >>> 1;
            h_i[ei[5:0]] <= hs_i >>> 1;
        end

    // eq pipeline, stage 1: read Y and H
    logic               q1_v, q1_pil, q1_neg;
    logic [5:0]         q1_d;
    logic signed [15:0] q1_yr, q1_yi;
    logic signed [16:0] q1_hr, q1_hi;
    // stage 2: products
    logic               q2_v, q2_pil, q2_neg;
    logic [5:0]         q2_d;
    logic signed [33:0] q2_zr, q2_zi;
    logic [33:0]        q2_a;
    // stage 3: shifted, saturated
    logic               q3_v, q3_pil, q3_neg;
    logic [5:0]         q3_d;
    logic signed [17:0] q3_zr, q3_zi;
    logic [17:0]        q3_a;
    // stage 4: rotation products, threshold products
    logic               q4_v;
    logic [5:0]         q4_d;
    logic signed [29:0] q4_p1, q4_p2, q4_p3, q4_p4;
    logic [33:0]        q4_t16, q4_t64;
    // stage 5: rotated, thresholds
    logic               q5_v;
    logic [5:0]         q5_d;
    logic signed [19:0] q5_r, q5_i;
    logic signed [19:0] q5_a16, q5_a64;
    // stage 6: soft values -> soft RAM
    logic               q6_v;
    logic [5:0]         q6_d;
    logic [35:0]        q6_w;

    function automatic logic signed [17:0] sat18(input logic signed [33:0] v);
        return (v > 34'sd131071) ? 18'sd131071 : (v < -34'sd131072) ? -18'sd131072 : 18'(v);
    endfunction
    function automatic logic signed [5:0] sfv(input logic signed [20:0] v, input int sh);
        logic signed [20:0] t;
        t = (v + (21'sd1 <<< (sh - 1))) >>> sh;
        return (t > 21'sd31) ? 6'sd31 : (t < -21'sd31) ? -6'sd31 : 6'(t);
    endfunction
    function automatic logic signed [20:0] absv(input logic signed [20:0] v);
        return v[20] ? -v : v;
    endfunction

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            q1_v <= 1'b0; q2_v <= 1'b0; q3_v <= 1'b0; q4_v <= 1'b0; q5_v <= 1'b0; q6_v <= 1'b0;
        end else begin
            q1_v <= eq_issue; q2_v <= q1_v; q3_v <= q2_v; q4_v <= q3_v && !q3_pil; q5_v <= q4_v; q6_v <= q5_v;
        end
    end
    always_ff @(posedge clk) begin
        // 1
        q1_pil <= eq_pilot; q1_neg <= eq_neg; q1_d <= eq_d;
        q1_yr <= y_r[{yr_bank, eq_bin}]; q1_yi <= y_i[{yr_bank, eq_bin}];
        q1_hr <= h_r[eq_bin]; q1_hi <= h_i[eq_bin];
        // 2: Z = Y conj(H), A = |H|^2
        q2_pil <= q1_pil; q2_neg <= q1_neg; q2_d <= q1_d;
        q2_zr <= 34'(q1_yr * q1_hr) + 34'(q1_yi * q1_hi);
        q2_zi <= 34'(q1_yi * q1_hr) - 34'(q1_yr * q1_hi);
        q2_a  <= 34'(q1_hr * q1_hr) + 34'(q1_hi * q1_hi);
        // 3: >> r
        q3_pil <= q2_pil; q3_neg <= q2_neg; q3_d <= q2_d;
        q3_zr <= sat18(q2_zr >>> rsh);
        q3_zi <= sat18(q2_zi >>> rsh);
        q3_a  <= ((q2_a >> rsh) > 34'd262143) ? 18'd262143 : 18'(q2_a >> rsh);
        // 4: rotate back by the common phase; thresholds
        q4_d  <= q3_d;
        q4_p1 <= q3_zr * rc; q4_p2 <= q3_zi * rs; q4_p3 <= q3_zr * rs; q4_p4 <= q3_zi * rc;
        q4_t16 <= 34'(q3_a) * 34'(K16);
        q4_t64 <= 34'(q3_a) * 34'(K64);
        // 5
        q5_d   <= q4_d;
        q5_r   <= 20'((31'(q4_p1) - 31'(q4_p2) + 31'sd1024) >>> 11);
        q5_i   <= 20'((31'(q4_p3) + 31'(q4_p4) + 31'sd1024) >>> 11);
        q5_a16 <= 20'(q4_t16 >> 15);
        q5_a64 <= 20'(q4_t64 >> 15);
        // 6: demap (positive = bit 1)
        q6_d <= q5_d;
        begin
            logic signed [20:0] vr, vi, t16, t64, ar, ai;
            vr = 21'(q5_r); vi = 21'(q5_i); t16 = 21'(q5_a16); t64 = 21'(q5_a64);
            ar = absv(vr); ai = absv(vi);
            q6_w <= '0;
            case (nbpsc)
                3'd1: q6_w[5:0] <= sfv(vr, 9);
                3'd2: q6_w[11:0] <= {sfv(vi, 9), sfv(vr, 9)};
                3'd4: q6_w[23:0] <= {sfv(t16 - ai, 8), sfv(vi, 8), sfv(t16 - ar, 8), sfv(vr, 8)};
                default: q6_w <= {sfv(t64 - absv(ai - 2 * t64), 7), sfv(2 * t64 - ai, 7), sfv(vi, 7),
                                  sfv(t64 - absv(ar - 2 * t64), 7), sfv(2 * t64 - ar, 7), sfv(vr, 7)};
            endcase
        end
    end

    // the soft RAM
    logic [35:0] soft_mem [128];
    always_ff @(posedge clk) begin
        if (q6_v) soft_mem[{s_wbank, q6_d}] <= q6_w;
        soft_rdata <= soft_mem[soft_raddr];
    end

    // eq sequencer
    always_comb begin
        eq_issue = 1'b0; eq_bin = '0; eq_pilot = 1'b0; eq_neg = 1'b0; eq_d = '0;
        if (est == E_PIL && ei < 7'd4) begin
            eq_issue = 1'b1; eq_pilot = 1'b1; eq_bin = PILOT_BIN[ei[1:0]];
            eq_neg   = PILOT_NEG[ei[1:0]] ^ POL_NEG[pol_now];
        end else if (est == E_DATA && ei < 7'd48) begin
            eq_issue = 1'b1; eq_bin = DATA_BIN[ei[5:0]]; eq_d = ei[5:0];
        end
    end
    assign post_idle = est == E_IDLE && n_done == 0 && q_n == 0 && !win_done;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            est <= E_IDLE; ei <= '0; asum <= '0; rsh <= '0; n_done <= '0; yr_bank <= 1'b0; q_rp <= 1'b0;
            psum_r <= '0; psum_i <= '0; cor_start <= 1'b0; rc <= '0; rs <= '0; y_release2 <= 1'b0; y_release1 <= 1'b0;
            eq_done_sym <= 1'b0; sym_valid <= 1'b0; sym_bank <= 1'b0; s_wbank <= 1'b0;
        end else begin
            cor_start <= 1'b0; y_release2 <= 1'b0; y_release1 <= 1'b0; eq_done_sym <= 1'b0; sym_valid <= 1'b0;
            n_done <= n_done + (win_done ? 2'd1 : 2'd0) - ((est == E_IDLE && n_done != 0) ? 2'd1 : 2'd0);
            case (est)
                E_IDLE: if (n_done != 0) begin
                    ei <= '0;
                    case (kind_now)
                        W_LTS1:  est <= E_LTS1;
                        W_LTS2:  est <= E_H;
                        default: begin est <= E_PIL; psum_r <= '0; psum_i <= '0; end
                    endcase
                end
                E_LTS1: begin                  // keep its bank for long training 2
                    est <= E_FIN;
                end
                E_H: begin
                    ei <= ei + 1'b1;
                    if (ei == 7'd63) begin est <= E_HSUM; ei <= '0; asum <= '0; end
                end
                E_HSUM: begin                  // sum |H|^2 over the used bins
                    if (LTS_USED[ei[5:0]]) asum <= asum + 40'(hsq);
                    ei <= ei + 1'b1;
                    if (ei == 7'd63) begin
                        est <= E_WAIT; ei <= '0;
                    end
                end
                E_WAIT: begin                  // r from the sum (one clock), free both banks
                    automatic logic [33:0] q = 34'(asum >> 6);
                    automatic int p = 0;
                    for (int b = 0; b < 34; b++) if (q[b]) p = b;
                    rsh <= (p > 12) ? 5'(p - 12) : 5'd0;
                    y_release2 <= 1'b1;
                    eq_done_sym <= 1'b1;
                    yr_bank <= !yr_bank;
                    q_rp <= !q_rp;
                    est <= E_IDLE;
                end
                E_PIL: begin
                    if (ei < 7'd4) ei <= ei + 1'b1;
                    if (q3_v && q3_pil) begin
                        psum_r <= q3_neg ? psum_r - 21'(q3_zr) : psum_r + 21'(q3_zr);
                        psum_i <= q3_neg ? psum_i - 21'(q3_zi) : psum_i + 21'(q3_zi);
                        if (ei == 7'd4 && !q2_v) est <= E_PIL2;
                    end
                end
                E_PIL2: begin est <= E_CORD; cor_start <= 1'b1; end     // (psum has all four now)
                E_CORD: if (cor_done) est <= E_TRIG;
                E_TRIG: begin
                    automatic logic [23:0] idx = -(24'(cor_a) <<< 8);
                    automatic logic [9:0]  ti  = 10'((idx + 24'd8192) >> 14);
                    rc <= COS_T[ti]; rs <= SIN_T[ti];
                    est <= E_DATA; ei <= '0;
                end
                E_DATA: begin
                    if (ei < 7'd48) ei <= ei + 1'b1;
                    if (q6_v && q6_d == 6'd47) begin
                        sym_valid <= 1'b1; sym_bank <= s_wbank; s_wbank <= !s_wbank;
                        est <= E_FIN; ei <= '0;
                    end
                end
                E_FIN: begin
                    if (kind_now != W_LTS1) y_release1 <= 1'b1;    // (long training 1's bank waits for H)
                    eq_done_sym <= 1'b1;
                    yr_bank <= !yr_bank;
                    q_rp <= !q_rp;
                    est <= E_IDLE;
                end
                default: est <= E_IDLE;
            endcase
        end
    end
endmodule
