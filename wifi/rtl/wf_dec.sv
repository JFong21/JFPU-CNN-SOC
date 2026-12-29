// Decoder of the 802.11a/g receiver: soft bits in, PSDU bytes and a report out. wf_model.py's
// decode / Viterbi / SIGNAL check / descrambler / CRC, bit for bit.
//
//   reader     coded bit k of a symbol comes from subcarrier d, bit b of the soft RAM (the
//              deinterleaver table); punctured positions are filled with 0 (no information),
//              giving one (A, B) soft pair per trellis step
//   ACS        64 add-compare-select units, one trellis step a clock; path metrics are PM_W
//              bits and wrap (compared by the sign of the difference); the 64 decision bits of
//              each step go into a 512-step RAM
//   traceback  from state 0 every TB_B steps: TB_D steps back to settle, then TB_B bits out;
//              and from state 0 at the last step T (the tail bits put the encoder there), back
//              to the first bit not yet out. One step a clock, beside the ACS (which waits if a
//              traceback is due while the previous one is still running)
//   output     SIGNAL: 24 bits -> rate, length, parity -> the engine (number of symbols) or a
//              "bad SIGNAL" report. DATA: descramble (the first 7 SERVICE bits are the
//              scrambler's own sequence), PSDU bytes LSB first into the output buffer, CRC-32
//              over them (residue 0xDEBB20E3 over data + FCS = right)
module wf_dec import wf_pkg::*; (
    input  logic               clk,
    input  logic               rst_n,
    input  logic               start,          // a packet: SIGNAL comes first
    input  logic [SW-1:0]      npk,
    input  logic signed [23:0] cfo,
    input  logic               sym_valid,      // the engine wrote a symbol into soft bank sym_bank
    output logic [6:0]         soft_raddr,
    input  logic [35:0]        soft_rdata,
    output logic               bank_free,
    output logic               sig_done,
    output logic               sig_ok,
    output logic [2:0]         sig_nbpsc,
    output logic [15:0]        sig_nsym,
    // PSDU bytes into the output buffer
    output logic               ob_we,
    output logic [11:0]        ob_addr,
    output logic [7:0]         ob_data,
    // the report, one clock
    output logic               rep_valid,
    output logic [1:0]         rep_status,
    output logic [5:0]         rep_mbps,
    output logic [11:0]        rep_len,
    output logic [SW-1:0]      rep_npk,
    output logic signed [23:0] rep_cfo,
    output logic [23:0]        rep_signal,
    input  logic               obuf_free,      // an output buffer is free
    output logic               ready,          // may start a packet
    output logic               busy
);
    typedef enum logic [1:0] {M_IDLE, M_SIG, M_DATA, M_END} mode_t;
    mode_t        mode;
    logic [2:0]   nbpsc;
    logic [1:0]   punct;
    logic [8:0]   ncbps;
    logic [15:0]  T;                          // trellis steps of this field
    logic [15:0]  nsym_left;                  // symbols still to read
    logic [11:0]  len;
    logic [5:0]   mbps;
    logic [23:0]  sigbits;
    logic [SW-1:0] p_npk;
    logic signed [23:0] p_cfo;

    assign ready = mode == M_IDLE && obuf_free;
    assign busy  = mode != M_IDLE;

    // ---- reader ------------------------------------------------------------------------------
    logic [1:0]  pend;                        // symbols written, not yet read
    logic        rb;                          // bank being read
    logic [8:0]  k;
    logic [1:0]  q;                           // position in the puncturing pattern
    logic [2:0]  fifo_n;                      // soft pairs waiting for the ACS
    logic [1:0]  infl;                        // reads in flight
    logic        r1_v, r2_v, r1_last, r2_last;
    logic [2:0]  r1_b, r2_b;
    logic [1:0]  r1_q, r2_q;
    logic        rd_go;
    logic [8:0]  dent;                        // {d, b} of coded bit k
    always_comb begin
        case (nbpsc)
            3'd1:    dent = DEINT1[k[5:0]];
            3'd2:    dent = DEINT2[k[6:0]];
            3'd4:    dent = DEINT4[k[7:0]];
            default: dent = DEINT6[k];
        endcase
    end
    assign rd_go = mode != M_IDLE && pend != 0 && (3'(fifo_n) + 3'(infl)) <= 3'd2;

    // the pair FIFO
    logic signed [5:0] fa [4];
    logic signed [5:0] fb [4];
    logic [1:0]        fw, fr;
    logic signed [5:0] hold_a;
    logic              push, pop;
    logic signed [5:0] push_a, push_b;
    logic signed [5:0] r2_val;
    assign r2_val = $signed(soft_rdata[6 * r2_b +: 6]);
    always_comb begin
        push = 1'b0; push_a = '0; push_b = '0;
        if (r2_v) begin
            case (r2_q)
                2'd0: ;                                               // A, wait for B
                2'd1: begin push = 1'b1; push_a = hold_a; push_b = r2_val; end
                2'd2: begin push = 1'b1; push_a = r2_val; push_b = '0; end   // B stolen
                default: begin push = 1'b1; push_a = '0; push_b = r2_val; end // A stolen
            endcase
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pend <= '0; rb <= 1'b0; k <= '0; q <= '0; infl <= '0; r1_v <= 1'b0; r2_v <= 1'b0; r1_last <= 1'b0;
            r2_last <= 1'b0; r1_b <= '0; r2_b <= '0; r1_q <= '0; r2_q <= '0; soft_raddr <= '0; hold_a <= '0;
            bank_free <= 1'b0; fw <= '0;
        end else begin
            bank_free <= 1'b0;
            pend <= pend + (sym_valid ? 2'd1 : 2'd0) - ((rd_go && k == ncbps - 1'b1) ? 2'd1 : 2'd0);
            r1_v <= rd_go;
            r2_v <= r1_v;
            r2_b <= r1_b; r2_q <= r1_q; r2_last <= r1_last;
            infl <= infl + (rd_go ? 2'd1 : 2'd0) - (r2_v ? 2'd1 : 2'd0);
            if (rd_go) begin
                soft_raddr <= {rb, dent[8:3]};
                r1_b <= dent[2:0];
                r1_q <= q;
                r1_last <= k == ncbps - 1'b1;
                if (k == ncbps - 1'b1) begin k <= '0; rb <= !rb; end
                else k <= k + 1'b1;
                case (punct)
                    2'd0:    q <= (q == 2'd1) ? 2'd0 : 2'd1;
                    2'd1:    q <= (q == 2'd2) ? 2'd0 : q + 1'b1;
                    default: q <= q + 1'b1;
                endcase
            end
            if (r2_v && r2_q == 2'd0) hold_a <= r2_val;
            if (r2_v && r2_last) bank_free <= 1'b1;
            if (push) fw <= fw + 1'b1;
            if (start || (sig_done && sig_ok)) begin q <= '0; end
        end
    end

    // the FIFO's storage: no reset (inside the reset block it would need set/reset flops)
    always_ff @(posedge clk) if (push) begin fa[fw] <= push_a; fb[fw] <= push_b; end

    // ---- ACS ------------------------------------------------------------------------------------
    localparam int PW = PM_W;
    logic [PW-1:0] pm [64];
    logic [15:0]   t;                         // steps done
    logic [6:0]    c96;                       // t mod TB_B
    logic [63:0]   dmem [512];                // decisions
    logic [63:0]   dec_w;
    logic [PW-1:0] npm [64];
    logic          tb_busy, tb_go, is_blk, is_fin, acs_go, discard;
    logic [15:0]   t1;
    assign t1      = t + 1'b1;
    assign is_blk  = (c96 == 7'(TB_B - 1)) && t1 >= 16'(TB_D + TB_B) && t1 < T;
    assign is_fin  = t1 == T;
    assign discard = fifo_n != 0 && t == T;
    assign acs_go  = fifo_n != 0 && t != T && !(tb_busy && (is_blk || is_fin)) && (mode == M_SIG || mode == M_DATA);
    assign pop     = acs_go || discard || (mode == M_END && fifo_n != 0 && !acs_go);

    always_comb begin
        for (int ns = 0; ns < 64; ns++) begin
            logic [PW-1:0] c0, c1, d;
            logic signed [PW-1:0] sa, sb, bm0, bm1;
            logic [6:0] w0, w1;
            sa = PW'(fa[fr]); sb = PW'(fb[fr]);
            w0 = {6'(ns), 1'b0}; w1 = {6'(ns), 1'b1};
            bm0 = ((^(w0 & 7'o133)) ? sa : -sa) + ((^(w0 & 7'o171)) ? sb : -sb);
            bm1 = ((^(w1 & 7'o133)) ? sa : -sa) + ((^(w1 & 7'o171)) ? sb : -sb);
            c0 = pm[{ns[4:0], 1'b0}] + bm0;
            c1 = pm[{ns[4:0], 1'b1}] + bm1;
            d  = c0 - c1;
            dec_w[ns] = d[PW-1];
            npm[ns]   = d[PW-1] ? c1 : c0;
        end
    end

    logic          pm_init;
    assign pm_init = start || (sig_done && sig_ok);
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            t <= '0; c96 <= '0; fr <= '0; fifo_n <= '0;
            for (int i = 0; i < 64; i++) pm[i] <= '0;
        end else begin
            fifo_n <= fifo_n + (push ? 3'd1 : 3'd0) - (pop ? 3'd1 : 3'd0);
            if (pop) fr <= fr + 1'b1;
            if (pm_init) begin
                t <= '0; c96 <= '0;
                for (int i = 0; i < 64; i++) pm[i] <= (i == 0) ? '0 : PW'(PM_INIT);
            end else if (acs_go) begin
                t   <= t1;
                c96 <= (c96 == 7'(TB_B - 1)) ? 7'd0 : c96 + 1'b1;
                for (int i = 0; i < 64; i++) pm[i] <= npm[i];
            end
        end
    end
    always_ff @(posedge clk) if (acs_go) dmem[t[8:0]] <= dec_w;

    // ---- traceback --------------------------------------------------------------------------------
    logic [15:0] tb_tt, tb_lo, tb_hi, done_to;
    logic [5:0]  tb_s;
    logic        tb_rv;                       // a decision word arrives this clock (for step tb_rt - 1)
    logic [15:0] tb_rt;
    logic [63:0] tb_word;
    logic        bit_we;
    logic [8:0]  bit_wa;
    logic        bit_wd;
    assign tb_go = acs_go && (is_blk || is_fin);
    always_ff @(posedge clk) tb_word <= dmem[9'(tb_tt - 1'b1)];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tb_busy <= 1'b0; tb_tt <= '0; tb_lo <= '0; tb_hi <= '0; done_to <= '0; tb_s <= '0; tb_rv <= 1'b0;
            tb_rt <= '0; bit_we <= 1'b0; bit_wa <= '0; bit_wd <= 1'b0;
        end else begin
            bit_we <= 1'b0;
            if (pm_init) done_to <= '0;
            if (tb_go) begin
                tb_busy <= 1'b1;
                tb_tt   <= t1;
                tb_lo   <= is_fin ? done_to : t1 - 16'(TB_D + TB_B);
                tb_hi   <= is_fin ? t1 : t1 - 16'(TB_D);
                tb_s    <= '0;
                tb_rv   <= 1'b0;
            end else if (tb_busy) begin
                // issue the read of step tb_tt - 1 (its word arrives next clock)
                tb_rv <= tb_tt != tb_lo;
                tb_rt <= tb_tt;
                if (tb_tt != tb_lo) tb_tt <= tb_tt - 1'b1;
                if (tb_rv) begin
                    if (tb_rt <= tb_hi) begin bit_we <= 1'b1; bit_wa <= 9'(tb_rt - 1'b1); bit_wd <= tb_s[5]; end
                    tb_s <= {tb_s[4:0], tb_word[tb_s]};
                    if (tb_rt == tb_lo + 1'b1) begin tb_busy <= 1'b0; tb_rv <= 1'b0; done_to <= tb_hi; end
                end
            end
        end
    end

    // ---- output -----------------------------------------------------------------------------------
    logic        bitmem [512];
    always_ff @(posedge clk) if (bit_we) bitmem[bit_wa] <= bit_wd;
    logic [15:0] o;
    logic        ob;
    logic [6:0]  xs;                          // scrambler sequence, newest in bit 0
    logic [7:0]  by;
    logic [31:0] crc;
    logic        o_go;
    assign ob   = bitmem[o[8:0]];
    assign o_go = (mode == M_SIG || mode == M_DATA) && !pm_init && o < done_to && !(bit_we && bit_wa == o[8:0]);

    // number of symbols: ceil(T / ndbps) by a 16-step restoring division
    logic        dv_busy;
    logic [4:0]  dv_i;
    logic [15:0] dv_n, dv_q;
    logic [16:0] dv_r;
    logic [7:0]  dv_d;
    rate_t       ri;
    assign ri = rate_info(sigbits[3:0]);

    logic [31:0] crc_n;
    logic        dbit, xbit;
    always_comb begin
        xbit  = (o < 16'd7) ? ob : (xs[6] ^ xs[3]);
        dbit  = ob ^ xbit;
        crc_n = (crc >> 1) ^ (((crc[0] ^ dbit)) ? 32'hEDB88320 : 32'd0);
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mode <= M_IDLE; nbpsc <= 3'd1; punct <= '0; ncbps <= 9'd48; T <= 16'd24; nsym_left <= '0; len <= '0;
            mbps <= '0; sigbits <= '0; p_npk <= '0; p_cfo <= '0; o <= '0; xs <= '0; by <= '0; crc <= '1;
            sig_done <= 1'b0; sig_ok <= 1'b0; sig_nbpsc <= '0; sig_nsym <= '0; ob_we <= 1'b0; ob_addr <= '0;
            ob_data <= '0; rep_valid <= 1'b0; rep_status <= '0; rep_mbps <= '0; rep_len <= '0; rep_npk <= '0;
            rep_cfo <= '0; rep_signal <= '0; dv_busy <= 1'b0; dv_i <= '0; dv_n <= '0; dv_q <= '0; dv_r <= '0; dv_d <= '0;
        end else begin
            sig_done <= 1'b0; ob_we <= 1'b0; rep_valid <= 1'b0;
            if (start) begin
                mode <= M_SIG; nbpsc <= 3'd1; punct <= 2'd0; ncbps <= 9'd48; T <= 16'd24; nsym_left <= 16'd1;
                o <= '0; sigbits <= '0; p_npk <= npk; p_cfo <= cfo;
            end
            if (rd_go && k == ncbps - 1'b1) nsym_left <= nsym_left - 1'b1;
            case (mode)
                M_SIG: begin
                    if (o_go) begin
                        sigbits[o[4:0]] <= ob;
                        o <= o + 1'b1;
                    end
                    if (o == 16'd24 && !dv_busy && !sig_done) begin
                        // the SIGNAL field is in
                        automatic logic ok = (^sigbits[17:0]) == 1'b0 && ri.ok && !sigbits[4] && sigbits[16:5] != 0;
                        if (!ok) begin
                            sig_done <= 1'b1; sig_ok <= 1'b0;
                            rep_valid <= 1'b1; rep_status <= ST_SIGNAL; rep_mbps <= '0; rep_len <= '0;
                            rep_npk <= p_npk; rep_cfo <= p_cfo; rep_signal <= sigbits;
                            mode <= M_END;
                        end else begin
                            dv_busy <= 1'b1; dv_i <= '0; dv_d <= ri.ndbps;
                            dv_n <= 16'd16 + {sigbits[16:5], 3'b000} + 16'd6 + 16'(ri.ndbps) - 1'b1;
                            dv_r <= '0; dv_q <= '0;
                            len <= sigbits[16:5]; mbps <= ri.mbps; nbpsc <= ri.nbpsc; punct <= ri.punct;
                            ncbps <= 9'(6'd48 * ri.nbpsc);
                            T <= 16'd16 + {sigbits[16:5], 3'b000} + 16'd6;
                            o <= 16'd25;       // (marks "dividing")
                        end
                    end
                    if (dv_busy) begin
                        automatic logic [16:0] r2 = {dv_r[15:0], dv_n[15]};
                        if (r2 >= 17'(dv_d)) begin dv_r <= r2 - 17'(dv_d); dv_q <= {dv_q[14:0], 1'b1}; end
                        else begin dv_r <= r2; dv_q <= {dv_q[14:0], 1'b0}; end
                        dv_n <= {dv_n[14:0], 1'b0};
                        dv_i <= dv_i + 1'b1;
                        if (dv_i == 5'd15) begin
                            automatic logic [15:0] nq = {dv_q[14:0], (r2 >= 17'(dv_d))};
                            dv_busy <= 1'b0;
                            sig_done <= 1'b1; sig_ok <= 1'b1; sig_nbpsc <= nbpsc; sig_nsym <= nq;
                            nsym_left <= nq;
                            mode <= M_DATA; o <= '0; xs <= '0; crc <= '1;
                        end
                    end
                end
                M_DATA: begin
                    if (o_go && o < 16'd16 + {len, 3'b000}) begin
                        o  <= o + 1'b1;
                        xs <= {xs[5:0], xbit};
                        if (o >= 16'd16) begin
                            by  <= {dbit, by[7:1]};
                            crc <= crc_n;
                            if (o[2:0] == 3'd7) begin
                                ob_we <= 1'b1; ob_addr <= 12'((o - 16'd16) >> 3); ob_data <= {dbit, by[7:1]};
                            end
                            if (o == 16'd15 + {len, 3'b000}) begin
                                rep_valid  <= 1'b1;
                                rep_status <= (len >= 12'd4 && crc_n == 32'hDEBB20E3) ? ST_OK : ST_FCS;
                                rep_mbps <= mbps; rep_len <= len; rep_npk <= p_npk; rep_cfo <= p_cfo;
                                rep_signal <= sigbits;
                                mode <= M_END;
                            end
                        end
                    end
                end
                M_END: begin                   // let the reader and the trellis finish the packet
                    if (nsym_left == 0 && pend == 0 && infl == 0 && !r1_v && !r2_v && fifo_n == 0 && !tb_busy && !push)
                        mode <= M_IDLE;
                end
                default: ;
            endcase
        end
    end
endmodule
