// The parser of the hardware MPEG-1 decoder: start codes, the sequence / picture / slice headers,
// macroblock headers and vectors, and the coefficient codes (one coefficient a clock), with the
// dequantizer behind it. It hands the reconstruction unit (mp_recon) one command per 8x8 block,
// and writes each coded block's coefficients into one of mp_recon's two coefficient buffers
// first, so it can parse the next block while the last one is being reconstructed.
//
// mpeg/model/mp_model.py is the specification (the rules for damaged data are in its header). The
// parser reads a code only when all of its bits are in the bit reader's window; with fewer, it
// waits, unless a gap mark follows (mp_bits `gap`), which makes it an error. Every error abandons
// the slice (or header) and starts a search for the next start code.
//
// The bit-reading steps are grouped differently from the model's (a code and its sign or extra
// bits are taken in one clock here), which can only move where an error is noticed within the
// last 24 bits before a gap: the search after the error then starts at a different byte, but a
// start code can't fit in 24 bits before a gap, so it finds the same one.
module mp_vld import mp_pkg::*; (
    input  logic        clk,
    input  logic        rst_n,
    // bit reader (mp_bits)
    input  logic [31:0] win,
    input  logic [5:0]  nb,
    input  logic        gap,
    output logic [4:0]  take,          // bits used this clock (combinational)
    output logic        find,
    input  logic        sc_valid,
    input  logic [7:0]  sc_code,
    output logic        sc_take,
    // frame buffer control (mp_bufctl)
    output logic        pic_req,       // held until pic_gnt
    output logic [1:0]  pic_type,      // 1 I, 2 P, 3 B
    input  logic        pic_gnt,
    input  logic        fref_ok,       // (with pic_gnt) the picture has a forward reference
    input  logic        last_ok,       // a reference exists (a P picture may start)
    input  logic        prev_ok,       // two references exist (a B picture may start)
    output logic        pic_end,       // pulse: the picture is complete (all its writes done)
    output logic        forget,        // pulse: show the last reference, then drop both
    // sequence
    output logic [8:0]  seq_w,
    output logic [7:0]  seq_h,
    output logic [4:0]  mbw,
    output logic [3:0]  mbh,
    output logic [5:0]  seq_rate,      // pictures a second (24, 25, 30, 50 or 60)
    // the reconstruction unit (mp_recon)
    output rcmd_t       cmd,
    output logic        cmd_valid,
    input  logic        cmd_ready,
    input  logic [1:0]  cbusy,
    input  logic        recon_idle,
    output logic        cw_en,         // coefficient write
    output logic        cw_sel,
    output logic [5:0]  cw_pos,
    output logic signed [11:0] cw_val,
    output logic        clr_en,        // zero a coefficient buffer
    output logic        clr_sel,
    // counters
    output logic [31:0] n_pics,        // pictures started
    output logic [31:0] n_err,         // errors (each abandons a slice or header)
    output logic [31:0] n_skip,        // pictures skipped (no references, unsupported)
    output logic [31:0] n_conc,        // macroblocks filled in because they were missing
    output logic        hdr_active     // (debug) a picture is being decoded
);
`include "mp_vlc.svh"

    typedef enum logic [5:0] {
        S_FIND, S_SC, S_ENDP, S_ENDW, S_SEQ0, S_SEQ1, S_SEQ2, S_SEQ3, S_SEQQI, S_SEQ4, S_SEQQN,
        S_SEQOK, S_PIC0, S_PIC1, S_PIC2, S_PIC3, S_PICX, S_PICGO, S_SL0, S_SL1, S_SLX, S_MBA,
        S_MBA2, S_STEP, S_TYPE, S_Q, S_MV, S_CBP, S_BLK, S_DC, S_AC, S_ESC, S_BEND, S_MBEND,
        S_EMIT, S_ERR
    } st_t;
    st_t st, ret;                      // ret: where S_EMIT and the end of a picture go back to

    // ---- what the next start code / end of picture leads to ---------------------------------
    typedef enum logic [1:0] {A_FIND, A_SEQ, A_PIC, A_FORGET} after_t;
    after_t after;

    // ---- state ---------------------------------------------------------------------------------
    logic        seq_ok, just_seq, in_seq;
    logic        qi_def, qn_def;
    logic [7:0]  qi [64];
    logic [7:0]  qn [64];
    logic [6:0]  mi;                   // matrix entry being loaded
    logic [8:0]  nw;                   // header fields being parsed
    logic [7:0]  nh;
    logic [3:0]  nrate;
    logic        pic_active;
    logic [1:0]  ptype;
    logic        fpel_f, fpel_b;
    logic [2:0]  fc_f, fc_b;
    logic        fref_is;              // the current picture has a forward reference
    logic [7:0]  code;                 // the start code being handled
    logic [4:0]  q;
    logic [4:0]  ex;                   // next macroblock not yet decoded (concealment)
    logic [3:0]  ey;
    logic [4:0]  cx;                   // the current macroblock
    logic [3:0]  cy;
    logic        first;                // the slice's first macroblock comes next
    logic [8:0]  inc;                  // address increment (saturates)
    logic [8:0]  skip_left;
    logic [4:0]  flags;
    logic [5:0]  cbp;
    logic [2:0]  blk;
    logic        csel;
    logic signed [10:0] dcp [3];       // DC predictors (11-bit wrap)
    logic signed [10:0] pmv [2][2];    // vector predictors, [direction][x/y]
    logic signed [12:0] mvf_x, mvf_y, mvb_x, mvb_y;  // last decoded vectors, half pels
    logic        prev_intra, prev_fwd, prev_bwd;
    logic        mv_d, mv_k;
    logic        cfirst;               // the next coefficient is a non-intra block's first
    logic [6:0]  ci;                   // coefficient scan index (7 bits: starts at 127 = -1)
    // S_EMIT: macroblock (emx, emy) with no residual, six blocks
    logic [4:0]  emx;
    logic [3:0]  emy;
    logic [2:0]  eblk;
    logic        em_fwd, em_bwd, em_gray, em_conc;
    logic        conc_to_end;          // concealing to the end of the picture (else to cy,cx)

    assign hdr_active = pic_active;
    assign pic_type   = ptype;

    // ---- the codes at the front of the window ---------------------------------------------------
    logic [12:0] d_mba;
    logic [8:0]  d_type;
    logic [10:0] d_cbp;
    logic [9:0]  d_mv;
    logic [8:0]  d_dc;
    logic [18:0] d_dct;
    assign d_mba = vlc_mba(win[31:21]);
    always_comb begin
        case (ptype)
            2'd1:    d_type = vlc_type_i(win[31:26]);
            2'd2:    d_type = vlc_type_p(win[31:26]);
            default: d_type = vlc_type_b(win[31:26]);
        endcase
    end
    assign d_cbp = vlc_cbp(win[31:23]);
    assign d_mv  = vlc_mv(win[31:21]);
    assign d_dc  = (blk < 3'd4) ? vlc_dcl(win[31:24]) : vlc_dcc(win[31:24]);
    assign d_dct = vlc_dct(win[31:16]);

    // a code of `len` bits (valid or not; maxlen = its table's longest): take it, wait, or error
    function automatic logic [1:0] judge(input logic valid, input logic [5:0] len, input logic [5:0] maxlen,
                                         input logic [5:0] have, input logic g);
        // 0 wait, 1 take, 2 error
        if (valid) return (len <= have) ? 2'd1 : (g ? 2'd2 : 2'd0);
        if (have >= maxlen) return 2'd2;
        return g ? 2'd2 : 2'd0;
    endfunction
    function automatic logic [1:0] fixed(input logic [5:0] len, input logic [5:0] have, input logic g);
        return (len <= have) ? 2'd1 : (g ? 2'd2 : 2'd0);
    endfunction

    // the vector being decoded (S_MV)
    logic [3:0]  mv_lc;
    logic [4:0]  mv_mag;
    logic [2:0]  mv_shift;
    logic [5:0]  mv_len;
    logic        mv_sign;
    logic [5:0]  mv_r;
    logic signed [10:0] mv_pred, mv_new;
    always_comb begin
        /* verilator lint_off UNUSEDSIGNAL */
        logic [31:0] after_sign;    // (only the top bits)
        /* verilator lint_on UNUSEDSIGNAL */
        logic [11:0] delta;
        logic signed [15:0] sum, t;
        logic [3:0]  bits;
        mv_lc    = d_mv[8:5];
        mv_mag   = d_mv[4:0];
        mv_shift = (mv_d ? fc_b : fc_f) - 3'd1;
        mv_len   = 6'(mv_lc) + ((mv_mag != 0) ? 6'd1 + 6'(mv_shift) : 6'd0);
        mv_sign  = win[5'd31 - 5'(mv_lc)];
        after_sign = win << (mv_lc + 4'd1);
        mv_r     = 6'(after_sign[31:26] >> (3'd6 - mv_shift));
        mv_pred  = pmv[mv_d][mv_k];
        delta    = (12'(mv_mag - 5'd1) << mv_shift | 12'(mv_r)) + 12'd1;
        sum      = 16'(mv_pred) + (mv_sign ? -16'(delta) : 16'(delta));
        bits     = 4'd5 + 4'(mv_shift);
        t        = sum << (5'd16 - 5'(bits));
        mv_new   = (mv_mag == 0) ? mv_pred : 11'(t >>> (5'd16 - 5'(bits)));
    end

    // the DC coefficient being decoded (S_DC)
    logic [3:0]  dc_lc, dc_size;
    logic [5:0]  dc_len;
    logic signed [10:0] dc_new;
    logic [1:0]  dc_comp;
    always_comb begin
        /* verilator lint_off UNUSEDSIGNAL */
        logic [31:0] after_code;
        /* verilator lint_on UNUSEDSIGNAL */
        logic [8:0]  v;
        logic signed [11:0] diff;
        dc_lc      = d_dc[7:4];
        dc_size    = d_dc[3:0];
        dc_len     = 6'(dc_lc) + 6'(dc_size);
        after_code = win << dc_lc;
        v          = 9'(after_code[31:23] >> (4'd9 - dc_size));
        if (dc_size == 0)              diff = '0;
        else if (v[dc_size - 4'd1])    diff = 12'(v);
        else                           diff = 12'(v) - (12'd1 << dc_size) + 12'd1;
        dc_comp    = (blk < 3'd4) ? 2'd0 : 2'(blk - 3'd3);
        dc_new     = 11'(12'(dcp[dc_comp]) + diff);
    end

    // the coefficient being decoded (S_AC / S_ESC)
    logic        ac_one;                // a non-intra block's first coefficient '1s'
    logic [4:0]  ac_lc;
    logic [5:0]  ac_run;
    logic [8:0]  ac_mag;
    logic        ac_neg;
    logic [7:0]  esc_l8;
    logic        esc_ext;
    logic signed [9:0] lv;
    always_comb begin
        lv      = '0;
        ac_one  = cfirst && win[31];
        ac_lc   = d_dct[17:13];
        esc_l8  = win[25:18];
        esc_ext = esc_l8 == 8'h00 || esc_l8 == 8'h80;
        ac_run  = '0; ac_mag = '0; ac_neg = 1'b0;
        if (st == S_ESC) begin
            ac_run = win[31:26];
            if (esc_l8 == 8'h00)      lv = 10'(win[17:10]);
            else if (esc_l8 == 8'h80) lv = 10'(win[17:10]) - 10'sd256;
            else                      lv = 10'($signed(esc_l8));
            ac_neg = lv < 0;
            ac_mag = ac_neg ? 9'(-lv) : 9'(lv);
        end else if (ac_one) begin
            ac_neg = win[30]; ac_mag = 9'd1;
        end else begin
            ac_run = 6'(d_dct[10:6]); ac_mag = 9'(d_dct[5:0]); ac_neg = win[5'd31 - ac_lc];
        end
    end
    logic [6:0] ci_next;
    assign ci_next = ci + 7'(ac_run) + 7'd1;

    // ---- dequantizer pipeline ---------------------------------------------------------------
    // stage 0 inputs (set by the parser for one clock)
    logic        dq_v, dq_raw, dq_intra, dq_neg;
    logic [5:0]  dq_idx;
    logic [8:0]  dq_mag;
    logic signed [11:0] dq_rawval;
    logic        s1_v, s1_raw, s1_neg, s2_v, s2_raw, s2_neg;
    logic [5:0]  s1_pos, s2_pos;
    logic [7:0]  s1_m, s2_m;
    logic [9:0]  s1_l2;
    logic [4:0]  s1_q;
    logic [14:0] s2_p;
    logic signed [11:0] s1_rv, s2_rv;
    logic        pipe_empty;
    assign pipe_empty = !(dq_v || s1_v || s2_v);
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s1_v <= 1'b0; s2_v <= 1'b0; cw_en <= 1'b0;
        end else begin
            s1_v <= dq_v; s2_v <= s1_v; cw_en <= s2_v;
        end
    end
    always_ff @(posedge clk) begin
        // stage 1: matrix entry and 2|level| (+1)
        s1_raw <= dq_raw; s1_neg <= dq_neg; s1_rv <= dq_rawval; s1_q <= q;
        s1_pos <= ZIGZAG[dq_idx];
        s1_m   <= dq_intra ? (qi_def ? DEF_INTRA_ZZ[dq_idx] : qi[dq_idx]) : (qn_def ? 8'd16 : qn[dq_idx]);
        s1_l2  <= dq_intra ? {dq_mag, 1'b0} : {dq_mag, 1'b1};
        // stage 2: x quantizer
        s2_raw <= s1_raw; s2_neg <= s1_neg; s2_rv <= s1_rv; s2_pos <= s1_pos; s2_m <= s1_m;
        s2_p   <= 15'(s1_l2 * s1_q);
        // stage 3: x matrix, / 16, toward zero to odd, sign, clamp: the coefficient
        begin
            /* verilator lint_off UNUSEDSIGNAL */
            logic [22:0] prod;      // (/16: the low 4 bits go)
            /* verilator lint_on UNUSEDSIGNAL */
            logic [18:0] r;
            prod = s2_p * s2_m;
            r    = prod[22:4];
            if (r != 0 && !r[0]) r = r - 1'b1;
            cw_pos <= s2_pos;
            if (s2_raw)                      cw_val <= s2_rv;
            else if (!s2_neg)                cw_val <= (r > 19'd2047) ? 12'sd2047 : 12'(r);
            else                             cw_val <= (r > 19'd2048) ? -12'sd2048 : -12'(r);
        end
    end
    assign cw_sel = csel;               // (csel is constant while a block's coefficients flow)

    // ---- the parser ------------------------------------------------------------------------------
    logic [1:0] j;                      // judge() result of the current state's read
    logic       slot_free;
    assign slot_free = !cmd_valid || cmd_ready;

    // position after (cx, cy)
    logic [4:0] nx;
    logic [3:0] ny;
    always_comb begin
        if (cx + 5'd1 == mbw) begin nx = '0; ny = cy + 4'd1; end
        else begin nx = cx + 5'd1; ny = cy; end
    end
    logic [4:0] enx;
    logic [3:0] eny;
    always_comb begin
        if (emx + 5'd1 == mbw) begin enx = '0; eny = emy + 4'd1; end
        else begin enx = emx + 5'd1; eny = emy; end
    end

    always_comb begin
        j = 2'd0;
        case (st)
            S_SEQ0:  j = fixed(6'd24, nb, gap);
            S_SEQ1:  j = fixed(6'd8, nb, gap);
            S_SEQ2:  j = fixed(6'd18, nb, gap);
            S_SEQ3:  j = fixed(6'd13, nb, gap);
            S_SEQQI, S_SEQQN: j = fixed(6'd8, nb, gap);
            S_SEQ4:  j = fixed(6'd1, nb, gap);
            S_PIC0:  j = fixed(6'd13, nb, gap);
            S_PIC1:  j = fixed(6'd16, nb, gap);
            S_PIC2, S_PIC3: j = fixed(6'd4, nb, gap);
            S_PICX, S_SLX: j = (nb != 0 && !win[31]) ? 2'd1 : fixed(6'd9, nb, gap);
            S_SL1, S_Q: j = fixed(6'd5, nb, gap);
            S_MBA:   j = judge(d_mba[12], 6'(d_mba[11:8]), 6'd11, nb, gap);
            S_TYPE:  j = judge(d_type[8], 6'(d_type[7:5]), 6'd6, nb, gap);
            S_MV:    j = judge(d_mv[9], mv_len, 6'd11, nb, gap);
            S_CBP:   j = judge(d_cbp[10], 6'(d_cbp[9:6]), 6'd9, nb, gap);
            S_DC:    j = judge(d_dc[8], dc_len, 6'd8, nb, gap);
            S_AC: begin
                if (cfirst && nb == 0)      j = gap ? 2'd2 : 2'd0;
                else if (ac_one)            j = fixed(6'd2, nb, gap);
                else if (d_dct[18] && d_dct[12:11] == 2'd0) j = judge(1'b1, 6'(ac_lc) + 6'd1, 6'd16, nb, gap);
                else                        j = judge(d_dct[18], 6'(ac_lc), 6'd16, nb, gap);
            end
            S_ESC:   j = fixed(esc_ext && nb >= 6'd14 ? 6'd22 : 6'd14, nb, gap);
            default: j = 2'd0;
        endcase
    end


    // bits used this clock: every state that reads takes its code when judge() says 1
    always_comb begin
        take = '0;
        if (j == 2'd1) begin
            case (st)
                S_SEQ0:  take = 5'd24;
                S_SEQ1:  take = 5'd8;
                S_SEQ2:  take = 5'd18;
                S_SEQ3:  take = 5'd13;
                S_SEQQI, S_SEQQN: take = 5'd8;
                S_SEQ4:  take = 5'd1;
                S_PIC0:  take = 5'd13;
                S_PIC1:  take = 5'd16;
                S_PIC2, S_PIC3: take = 5'd4;
                S_PICX, S_SLX: take = win[31] ? 5'd9 : 5'd1;
                S_SL1, S_Q: take = 5'd5;
                S_MBA:   take = (d_mba[7:6] == 2'd0) ? 5'(d_mba[11:8]) : (d_mba[7:6] == 2'd3) ? 5'd0 : 5'd11;
                S_TYPE:  take = 5'(d_type[7:5]);
                S_MV:    take = 5'(mv_len);
                S_CBP:   take = flags[F_PAT] ? 5'(d_cbp[9:6]) : 5'd0;
                S_DC:    take = 5'(dc_len);
                S_AC:    take = ac_one ? 5'd2 : (d_dct[12:11] == 2'd1) ? 5'd2 : (d_dct[12:11] == 2'd2) ? 5'd6 : ac_lc + 5'd1;
                S_ESC:   take = esc_ext ? 5'd22 : 5'd14;
                default: take = '0;
            endcase
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_FIND; ret <= S_FIND; after <= A_FIND;
            find <= 1'b0; sc_take <= 1'b0;
            seq_ok <= 1'b0; just_seq <= 1'b0; in_seq <= 1'b0; qi_def <= 1'b1; qn_def <= 1'b1; mi <= '0;
            seq_w <= '0; seq_h <= '0; mbw <= '0; mbh <= '0; seq_rate <= 6'd30; nw <= '0; nh <= '0; nrate <= '0;
            pic_active <= 1'b0; ptype <= 2'd1; fpel_f <= 1'b0; fpel_b <= 1'b0; fc_f <= 3'd1; fc_b <= 3'd1;
            fref_is <= 1'b0; code <= '0; q <= 5'd1; ex <= '0; ey <= '0; cx <= '0; cy <= '0; first <= 1'b0;
            inc <= '0; skip_left <= '0; flags <= '0; cbp <= '0; blk <= '0; csel <= 1'b0;
            mvf_x <= '0; mvf_y <= '0; mvb_x <= '0; mvb_y <= '0; prev_intra <= 1'b0; prev_fwd <= 1'b0;
            prev_bwd <= 1'b0; mv_d <= 1'b0; mv_k <= 1'b0; cfirst <= 1'b0; ci <= '0;
            emx <= '0; emy <= '0; eblk <= '0; em_fwd <= 1'b0; em_bwd <= 1'b0; em_gray <= 1'b0; em_conc <= 1'b0;
            conc_to_end <= 1'b0;
            pic_req <= 1'b0; pic_end <= 1'b0; forget <= 1'b0;
            cmd <= '0; cmd_valid <= 1'b0; clr_en <= 1'b0; clr_sel <= 1'b0;
            dq_v <= 1'b0; dq_raw <= 1'b0; dq_intra <= 1'b0; dq_neg <= 1'b0; dq_idx <= '0; dq_mag <= '0; dq_rawval <= '0;
            n_pics <= '0; n_err <= '0; n_skip <= '0; n_conc <= '0;
            for (int k = 0; k < 3; k++) dcp[k] <= 11'sd128;
            for (int k = 0; k < 2; k++) begin pmv[k][0] <= '0; pmv[k][1] <= '0; end
            for (int k = 0; k < 64; k++) begin qi[k] <= '0; qn[k] <= '0; end
        end else begin
            find <= 1'b0; sc_take <= 1'b0; pic_end <= 1'b0; forget <= 1'b0; clr_en <= 1'b0; dq_v <= 1'b0;
            if (cmd_valid && cmd_ready) cmd_valid <= 1'b0;
            case (st)
                // ---- start codes ----------------------------------------------------------------
                S_FIND: begin find <= 1'b1; st <= S_SC; end
                S_SC: if (sc_valid && !sc_take && !find) begin
                    sc_take  <= 1'b1;
                    code     <= sc_code;
                    just_seq <= 1'b0;
                    if (sc_code == 8'hB3)      begin after <= A_SEQ;    st <= S_ENDP; end
                    else if (sc_code == 8'hB8) begin after <= A_FIND;   st <= S_ENDP; end
                    else if (sc_code == 8'h00) begin after <= A_PIC;    st <= S_ENDP; end
                    else if (sc_code == 8'hB7) begin after <= A_FORGET; st <= S_ENDP; end
                    else if (sc_code >= 8'h01 && sc_code <= 8'hAF && pic_active) st <= S_SL0;
                    else begin
                        if (sc_code == 8'hB5 && just_seq) seq_ok <= 1'b0;   // MPEG-2: not decoded
                        st <= S_FIND;
                    end
                end
                // ---- end of the picture: fill in what is missing, wait for the last write ---
                S_ENDP: begin
                    if (pic_active) begin
                        conc_to_end <= 1'b1; ret <= S_ENDW; emx <= ex; emy <= ey; eblk <= '0;
                        em_conc <= 1'b1; em_fwd <= fref_is; em_bwd <= 1'b0; em_gray <= !fref_is;
                        st <= S_EMIT;
                    end else begin
                        case (after)
                            A_SEQ:    begin st <= S_SEQ0; in_seq <= 1'b1; end
                            A_PIC:    st <= S_PIC0;
                            A_FORGET: begin forget <= 1'b1; st <= S_FIND; end
                            default:  st <= S_FIND;
                        endcase
                    end
                end
                S_ENDW: if (!cmd_valid && recon_idle) begin
                    pic_end <= 1'b1; pic_active <= 1'b0; st <= S_ENDP;
                end
                // ---- sequence header -------------------------------------------------------------
                S_SEQ0: if (j == 2'd1) begin nw <= win[31:20] > 12'd320 ? 9'd0 : win[28:20];
                            nh <= win[19:8] > 12'd240 ? 8'd0 : win[15:8]; st <= S_SEQ1; end
                        else if (j == 2'd2) st <= S_ERR;
                S_SEQ1: if (j == 2'd1) begin nrate <= win[27:24]; st <= S_SEQ2; end
                        else if (j == 2'd2) st <= S_ERR;
                S_SEQ2: if (j == 2'd1) begin st <= S_SEQ3; end
                        else if (j == 2'd2) st <= S_ERR;
                S_SEQ3: if (j == 2'd1) begin
                            qi_def <= !win[19]; mi <= '0;
                            st <= win[19] ? S_SEQQI : S_SEQ4;
                        end else if (j == 2'd2) st <= S_ERR;
                S_SEQQI: if (j == 2'd1) begin
                            qi[mi[5:0]] <= win[31:24]; mi <= mi + 1'b1;
                            if (mi == 7'd63) st <= S_SEQ4;
                        end else if (j == 2'd2) st <= S_ERR;
                S_SEQ4: if (j == 2'd1) begin
                            qn_def <= !win[31]; mi <= '0;
                            st <= win[31] ? S_SEQQN : S_SEQOK;
                        end else if (j == 2'd2) st <= S_ERR;
                S_SEQQN: if (j == 2'd1) begin
                            qn[mi[5:0]] <= win[31:24]; mi <= mi + 1'b1;
                            if (mi == 7'd63) st <= S_SEQOK;
                        end else if (j == 2'd2) st <= S_ERR;
                S_SEQOK: begin
                    automatic logic ok = nw != 0 && nh != 0;
                    if (!ok || nw != seq_w || nh != seq_h) forget <= 1'b1;
                    seq_w <= nw; seq_h <= nh;
                    mbw <= 5'((nw + 9'd15) >> 4); mbh <= 4'((nh + 8'd15) >> 4);
                    case (nrate)
                        4'd1, 4'd2: seq_rate <= 6'd24;
                        4'd3:       seq_rate <= 6'd25;
                        4'd6:       seq_rate <= 6'd50;
                        4'd7, 4'd8: seq_rate <= 6'd60;
                        default:    seq_rate <= 6'd30;
                    endcase
                    seq_ok <= ok; just_seq <= 1'b1; in_seq <= 1'b0;
                    st <= S_FIND;
                end
                // ---- picture header -----------------------------------------------------------------
                S_PIC0: if (j == 2'd1) begin
                            ptype <= (win[21:19] >= 3'd1 && win[21:19] <= 3'd3) ? win[20:19] : 2'd1;
                            code <= {5'd0, win[21:19]}; st <= S_PIC1; end
                        else if (j == 2'd2) st <= S_ERR;
                S_PIC1: if (j == 2'd1) begin st <= (code[2:0] == 3'd2 || code[2:0] == 3'd3) ? S_PIC2 : S_PICX; end
                        else if (j == 2'd2) st <= S_ERR;
                S_PIC2: if (j == 2'd1) begin fpel_f <= win[31]; fc_f <= win[30:28];
                            st <= (code[2:0] == 3'd3) ? S_PIC3 : S_PICX; end
                        else if (j == 2'd2) st <= S_ERR;
                S_PIC3: if (j == 2'd1) begin fpel_b <= win[31]; fc_b <= win[30:28]; st <= S_PICX; end
                        else if (j == 2'd2) st <= S_ERR;
                S_PICX: if (j == 2'd1) begin
                            if (!win[31]) begin
                                automatic logic ok = seq_ok && (code[2:0] == 3'd1 ||
                                    (code[2:0] == 3'd2 && fc_f != 0 && last_ok) ||
                                    (code[2:0] == 3'd3 && fc_f != 0 && fc_b != 0 && prev_ok));
                                if (ok) begin pic_req <= 1'b1; st <= S_PICGO; end
                                else begin n_skip <= n_skip + 1'b1; st <= S_FIND; end
                            end
                        end else if (j == 2'd2) st <= S_ERR;
                S_PICGO: if (pic_gnt) begin
                    pic_req <= 1'b0; fref_is <= fref_ok; pic_active <= 1'b1; ex <= '0; ey <= '0;
                    n_pics <= n_pics + 1'b1; st <= S_FIND;
                end
                // ---- slice header ------------------------------------------------------------
                S_SL0: if (code > 8'(mbh)) st <= S_ERR; else st <= S_SL1;
                S_SL1: if (j == 2'd1) begin
                            if (win[31:27] == 0) st <= S_ERR;
                            else begin q <= win[31:27]; st <= S_SLX; end
                        end else if (j == 2'd2) st <= S_ERR;
                S_SLX: if (j == 2'd1) begin
                            if (!win[31]) begin
                                for (int k = 0; k < 3; k++) dcp[k] <= 11'sd128;
                                for (int k = 0; k < 2; k++) begin pmv[k][0] <= '0; pmv[k][1] <= '0; end
                                first <= 1'b1; inc <= '0; st <= S_MBA;
                            end
                        end else if (j == 2'd2) st <= S_ERR;
                // ---- macroblock address -----------------------------------------------------------
                S_MBA: if (j == 2'd1) begin
                            case (d_mba[7:6])
                                2'd0: begin inc <= (inc > 9'd400) ? inc : inc + 9'(d_mba[5:0]); st <= S_MBA2; end
                                2'd1: begin inc <= (inc > 9'd400) ? inc : inc + 9'd33; end
                                2'd2: ;                                                        // stuffing
                                default: st <= (first || inc != 0) ? S_ERR : S_FIND;   // slice end
                            endcase
                        end else if (j == 2'd2)
                            // nothing but zero bits before a gap mark after a macroblock: stuffing,
                            // then the stream's end (or a hole); the slice is over, not broken
                            st <= (gap && !first && inc == 0 && (win & ~(32'hFFFF_FFFF >> nb)) == '0) ? S_FIND : S_ERR;
                S_MBA2: begin
                    if (first) begin
                        automatic logic [4:0] x0 = 5'(inc - 9'd1);
                        automatic logic [3:0] y0 = 4'(code - 8'd1);
                        if (inc > 9'(mbw)) st <= S_ERR;
                        else if (y0 < ey || (y0 == ey && x0 < ex)) st <= S_ERR;
                        else begin
                            cx <= x0; cy <= y0; first <= 1'b0;
                            // fill in the macroblocks between the last slice and this one
                            conc_to_end <= 1'b0; ret <= S_TYPE; emx <= ex; emy <= ey; eblk <= '0;
                            em_conc <= 1'b1; em_fwd <= fref_is; em_bwd <= 1'b0; em_gray <= !fref_is;
                            st <= S_EMIT;
                        end
                    end else if (inc > 9'd1 && ptype == 2'd1) st <= S_ERR;
                    else if (inc > 9'd1 && ptype == 2'd3 && prev_intra) st <= S_ERR;
                    else begin skip_left <= inc - 9'd1; st <= S_STEP; end
                end
                S_STEP: begin
                    if (ny >= mbh) st <= S_ERR;
                    else begin
                        cx <= nx; cy <= ny;
                        if (skip_left != 0) begin
                            // a skipped macroblock
                            skip_left <= skip_left - 1'b1;
                            for (int k = 0; k < 3; k++) dcp[k] <= 11'sd128;
                            emx <= nx; emy <= ny; eblk <= '0; em_conc <= 1'b0; em_gray <= 1'b0;
                            if (ptype == 2'd2) begin
                                pmv[0][0] <= '0; pmv[0][1] <= '0;
                                em_fwd <= 1'b1; em_bwd <= 1'b0;
                            end else begin
                                em_fwd <= prev_fwd; em_bwd <= prev_bwd;
                            end
                            ret <= S_STEP; st <= S_EMIT;
                        end else st <= S_TYPE;
                    end
                end
                // ---- macroblock header -----------------------------------------------------------
                S_TYPE: if (j == 2'd1) begin
                            flags <= d_type[4:0];
                            mv_d <= 1'b0; mv_k <= 1'b0;
                            if (d_type[4]) st <= S_Q;
                            else if (d_type[3]) st <= S_MV;
                            else if (d_type[2]) begin mv_d <= 1'b1; st <= S_MV; end
                            else st <= S_CBP;
                        end else if (j == 2'd2) st <= S_ERR;
                S_Q: if (j == 2'd1) begin
                        if (win[31:27] == 0) st <= S_ERR;
                        else begin
                            q <= win[31:27];
                            if (flags[F_FWD]) st <= S_MV;
                            else if (flags[F_BWD]) begin mv_d <= 1'b1; st <= S_MV; end
                            else st <= S_CBP;
                        end
                    end else if (j == 2'd2) st <= S_ERR;
                S_MV: if (j == 2'd1) begin
                        pmv[mv_d][mv_k] <= mv_new;
                        if (!mv_k) mv_k <= 1'b1;
                        else begin
                            automatic logic signed [12:0] vx = 13'(pmv[mv_d][0]);
                            automatic logic signed [12:0] vy = 13'(mv_new);
                            automatic logic fp = mv_d ? fpel_b : fpel_f;
                            if (fp) begin vx = vx <<< 1; vy = vy <<< 1; end
                            if (!mv_d) begin mvf_x <= vx; mvf_y <= vy; end
                            else begin mvb_x <= vx; mvb_y <= vy; end
                            mv_k <= 1'b0;
                            if (!mv_d && flags[F_BWD]) mv_d <= 1'b1;
                            else st <= S_CBP;
                        end
                    end else if (j == 2'd2) st <= S_ERR;
                S_CBP: begin
                    if (flags[F_PAT]) begin
                        if (j == 2'd1) begin cbp <= d_cbp[5:0]; blk <= '0; st <= S_BLK; end
                        else if (j == 2'd2) st <= S_ERR;
                    end else begin
                        cbp <= flags[F_INTRA] ? 6'd63 : 6'd0; blk <= '0; st <= S_BLK;
                    end
                    if (flags[F_INTRA]) begin
                        for (int k = 0; k < 2; k++) begin pmv[k][0] <= '0; pmv[k][1] <= '0; end
                    end else if (ptype == 2'd2 && !flags[F_FWD]) begin
                        // P picture, no vector: forward prediction with a zero vector
                        pmv[0][0] <= '0; pmv[0][1] <= '0; mvf_x <= '0; mvf_y <= '0;
                        flags[F_FWD] <= 1'b1;
                    end
                end
                // ---- blocks ------------------------------------------------------------------------
                S_BLK: begin
                    if (blk == 3'd6) st <= S_MBEND;
                    else if (cbp[3'd5 - blk]) begin
                        if (!cbusy[csel] && pipe_empty && !clr_en) begin
                            clr_en <= 1'b1; clr_sel <= csel;
                            cfirst <= !flags[F_INTRA]; ci <= 7'h7F;
                            st <= flags[F_INTRA] ? S_DC : S_AC;
                        end
                    end else if (slot_free) begin
                        cmd <= '{blk: blk, mbx: cx, mby: cy, intra: flags[F_INTRA], gray: 1'b0,
                                 fwd: flags[F_FWD], bwd: flags[F_BWD], mvfx: mvf_x, mvfy: mvf_y,
                                 mvbx: mvb_x, mvby: mvb_y, coded: 1'b0, csel: csel};
                        cmd_valid <= 1'b1; blk <= blk + 1'b1;
                    end
                end
                S_DC: if (j == 2'd1) begin
                        automatic logic signed [13:0] c8 = 14'(dc_new) <<< 3;
                        dcp[dc_comp] <= dc_new;
                        dq_v <= 1'b1; dq_raw <= 1'b1; dq_idx <= '0;
                        dq_rawval <= (c8 > 14'sd2047) ? 12'sd2047 : (c8 < -14'sd2048) ? -12'sd2048 : 12'(c8);
                        ci <= '0; st <= S_AC;
                    end else if (j == 2'd2) st <= S_ERR;
                S_AC: if (j == 2'd1) begin
                        if (!ac_one && d_dct[12:11] == 2'd1) begin st <= S_BEND; end     // end of block
                        else if (!ac_one && d_dct[12:11] == 2'd2) begin st <= S_ESC; end // escape
                        else begin
                            cfirst <= 1'b0; ci <= ci_next;
                            if (ci_next > 7'd63) st <= S_ERR;
                            else begin
                                dq_v <= 1'b1; dq_raw <= 1'b0; dq_intra <= flags[F_INTRA];
                                dq_idx <= ci_next[5:0]; dq_mag <= ac_mag; dq_neg <= ac_neg;
                            end
                        end
                    end else if (j == 2'd2) st <= S_ERR;
                S_ESC: if (j == 2'd1) begin
                        cfirst <= 1'b0; ci <= ci_next;
                        if (ci_next > 7'd63) st <= S_ERR;
                        else begin
                            dq_v <= 1'b1; dq_raw <= 1'b0; dq_intra <= flags[F_INTRA];
                            dq_idx <= ci_next[5:0]; dq_mag <= ac_mag; dq_neg <= ac_neg;
                            st <= S_AC;
                        end
                    end else if (j == 2'd2) st <= S_ERR;
                S_BEND: if (pipe_empty && !cw_en && slot_free) begin
                    cmd <= '{blk: blk, mbx: cx, mby: cy, intra: flags[F_INTRA], gray: 1'b0,
                             fwd: flags[F_FWD], bwd: flags[F_BWD], mvfx: mvf_x, mvfy: mvf_y,
                             mvbx: mvb_x, mvby: mvb_y, coded: 1'b1, csel: csel};
                    cmd_valid <= 1'b1; blk <= blk + 1'b1; csel <= !csel;
                    st <= S_BLK;
                end
                S_MBEND: begin
                    if (!flags[F_INTRA]) for (int k = 0; k < 3; k++) dcp[k] <= 11'sd128;
                    prev_intra <= flags[F_INTRA]; prev_fwd <= flags[F_FWD]; prev_bwd <= flags[F_BWD];
                    ex <= nx; ey <= ny; inc <= '0;
                    st <= S_MBA;
                end
                // ---- six blocks with no residual (skipped or missing macroblocks) -----------------
                S_EMIT: begin
                    automatic logic done_mb = 1'b0;
                    if (em_conc && (conc_to_end ? (emy >= mbh) : (emy > cy || (emy == cy && emx >= cx)))) begin
                        // nothing (more) to fill in
                        st <= ret;
                    end else if (slot_free) begin
                        cmd <= '{blk: eblk, mbx: emx, mby: emy, intra: 1'b0, gray: em_gray,
                                 fwd: em_fwd, bwd: em_bwd,
                                 mvfx: em_conc ? 13'sd0 : (ptype == 2'd2 ? 13'sd0 : mvf_x),
                                 mvfy: em_conc ? 13'sd0 : (ptype == 2'd2 ? 13'sd0 : mvf_y),
                                 mvbx: mvb_x, mvby: mvb_y, coded: 1'b0, csel: csel};
                        cmd_valid <= 1'b1;
                        eblk <= eblk + 1'b1;
                        if (eblk == 3'd5) begin
                            eblk <= '0; done_mb = 1'b1;
                        end
                    end
                    if (done_mb) begin
                        if (em_conc) begin
                            n_conc <= n_conc + 1'b1;
                            emx <= enx; emy <= eny; ex <= enx; ey <= eny;
                        end else begin
                            ex <= enx; ey <= eny;
                            st <= ret;
                        end
                    end
                end
                // ---- errors: abandon the slice or header, find the next start code ----------
                default: begin
                    n_err <= n_err + 1'b1;
                    pic_req <= 1'b0;
                    if (in_seq) begin seq_ok <= 1'b0; in_seq <= 1'b0; forget <= 1'b1; end
                    st <= S_FIND;
                end
            endcase
        end
    end
endmodule
