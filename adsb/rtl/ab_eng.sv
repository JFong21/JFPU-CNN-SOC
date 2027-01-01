// The engine (ab_model.Engine): candidates in, accepted messages out, in order.
//
// For each candidate (skipped if it starts inside the last accepted message and isn't 2^skip_sh
// times stronger), up to five tries at +0, +1, -1, +2, -2 ticks. A try slices bits one a clock
// from the sample ring (four banks, so a bit's four samples come in one read): soft value
// v = sum ab_ws(ph, i) m[n0 + i] over the bit's samples, bit = v > 0. After five bits the downlink
// format says whether to go on (56 or 112 bits) or give up; meanwhile the CRC register, the last
// 24 bits and the five least confident bits are kept. Then:
//   clean    DF17/18 with residual 0, DF11 with 0 (or an interrogator code, the address known),
//            DF0/4/5/16/20/21 whose residual is a known address: accepted at once
//   one bit  (no corrected result yet; DF11/17/18 and their one-bit neighbours) the bit whose
//            syndrome is the residual, four compared a clock; DF17/18 after the flip, a bit among
//            the least confident or the address known (fix_weak), DF11 the address known
//   two bits (still nothing; DF17/18) the first pair of the least confident whose syndromes make
//            the residual; DF17/18 after, the address known (chase_known)
// A corrected result is kept and the tries go on for a clean one. Known = in the aircraft table and
// heard in the last minute (the tracker answers when it has finished every earlier message).
module ab_eng import ab_pkg::*; (
    input  logic          clk,
    input  logic          rst_n,
    input  cfg_t          cfg,
    // the ring's write port (ab_pre)
    input  logic          rw_en,
    input  logic [10:0]   rw_addr,
    input  logic [8:0]    rw_data,
    input  logic [NW-1:0] wcount,
    // candidates
    input  logic          c_valid,
    output logic          c_pop,
    input  cand_t         c_data,
    output logic          busy,
    output logic [NW-1:0] lo_n,              // the oldest sample the current candidate can read
    // known-address questions to the tracker
    output logic          lk_req,
    output logic [23:0]   lk_icao,
    output logic [TW-1:0] lk_now,
    input  logic          lk_ack,
    input  logic          lk_known,
    // accepted messages: to the tracker and the report FIFO together
    output logic          a_valid,
    input  logic          a_ready,
    output msg_t          a_msg,
    // counters
    output logic [31:0]   n_cand,
    output logic [31:0]   n_skip,
    output logic [31:0]   n_tries,
    output logic [31:0]   n_acc0,
    output logic [31:0]   n_acc1,
    output logic [31:0]   n_acc2
);
`include "ab_tables.svh"
    // ---- the ring ----------------------------------------------------------------------------
    logic [8:0] bank0 [512], bank1 [512], bank2 [512], bank3 [512];
    logic [8:0] rd0, rd1, rd2, rd3;
    logic [8:0] ra0, ra1, ra2, ra3;
    always_ff @(posedge clk) begin
        if (rw_en && rw_addr[1:0] == 2'd0) bank0[rw_addr[10:2]] <= rw_data;
        if (rw_en && rw_addr[1:0] == 2'd1) bank1[rw_addr[10:2]] <= rw_data;
        if (rw_en && rw_addr[1:0] == 2'd2) bank2[rw_addr[10:2]] <= rw_data;
        if (rw_en && rw_addr[1:0] == 2'd3) bank3[rw_addr[10:2]] <= rw_data;
        rd0 <= bank0[ra0]; rd1 <= bank1[ra1]; rd2 <= bank2[ra2]; rd3 <= bank3[ra3];
    end

    // ---- format sets ---------------------------------------------------------------------------
    localparam logic [31:0] S_N17   = (32'd1 << 17) | (32'd1 << 16) | (32'd1 << 19) | (32'd1 << 21) | (32'd1 << 25) | (32'd1 << 1);
    localparam logic [31:0] S_N18   = (32'd1 << 18) | (32'd1 << 19) | (32'd1 << 16) | (32'd1 << 22) | (32'd1 << 26) | (32'd1 << 2);
    localparam logic [31:0] S_N11   = (32'd1 << 11) | (32'd1 << 10) | (32'd1 << 9) | (32'd1 << 15) | (32'd1 << 3) | (32'd1 << 27);
    localparam logic [31:0] S_LONG  = S_N17 | S_N18 | (32'd1 << 20) | (32'd1 << 21);
    localparam logic [31:0] S_SHORT = S_N11 | (32'd1 << 0) | (32'd1 << 4) | (32'd1 << 5);
    localparam logic [31:0] S_AP    = (32'd1 << 0) | (32'd1 << 4) | (32'd1 << 5) | (32'd1 << 16) | (32'd1 << 20) | (32'd1 << 21);

    typedef enum logic [3:0] {S_IDLE, S_SKIP, S_TRY, S_DEMOD, S_RES, S_CLEAN, S_LK, S_FIX, S_FIXCHK,
                              S_CHASE, S_CHCHK, S_NEXT, S_ACC} st_t;
    typedef enum logic [2:0] {L_CLEAN, L_FIX, L_CHASE} lk_t;
    st_t           st;
    lk_t           lk_for;
    cand_t         cd;
    logic [2:0]    t;                        // try
    logic [NW-1:0] qn;
    logic [2:0]    qph;
    logic [NW-1:0] bn;                       // the next bit's first sample and phase
    logic [2:0]    bph;
    logic [6:0]    k_iss, k_done, target;
    logic          lng;
    logic [111:0]  sr;                       // bits as they come (the newest in bit 0)
    logic [23:0]   crc, tail, r;
    logic [11:0]   wa [K];                   // the least confident: |v| ascending
    logic [6:0]    wi [K];
    logic [2:0]    wn;
    logic [4:0]    df;
    logic          best_v;
    logic [111:0]  best_bits;
    logic          best_long;
    logic [NW-1:0] best_n;
    logic [2:0]    best_ph;
    logic [1:0]    best_corr;
    logic [23:0]   best_r;
    logic          acc_v;
    logic [NW-1:0] acc_en;
    logic [2:0]    acc_eph;
    logic [HW-1:0] acc_h;
    logic [4:0]    fstep;                    // the one-bit search: bits 4 fstep .. 4 fstep + 3
    logic [6:0]    fi;                       // the bit found
    logic [3:0]    pi;                       // the pair
    logic [111:0]  cbits;                    // a corrected candidate
    logic          aligned_ok;

    wire [111:0] bits_al = lng ? sr : {sr[55:0], 56'd0};   // message bit k at [111 - k]
    wire [TW-1:0] now    = qn[TSH +: TW];

    // the pairs of the two-bit correction, in ab_model.PAIRS order
    function automatic logic [5:0] pair(input logic [3:0] p);       // {a, b}
        case (p)
            4'd0: return {3'd0, 3'd1}; 4'd1: return {3'd0, 3'd2}; 4'd2: return {3'd0, 3'd3}; 4'd3: return {3'd0, 3'd4};
            4'd4: return {3'd1, 3'd2}; 4'd5: return {3'd1, 3'd3}; 4'd6: return {3'd1, 3'd4}; 4'd7: return {3'd2, 3'd3};
            4'd8: return {3'd2, 3'd4}; default: return {3'd3, 3'd4};
        endcase
    endfunction
    function automatic logic signed [3:0] try_ofs(input logic [2:0] i);
        case (i)
            3'd0: return 4'sd0; 3'd1: return 4'sd1; 3'd2: return -4'sd1; 3'd3: return 4'sd2; default: return -4'sd2;
        endcase
    endfunction

    // ---- the slicing pipeline ----------------------------------------------------------------
    logic        issue;
    logic        v_r, v_c;
    logic [2:0]  ph_r;
    logic [1:0]  lo_r;
    logic        bit_c;
    logic [11:0] abs_c;
    // (a sample the detector counted this clock is written into its bank at the next edge, the
    // same edge the read happens: not yet readable)
    // sample counts compare by their difference (the 40-bit count wraps after 5.3 days)
    wire [NW-1:0]  have_d = wcount - (bn + NW'(4) + NW'(rw_en));          // >= 0: bn + 3 + rw_en < wcount
    assign issue = st == S_DEMOD && k_iss < target && !have_d[NW-1];
    always_comb begin
        automatic logic [1:0] b0 = bn[1:0];
        automatic logic [NW-1:0] s0 = bn + NW'((2'd0 - b0) & 2'd3);
        automatic logic [NW-1:0] s1 = bn + NW'((2'd1 - b0) & 2'd3);
        automatic logic [NW-1:0] s2 = bn + NW'((2'd2 - b0) & 2'd3);
        automatic logic [NW-1:0] s3 = bn + NW'((2'd3 - b0) & 2'd3);
        ra0 = s0[10:2]; ra1 = s1[10:2]; ra2 = s2[10:2]; ra3 = s3[10:2];
    end
    logic [8:0] smp [4];
    always_comb begin
        automatic logic [8:0] bk [4] = '{rd0, rd1, rd2, rd3};
        for (int i = 0; i < 4; i++) smp[i] = bk[2'(lo_r + 2'(i))];
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            v_r <= 1'b0; v_c <= 1'b0; ph_r <= '0; lo_r <= '0; bit_c <= 1'b0; abs_c <= '0;
        end else begin
            v_r <= issue; ph_r <= bph; lo_r <= bn[1:0];
            v_c <= v_r && st == S_DEMOD;
            if (v_r) begin
                automatic logic signed [13:0] v = '0;
                for (int i = 0; i < 4; i++) begin
                    automatic logic signed [13:0] w = 14'(ab_ws(5'(ph_r) * 5'd4 + 5'(i)));
                    automatic logic signed [13:0] x = $signed({5'd0, smp[i]});
                    v = v + w * x;
                end
                bit_c <= v > 14'sd0;
                abs_c <= v[13] ? 12'(-v) : 12'(v);
            end
        end
    end

    // ---- the one-bit search's four comparisons -------------------------------------------------
    logic [3:0] fhit;
    always_comb begin
        for (int j = 0; j < 4; j++) begin
            automatic logic [6:0] i = {fstep, 2'(j)};
            automatic logic [6:0] sidx = lng ? i : i + 7'd56;
            fhit[j] = i < target && ab_syn(sidx) == r;
        end
    end
    logic [23:0] csyn;
    always_comb begin
        automatic logic [5:0] ab = pair(pi);
        automatic logic [6:0] i = wi[ab[5:3]], j = wi[ab[2:0]];
        csyn = ab_syn(i) ^ ab_syn(j);
    end
    wire in_weak = (wi[0] == fi) || (wi[1] == fi) || (wi[2] == fi) || (wi[3] == fi) || (wi[4] == fi);
    wire [111:0] flip_fi = bits_al ^ (112'd1 << (7'd111 - fi));

    assign busy = st != S_IDLE;
    assign lo_n = (cd.ph >= 3'd2) ? cd.n : (cd.n == '0 ? '0 : cd.n - 1'b1);
    assign lk_now = now;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; lk_for <= L_CLEAN; cd <= '0; t <= '0; qn <= '0; qph <= '0; bn <= '0; bph <= '0;
            k_iss <= '0; k_done <= '0; target <= '0; lng <= 1'b0; sr <= '0; crc <= '0; tail <= '0; r <= '0;
            for (int i = 0; i < K; i++) begin wa[i] <= '0; wi[i] <= '0; end
            wn <= '0; df <= '0; best_v <= 1'b0; best_bits <= '0; best_long <= 1'b0; best_n <= '0; best_ph <= '0;
            best_corr <= '0; best_r <= '0; acc_v <= 1'b0; acc_en <= '0; acc_eph <= '0; acc_h <= '0;
            fstep <= '0; fi <= '0; pi <= '0; cbits <= '0; aligned_ok <= 1'b0;
            c_pop <= 1'b0; lk_req <= 1'b0; lk_icao <= '0; a_valid <= 1'b0; a_msg <= '0;
            n_cand <= '0; n_skip <= '0; n_tries <= '0; n_acc0 <= '0; n_acc1 <= '0; n_acc2 <= '0;
        end else begin
            c_pop <= 1'b0;
            if (issue) begin
                k_iss <= k_iss + 1'b1;
                if (bph >= 3'd3) begin bph <= bph - 3'd3; bn <= bn + NW'(3); end
                else begin bph <= bph + 3'd2; bn <= bn + NW'(2); end
            end
            // a bit comes out of the pipeline
            if (v_c && st == S_DEMOD) begin
                sr <= {sr[110:0], bit_c};
                k_done <= k_done + 1'b1;
                if (k_done < (lng ? 7'd88 : 7'd32)) begin
                    crc <= {crc[22:0], 1'b0} ^ ((crc[23] ^ bit_c) ? 24'hFFF409 : 24'd0);
                end else tail <= {tail[22:0], bit_c};
                // the least confident: insert after every entry <= |v|
                begin
                    automatic logic [2:0] pos = wn;
                    for (int i = K - 1; i >= 0; i--) if (3'(i) < wn && wa[i] > abs_c) pos = 3'(i);
                    if (wn < 3'(K) || pos < 3'(K)) begin
                        for (int i = K - 1; i > 0; i--) if (3'(i) > pos) begin wa[i] <= wa[i - 1]; wi[i] <= wi[i - 1]; end
                        if (pos < 3'(K)) begin wa[pos] <= abs_c; wi[pos] <= k_done; end
                        if (wn < 3'(K)) wn <= wn + 1'b1;
                    end
                end
            end
            case (st)
                S_IDLE: if (c_valid && !c_pop) begin
                    cd <= c_data; c_pop <= 1'b1; st <= S_SKIP; n_cand <= n_cand + 1'b1;
                end
                S_SKIP: begin
                    automatic logic [NW+2:0] in_d = {cd.n, cd.ph} - {acc_en, acc_eph};
                    automatic logic inmsg = acc_v && in_d[NW+2];
                    automatic logic [4:0] sh = (cfg.skip_sh > 8'd16) ? 5'd16 : 5'(cfg.skip_sh);
                    automatic logic [29:0] lim = 30'(acc_h) << sh;
                    if (inmsg && cfg.skip_sh != 8'hFF && 30'(cd.h) < lim) begin
                        n_skip <= n_skip + 1'b1; st <= S_IDLE;
                    end else begin
                        t <= '0; best_v <= 1'b0; st <= S_TRY;
                    end
                end
                S_TRY: begin
                    if (t == 3'd5) st <= best_v ? S_ACC : S_IDLE;
                    else begin
                        automatic logic signed [4:0] p = $signed({2'b00, cd.ph}) + 5'(try_ofs(t));
                        automatic logic [NW-1:0] n = cd.n;
                        automatic logic [2:0] pp;
                        if (p >= 5'sd5) begin pp = 3'(p - 5'sd5); n = n + 1'b1; end
                        else if (p < 5'sd0) begin pp = 3'(p + 5'sd5); n = n - 1'b1; end
                        else pp = 3'(p);
                        if (p < 5'sd0 && cd.n == '0) t <= t + 1'b1;                  // before the stream
                        else begin
                            qn <= n; qph <= pp;
                            // the first bit: 96 ticks on = 19 samples + 1 tick
                            if (pp == 3'd4) begin bn <= n + NW'(20); bph <= 3'd0; end
                            else begin bn <= n + NW'(19); bph <= pp + 3'd1; end
                            k_iss <= '0; k_done <= '0; target <= 7'd5; lng <= 1'b0; sr <= '0; crc <= '0; tail <= '0;
                            wn <= '0;
                            n_tries <= n_tries + 1'b1;
                            st <= S_DEMOD;
                        end
                    end
                end
                S_DEMOD: begin
                    if (k_done == 7'd5 && target == 7'd5 && !v_c) begin
                        automatic logic [4:0] d = sr[4:0];
                        df <= d;
                        if (S_LONG[d])       begin lng <= 1'b1; target <= 7'd112; end
                        else if (S_SHORT[d]) begin lng <= 1'b0; target <= 7'd56; end
                        else                 begin t <= t + 1'b1; st <= S_TRY; end
                    end else if (k_done == target && target != 7'd5 && !v_c) st <= S_RES;
                end
                S_RES: begin r <= crc ^ tail; st <= S_CLEAN; end
                S_CLEAN: begin
                    if ((df == 5'd17 || df == 5'd18) && r == '0) begin
                        best_v <= 1'b1; best_bits <= bits_al; best_long <= lng; best_n <= qn; best_ph <= qph;
                        best_corr <= 2'd0; best_r <= r; st <= S_ACC;
                    end else if (df == 5'd11 && r == '0) begin
                        best_v <= 1'b1; best_bits <= bits_al; best_long <= lng; best_n <= qn; best_ph <= qph;
                        best_corr <= 2'd0; best_r <= r; st <= S_ACC;
                    end else if (df == 5'd11 && r[23:7] == '0) begin
                        lk_req <= 1'b1; lk_icao <= bits_al[103:80]; lk_for <= L_CLEAN; st <= S_LK;
                    end else if (S_AP[df]) begin
                        lk_req <= 1'b1; lk_icao <= r; lk_for <= L_CLEAN; st <= S_LK;
                    end else st <= S_NEXT;
                end
                S_LK: if (lk_ack) begin
                    lk_req <= 1'b0;
                    case (lk_for)
                        L_CLEAN: if (lk_known) begin
                            best_v <= 1'b1; best_bits <= bits_al; best_long <= lng; best_n <= qn; best_ph <= qph;
                            best_corr <= 2'd0; best_r <= r; st <= S_ACC;
                        end else st <= S_NEXT;
                        L_FIX: if (lk_known) begin
                            best_v <= 1'b1; best_bits <= cbits; best_long <= lng; best_n <= qn; best_ph <= qph;
                            best_corr <= 2'd1; best_r <= r; t <= t + 1'b1; st <= S_TRY;
                        end else st <= S_CHASE;
                        default: begin
                            if (lk_known) begin
                                best_v <= 1'b1; best_bits <= cbits; best_long <= lng; best_n <= qn; best_ph <= qph;
                                best_corr <= 2'd2; best_r <= r;
                            end
                            t <= t + 1'b1; st <= S_TRY;
                        end
                    endcase
                end
                // a dirty try: corrections only while there's no corrected result yet
                S_NEXT: begin
                    if (best_v) begin t <= t + 1'b1; st <= S_TRY; end
                    else if ((lng && (S_N17[df] || S_N18[df])) || (!lng && S_N11[df])) begin fstep <= '0; st <= S_FIX; end
                    else st <= S_CHASE;
                end
                S_FIX: begin
                    if (fhit != 4'd0) begin
                        fi <= {fstep, fhit[0] ? 2'd0 : fhit[1] ? 2'd1 : fhit[2] ? 2'd2 : 2'd3};
                        st <= S_FIXCHK;
                    end else if ({fstep, 2'b11} >= target - 7'd1) st <= S_CHASE;
                    else fstep <= fstep + 1'b1;
                end
                S_FIXCHK: begin
                    automatic logic [4:0] d2 = flip_fi[111:107];
                    cbits <= flip_fi;
                    if (lng) begin
                        if (d2 != 5'd17 && d2 != 5'd18) st <= S_CHASE;
                        else if (!cfg.fix_weak || in_weak) begin
                            best_v <= 1'b1; best_bits <= flip_fi; best_long <= lng; best_n <= qn; best_ph <= qph;
                            best_corr <= 2'd1; best_r <= r; t <= t + 1'b1; st <= S_TRY;
                        end else begin
                            lk_req <= 1'b1; lk_icao <= flip_fi[103:80]; lk_for <= L_FIX; st <= S_LK;
                        end
                    end else begin
                        if (d2 != 5'd11) st <= S_CHASE;
                        else begin lk_req <= 1'b1; lk_icao <= flip_fi[103:80]; lk_for <= L_FIX; st <= S_LK; end
                    end
                end
                S_CHASE: begin
                    if (!(lng && (df == 5'd17 || df == 5'd18) && cfg.chase)) begin t <= t + 1'b1; st <= S_TRY; end
                    else begin pi <= '0; st <= S_CHCHK; end
                end
                S_CHCHK: begin
                    if (csyn == r) begin
                        automatic logic [5:0] ab = pair(pi);
                        automatic logic [111:0] f = bits_al ^ (112'd1 << (7'd111 - wi[ab[5:3]])) ^ (112'd1 << (7'd111 - wi[ab[2:0]]));
                        cbits <= f;
                        if (f[111:107] != 5'd17 && f[111:107] != 5'd18) begin t <= t + 1'b1; st <= S_TRY; end
                        else if (cfg.chase_known) begin lk_req <= 1'b1; lk_icao <= f[103:80]; lk_for <= L_CHASE; st <= S_LK; end
                        else begin
                            best_v <= 1'b1; best_bits <= f; best_long <= lng; best_n <= qn; best_ph <= qph;
                            best_corr <= 2'd2; best_r <= r; t <= t + 1'b1; st <= S_TRY;
                        end
                    end else if (pi == 4'd9) begin t <= t + 1'b1; st <= S_TRY; end
                    else pi <= pi + 1'b1;
                end
                default: begin                   // S_ACC
                    if (!a_valid) begin
                        automatic logic [4:0] d = best_bits[111:107];
                        a_valid <= 1'b1;
                        a_msg <= '{bits: best_bits, long_m: best_long, n: best_n, ph: best_ph, corr: best_corr, h: cd.h,
                                   icao: S_AP[d] ? best_r : best_bits[103:80]};
                        acc_v <= 1'b1; acc_h <= cd.h;
                        // the end: 96 + 12 x 112 = 288 samples; 96 + 12 x 56 = 153 samples + 3 ticks
                        if (best_long) begin acc_en <= best_n + NW'(288); acc_eph <= best_ph; end
                        else if (best_ph >= 3'd2) begin acc_en <= best_n + NW'(154); acc_eph <= best_ph - 3'd2; end
                        else begin acc_en <= best_n + NW'(153); acc_eph <= best_ph + 3'd3; end
                        case (best_corr)
                            2'd0: n_acc0 <= n_acc0 + 1'b1;
                            2'd1: n_acc1 <= n_acc1 + 1'b1;
                            default: n_acc2 <= n_acc2 + 1'b1;
                        endcase
                    end else if (a_ready) begin
                        a_valid <= 1'b0; st <= S_IDLE;
                    end
                end
            endcase
        end
    end
endmodule
