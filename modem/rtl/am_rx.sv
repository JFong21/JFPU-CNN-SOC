// Acoustic modem receiver: 16-bit mic samples in, decoded messages out.
//
// Per sample (one every 2048 clocks, from the mic front end):
//   ring[n] <= x; read x[n-256], x[n-512]; update the Schmidl-Cox sums with one multiply each
//       P += x[n-256] (x[n] - x[n-512])      sum of x[n-m] x[n-m-256] over the last 256
//       R += (x[n] - x[n-256]) (x[n] + x[n-256])   energy of the last 256
//   hit = R >= EMIN && 16 P >= THR R     (the last 512 samples are two equal halves: preamble)
//   detector: the first hit starts a stretch; the first of GAP misses in a row ends it. A
//   stretch LMIN..LMAX long is a preamble; its middle is MID_OFS samples after the preamble
//   body starts (s). Symbol j's FFT window is then [s + 640 j - BACKOFF, +512).
//
// Per symbol (j = 0 preamble, 1 reference, 2..4 header, 5.. payload), when its window's last
// sample is in (the preamble's is already in when the detector fires: it comes from the ring):
//   LOAD   512 samples from the ring into the spectrogram's FFT (spectro/rtl/sp_fft.sv)
//   FFT    5192 clocks
//   P1     read the 40 carriers, find the largest |re|, |im|: block shift sh to 16 bits
//   P2     Y = bin >>> sh; z = Y conj(Y_prev) (4 multipliers); Y_prev = Y; S += |Re z| + |Im z|
//   P3     zs = max(0, bitlen(S) - 9); each carrier gives 2 soft bits sat(z >>> zs, +-7) (Im for
//          b0, Re for b1); position p -> coded bit (comb ROM: deinterleave + which copy); the
//          copies of a coded bit are summed
//   P4     the symbol's 80/rep summed soft values -> soft RAM
// After the reference: the frame check. Its carriers must have turned from the preamble's by the
// known steps (VDL ROM); C = sum of Re(z rotated back), A = sum |Re z| + |Im z| over the even
// carriers; 5 C >= 2 A or the frame is dropped at once (a hum or a note at a multiple of
// 190.7 Hz also fires the detector). After header symbol 4: Viterbi over 30 bits, check CRC-8, length and mode. After the last
// payload symbol (the one that brings the info bit count to 8 len + 22): Viterbi, then a pass
// that descrambles, checks the CRC-16 and writes the bytes to the output buffer.
//
// Everything a frame needs fits between samples: a symbol takes ~6000 clocks of the 1.3 M it
// lasts; the payload's Viterbi (~40k clocks) runs while the detector already listens again.
module am_rx import am_pkg::*; #(
    parameter TW_INIT   = "sp_twiddle.hex",
    parameter COMB_INIT = "am_comb.hex",
    parameter VDL_INIT  = "am_vdl.hex"
)(
    input  logic               clk,
    input  logic               rst_n,
    input  logic               s_v,          // a new sample
    input  logic signed [15:0] s_x,
    // results
    output logic               hdr_v,        // header decoded (one clock)
    output logic               hdr_ok,
    output logic [7:0]         hdr_len,
    output logic [1:0]         hdr_mode,
    output logic               msg_v,        // payload decoded (one clock)
    output logic               msg_ok,       // CRC-16 good
    output logic [7:0]         msg_len,
    input  logic [6:0]         ob_addr,      // output bytes, data one clock later
    output logic [7:0]         ob_q,
    output logic               in_frame,
    // for the testbench
    output logic               det_v,        // a preamble was found
    output logic [15:0]        det_n,        //   at this sample
    output logic [15:0]        det_s,        //   body start
    output logic               ver_v,        // the frame check was made
    output logic               ver_ok,
    output logic signed [38:0] ver_c,
    output logic [38:0]        ver_a,
    output logic               sym_v,        // a symbol was demodulated
    output logic [7:0]         sym_j,
    output logic [3:0]         sym_sh,
    output logic [5:0]         sym_zs,
    output logic               soft_we,      // soft RAM writes
    output logic [11:0]        soft_wa,
    output logic signed [AM_SOFT_W-1:0] soft_wd
);
    localparam int RL = AM_RING_LOG2;
    localparam int NC = AM_NC;

    // ---- sample ring ----------------------------------------------------------------------
    logic signed [15:0] ring [1 << RL];
    logic [RL-1:0]      rra;
    logic signed [15:0] rrq;
    logic               rwe;
    logic [RL-1:0]      rwa;
    logic signed [15:0] rwd;
    always_ff @(posedge clk) begin
        if (rwe) ring[rwa] <= rwd;
        rrq <= ring[rra];
    end

    // ---- Schmidl-Cox sums and the detector ------------------------------------------------
    // sc: 0 idle, 1 write x / read n-256, 2 read n-512, 3 x[n-256] here, 4 x[n-512] here,
    //     5 operands, 6 products, 7 sums, 8 detector step
    logic [3:0]          sc;
    logic [15:0]         n;                // index of the sample being processed
    logic signed [15:0]  x0, x256, x512;
    logic signed [16:0]  xa, xb, xc;      // x[n] - x[n-512], x[n] -+ x[n-256]
    logic signed [33:0]  dP, dR;
    logic signed [39:0]  P, R;
    logic                hit;
    logic                sc_step;          // the detector's step for sample n (one clock)

    logic                det_on;           // the detector looks at samples (not inside a frame)
    logic [15:0]         resume_n;
    logic                resume_pend;
    logic                dst;              // 0: waiting for a hit, 1: in a stretch
    logic [15:0]         n_up;
    logic [4:0]          nfalse;
    logic                det_go;           // start a frame at det_s
    logic                resume_set;       // from the frame FSM: detector back on at resume_val
    logic [15:0]         resume_val;

    // hit is registered with sc_step (sc 8), as shifts and adds: a constant multiply here was
    // mapped to two cascaded DSPs in front of the detector's flops (~17 ns by nextpnr)
    initial begin
        if (AM_THR != 6) $error("am_rx: hit hard-codes 16 P >= 6 R; update it with THR");
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sc <= '0; n <= '0; x0 <= '0; x256 <= '0; x512 <= '0; xa <= '0; xb <= '0; xc <= '0; dP <= '0; dR <= '0;
            P <= '0; R <= '0; sc_step <= 1'b0; hit <= 1'b0; rwe <= 1'b0; rwa <= '0; rwd <= '0;
        end else begin
            sc_step <= 1'b0;
            rwe     <= 1'b0;
            case (sc)
                4'd0: if (s_v) begin
                    x0 <= s_x;
                    rwe <= 1'b1; rwa <= n[RL-1:0]; rwd <= s_x;
                    sc <= 4'd1;
                end
                4'd1: sc <= 4'd2;
                4'd2: sc <= 4'd3;
                4'd3: begin x256 <= rrq; sc <= 4'd4; end
                4'd4: begin x512 <= rrq; sc <= 4'd5; end
                4'd5: begin                     // the multipliers' operands, registered
                    xa <= 17'(x0) - 17'(x512);
                    xb <= 17'(x0) - 17'(x256);
                    xc <= 17'(x0) + 17'(x256);
                    sc <= 4'd6;
                end
                4'd6: begin
                    dP <= 34'(x256) * 34'(xa);
                    dR <= 34'(xb) * 34'(xc);
                    sc <= 4'd7;
                end
                4'd7: begin
                    P <= P + 40'(dP);
                    R <= R + 40'(dR);
                    sc <= 4'd8;
                end
                4'd8: begin
                    sc_step <= 1'b1;            // P, R are the sums after sample n
                    hit <= R >= 40'(AM_EMIN) && (44'(P) <<< 4) >= (44'(R) <<< 2) + (44'(R) <<< 1);
                    sc <= 4'd0;
                end
                default: sc <= 4'd0;
            endcase
            if (sc_step) n <= n + 1'b1;
        end
    end

    // detector (model: ammodel.rx)
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            det_on <= 1'b1; resume_pend <= 1'b0; resume_n <= '0; dst <= 1'b0; n_up <= '0;
            nfalse <= '0; det_go <= 1'b0; det_v <= 1'b0; det_n <= '0; det_s <= '0;
        end else begin
            det_go <= 1'b0;
            det_v  <= 1'b0;
            if (sc_step) begin
                logic on;
                on = det_on || (resume_pend && n == resume_n);
                if (resume_pend && n == resume_n) begin
                    det_on <= 1'b1; resume_pend <= 1'b0; dst <= 1'b0;
                end
                if (on) begin
                    if (!dst) begin
                        if (hit) begin
                            dst <= 1'b1; n_up <= n; nfalse <= '0;
                        end
                    end else begin
                        logic [4:0]  nf;
                        logic [15:0] ln, nd;
                        nf = hit ? 5'd0 : nfalse + 1'b1;
                        nfalse <= nf;
                        nd = n - 16'(AM_GAP - 1);
                        ln = nd - n_up;
                        if (nf == 5'(AM_GAP)) begin
                            dst <= 1'b0;
                            if (ln >= 16'(AM_LMIN) && ln <= 16'(AM_LMAX)) begin
                                det_on <= 1'b0;
                                det_go <= 1'b1;
                                det_v  <= 1'b1;
                                det_n  <= n;
                                det_s  <= n_up + (ln >> 1) - 16'(AM_MID_OFS);
                            end
                        end else if (16'(n - n_up) >= 16'(AM_LMAX + AM_GAP)) begin
                            dst <= 1'b0;
                        end
                    end
                end
            end
            if (resume_set) begin
                resume_pend <= 1'b1;
                resume_n    <= resume_val;
            end
        end
    end

    // ---- FFT --------------------------------------------------------------------------------
    logic                    f_in_v;
    logic signed [15:0]      f_in_x;
    logic                    f_busy, f_done;
    logic [8:0]              f_ra;
    logic signed [25:0]      f_re, f_im;
    sp_fft #(.TW_INIT (TW_INIT)) u_fft (
        .clk, .rst_n, .in_v (f_in_v), .in_x (f_in_x), .busy (f_busy), .done (f_done),
        .rd_addr (f_ra), .rd_re (f_re), .rd_im (f_im));

    // ---- per-symbol state --------------------------------------------------------------------
    logic [6:0]  comb_rom [512];
    logic [2:0]  vdl_rom [NC];
    initial begin
        $readmemh(COMB_INIT, comb_rom);
        $readmemh(VDL_INIT, vdl_rom);
    end

    // distributed RAMs (no reset), asynchronous read:
    logic [31:0] yp [64];                           // last symbol's carriers {re, im}
    logic [65:0] zm [64];                           // this symbol's z {re, im}
    logic        yp_we, zm_we;
    logic [5:0]  yp_wa, zm_wa, zm_ra;
    logic [31:0] yp_wd, yp_q;
    logic [65:0] zm_wd, zm_q;
    always_ff @(posedge clk) begin
        if (yp_we) yp[yp_wa] <= yp_wd;
        if (zm_we) zm[zm_wa] <= zm_wd;
    end
    assign yp_q = yp[yp_wa];
    assign zm_q = zm[zm_ra];
    logic [AM_NCB-1:0][AM_SOFT_W-1:0] acc;          // summed copies (two's complement)
    logic signed [AM_SOFT_W-1:0] sram [4096];
    logic [11:0] sra;
    logic signed [AM_SOFT_W-1:0] srq;
    always_ff @(posedge clk) begin
        if (soft_we) sram[soft_wa] <= soft_wd;
        srq <= sram[sra];
    end

    typedef enum logic [4:0] {F_IDLE, F_WAIT, F_LOAD, F_FFT, F_P1, F_SH, F_P2, F_ZS, F_P3, F_P4,
                              F_HDR, F_HDRW, F_NEXT, F_VER, F_VCMP, F_VEND} fst_t;
    fst_t        fst;
    logic [15:0] fs;                    // preamble body start
    logic [15:0] wend;                  // last sample of the window we wait for
    logic [7:0]  j;
    logic [9:0]  cnt;
    logic [RL-1:0] lra;
    logic        lv;
    logic [25:0] mag;
    logic [3:0]  sh;
    logic [38:0] S;
    logic [5:0]  zs;
    logic signed [38:0] vc;             // frame check sums
    logic [38:0] va;
    logic        vok;                   // their comparison, registered (F_VCMP)
    initial begin
        if (AM_VER_DEN != 5 || AM_VER_NUM != 2)
            $error("am_rx: F_VCMP hard-codes the frame check 5 C >= 2 A; update it with VER_NUM/VER_DEN");
    end
    logic [1:0]  msel;                  // comb ROM table: repetition mode of this symbol
    logic [6:0]  ncb;                   // coded bits per symbol (80/rep)
    logic [11:0] sbase;
    logic [1:0]  f_mode;
    logic [7:0]  f_len;
    logic [11:0] pbits;                 // payload info bits so far
    logic [17:0] hdr_bits;
    logic        vit_start, vit_busy, vit_done, vit_bwe, vit_bd;
    logic [10:0] vit_nbits, vit_ba;
    logic        vit_hdr;               // the running decode is a header
    logic        pay_go;                // start the payload's CRC pass after the Viterbi

    // P2 pipeline
    logic [3:0]  p2v;
    logic [5:0]  p2c [4];
    logic signed [32:0] z3r, z3i;
    // frame check pipeline: [0] z and the step read, [1] rotated and |z|, then the sums
    logic [1:0]  vv;
    logic signed [32:0] v1r, v1i;
    logic [2:0]  v1d;
    logic signed [34:0] v2c;
    logic        v2neg;
    logic [33:0] v2a;
    // P3 pipeline: [0] z part and coded-bit index read, [1] soft value, [2] its copy sum so far
    // read, [3] summed in. (Copies of a coded bit are >= 10 positions apart, so a sum is never
    // read before its last update landed.)
    logic [3:0]  p3v;
    logic signed [32:0] p3z;
    logic [6:0]  p3ci [3];
    logic signed [AM_SOFT_W-1:0] p3s, p3s2, p3a;
    logic signed [15:0] ya, yb, pc, pd;
    logic signed [31:0] mac, mbd, mbc, mad;

    function automatic logic [25:0] ones_mag(input logic signed [25:0] v);
        return v[25] ? ~v : v;
    endfunction

    function automatic logic [32:0] abs33(input logic signed [32:0] v);
        return v[32] ? 33'(-v) : 33'(v);
    endfunction

    function automatic logic [5:0] bitlen39(input logic [38:0] v);
        logic [5:0] b;
        b = '0;
        for (int i = 0; i < 39; i++) if (v[i]) b = 6'(i + 1);
        return b;
    endfunction

    function automatic logic signed [AM_SOFT_W-1:0] satsoft(input logic signed [32:0] v,
                                                             input logic [5:0] sft);
        logic signed [32:0] t;
        t = v >>> sft;
        if (t > 33'sd7)       return AM_SOFT_W'(7);
        else if (t < -33'sd7) return -AM_SOFT_W'(7);
        else                  return AM_SOFT_W'(t);
    endfunction

    assign in_frame = fst != F_IDLE;

    // the carrier RAMs' ports: P2 writes Y (stage 1) and z (stage 3); the frame check and P3 read z
    assign yp_we = fst == F_P2 && p2v[0];
    assign yp_wa = p2c[0];
    assign yp_wd = {16'(f_re >>> sh), 16'(f_im >>> sh)};
    assign zm_we = fst == F_P2 && p2v[2];
    assign zm_wa = p2c[2];
    assign zm_wd = {33'(mac) + 33'(mbd), 33'(mbc) - 33'(mad)};
    assign zm_ra = fst == F_P3 ? cnt[6:1] : cnt[5:0];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fst <= F_IDLE; fs <= '0; wend <= '0; j <= '0; cnt <= '0; lra <= '0; lv <= 1'b0;
            mag <= '0; sh <= '0; S <= '0; zs <= '0; msel <= '0; ncb <= '0; sbase <= '0;
            f_mode <= '0; f_len <= '0; pbits <= '0; resume_set <= 1'b0; resume_val <= '0;
            vit_start <= 1'b0; vit_nbits <= '0; vit_hdr <= 1'b0; f_in_v <= 1'b0; f_in_x <= '0;
            f_ra <= '0; soft_we <= 1'b0; soft_wa <= '0; soft_wd <= '0; sym_v <= 1'b0;
            sym_j <= '0; sym_sh <= '0; sym_zs <= '0; hdr_v <= 1'b0; hdr_ok <= 1'b0;
            hdr_len <= '0; hdr_mode <= '0; p2v <= '0; pay_go <= 1'b0; rra <= '0;
            ver_v <= 1'b0; ver_ok <= 1'b0; ver_c <= '0; ver_a <= '0; vc <= '0; va <= '0; vok <= 1'b0;
            for (int i = 0; i < 4; i++) p2c[i] <= '0;
            z3r <= '0; z3i <= '0; vv <= '0; v1r <= '0; v1i <= '0; v1d <= '0; v2c <= '0; v2neg <= 1'b0; v2a <= '0;
            p3v <= '0; p3z <= '0; p3ci[0] <= '0; p3ci[1] <= '0; p3ci[2] <= '0; p3s <= '0;
            p3s2 <= '0; p3a <= '0;
            acc <= '0;
            ya <= '0; yb <= '0; pc <= '0; pd <= '0; mac <= '0; mbd <= '0; mbc <= '0; mad <= '0;
        end else begin
            resume_set <= 1'b0;
            vit_start  <= 1'b0;
            f_in_v     <= 1'b0;
            soft_we    <= 1'b0;
            sym_v      <= 1'b0;
            ver_v      <= 1'b0;
            hdr_v      <= 1'b0;
            pay_go     <= 1'b0;
            // the ring's read port: the Schmidl-Cox reads right after each sample, the FFT load
            // otherwise (a load starts after the sample's reads and takes 512 of its 2048 clocks)
            if (sc == 4'd1)      rra <= n[RL-1:0] - RL'(256);
            else if (sc == 4'd2) rra <= n[RL-1:0] - RL'(512);
            else                 rra <= lra;
            case (fst)
                F_IDLE: if (det_go) begin
                    logic [15:0] w1;
                    w1 = det_s + 16'(AM_SYM - AM_BACKOFF + AM_N - 1);   // reference window end
                    fs <= det_s;
                    if ($signed(w1 - det_n) <= 0) begin                 // too late for it
                        resume_set <= 1'b1;
                        resume_val <= det_n + 1'b1;
                    end else begin                                      // preamble window:
                        wend <= det_s + 16'(AM_N - 1 - AM_BACKOFF);     //   already in the ring
                        lra  <= RL'(det_s - 16'(AM_BACKOFF));
                        cnt  <= '0;
                        j    <= 8'd0;
                        fst  <= F_LOAD;
                    end
                end
                F_WAIT: if (sc_step && n == wend) begin
                    lra <= RL'(wend - 16'(AM_N - 1));
                    cnt <= '0;
                    fst <= F_LOAD;
                end
                F_LOAD: begin                       // lra -> rra -> rrq: rrq = sample cnt-2
                    lra <= lra + 1'b1;
                    cnt <= cnt + 1'b1;
                    if (cnt >= 10'd2) begin
                        f_in_v <= 1'b1;
                        f_in_x <= rrq;
                    end
                    if (cnt == 10'(AM_N + 1)) fst <= F_FFT;
                end
                F_FFT: if (f_done) begin
                    f_ra <= 9'(AM_K0);
                    cnt  <= '0;
                    mag  <= '0;
                    fst  <= F_P1;
                end
                F_P1: begin                         // bin f_ra arrives next clock
                    if (cnt != 0) mag <= mag | ones_mag(f_re) | ones_mag(f_im);
                    f_ra <= f_ra + 1'b1;
                    cnt  <= cnt + 1'b1;
                    if (cnt == 10'(NC)) fst <= F_SH;
                end
                F_SH: begin                         // block shift from the OR of magnitudes
                    logic [4:0] bl;
                    bl = '0;
                    for (int i = 0; i < 26; i++) if (mag[i]) bl = 5'(i + 1);
                    sh   <= bl > 5'd15 ? 4'(bl - 5'd15) : 4'd0;
                    f_ra <= 9'(AM_K0);
                    cnt  <= '0;
                    S    <= '0;
                    p2v  <= '0;
                    fst  <= F_P2;
                end
                F_P2: begin
                    // stage 0: issue bin read (cnt < NC); stage 1: Y in; stage 2: products;
                    // stage 3: z; stage 4: |z| into S
                    f_ra <= f_ra + 1'b1;
                    cnt  <= cnt + 1'b1;
                    p2v  <= {p2v[2:0], cnt < 10'(NC)};
                    p2c[0] <= 6'(cnt); p2c[1] <= p2c[0]; p2c[2] <= p2c[1]; p2c[3] <= p2c[2];
                    if (p2v[0]) begin
                        logic signed [15:0] a, b;
                        a = 16'(f_re >>> sh);
                        b = 16'(f_im >>> sh);
                        ya <= a; yb <= b;
                        pc <= yp_q[31:16]; pd <= yp_q[15:0];    // (the old value: written this clock)
                    end
                    if (p2v[1]) begin
                        mac <= ya * pc; mbd <= yb * pd; mbc <= yb * pc; mad <= ya * pd;
                    end
                    if (p2v[2]) begin
                        logic signed [32:0] r_, i_;
                        r_ = 33'(mac) + 33'(mbd);
                        i_ = 33'(mbc) - 33'(mad);
                        z3r <= r_;
                        z3i <= i_;
                    end
                    if (p2v[3]) begin
                        S <= S + 39'(abs33(z3r)) + 39'(abs33(z3i));
                        if (p2c[3] == 6'(NC - 1)) begin
                            if (j == 8'd0) begin
                                sym_v <= 1'b1; sym_j <= j; sym_sh <= sh; sym_zs <= '0;
                                fst <= F_NEXT;
                            end else if (j == 8'd1) begin
                                vc  <= '0; va <= '0; cnt <= '0; vv <= '0;
                                fst <= F_VER;
                            end else begin
                                fst <= F_ZS;
                            end
                        end
                    end
                end
                F_VER: begin                        // even carriers: rotate z back by vdl
                    vv  <= {vv[0], cnt < 10'(NC)};
                    cnt <= cnt + 10'd2;
                    if (cnt < 10'(NC)) begin
                        v1r <= zm_q[65:33];
                        v1i <= zm_q[32:0];
                        v1d <= vdl_rom[cnt[5:0]];
                    end
                    if (vv[0]) begin
                        // Re of z rotated back by v1d x 45 degrees (x sqrt 2 when odd):
                        //   0: r  1: r + i  2: i  3: i - r, and steps 4..7 the same negated,
                        // which the sum below does by subtracting (no negation in series)
                        case (v1d[1:0])
                            2'd0:    v2c <= 35'(v1r);
                            2'd1:    v2c <= 35'(v1r) + 35'(v1i);
                            2'd2:    v2c <= 35'(v1i);
                            default: v2c <= 35'(v1i) - 35'(v1r);
                        endcase
                        v2neg <= v1d[2];
                        v2a <= 34'(abs33(v1r)) + 34'(abs33(v1i));
                    end
                    if (vv[1]) begin
                        vc <= v2neg ? vc - 39'(v2c) : vc + 39'(v2c);
                        va <= va + 39'(v2a);
                    end
                    if (cnt == 10'(NC + 4)) fst <= F_VCMP;
                end
                F_VCMP: begin                       // 5 C >= 2 A, as shifts and adds into a
                    // flop: a constant multiply here was mapped to two cascaded DSPs feeding the
                    // frame FSM's clock enables (~20 ns by nextpnr)
                    vok <= (43'(vc) <<< 2) + 43'(vc) >= $signed({3'b0, va, 1'b0});
                    fst <= F_VEND;
                end
                F_VEND: begin
                    logic ok;
                    ok = vok;
                    ver_v <= 1'b1; ver_ok <= ok; ver_c <= vc; ver_a <= va;
                    if (ok) begin
                        sym_v <= 1'b1; sym_j <= j; sym_sh <= sh; sym_zs <= '0;
                        fst <= F_NEXT;
                    end else begin
                        resume_set <= 1'b1;
                        resume_val <= wend + 16'(AM_RESUME);
                        fst <= F_IDLE;
                    end
                end
                F_ZS: begin                         // soft scale from the symbol's sum of |z|
                    zs  <= bitlen39(S) > 6'd9 ? bitlen39(S) - 6'd9 : 6'd0;
                    cnt <= '0;
                    acc <= '0;
                    p3v <= '0;
                    fst <= F_P3;
                end
                F_P3: begin                         // position cnt: carrier cnt/2, Im then Re
                    p3v <= {p3v[2:0], cnt < 10'(AM_NCB)};
                    cnt <= cnt + 1'b1;
                    if (cnt < 10'(AM_NCB)) begin
                        p3z     <= cnt[0] ? zm_q[65:33] : zm_q[32:0];
                        p3ci[0] <= comb_rom[{msel, cnt[6:0]}];
                    end
                    if (p3v[0]) begin
                        p3s     <= satsoft(p3z, zs);
                        p3ci[1] <= p3ci[0];
                    end
                    if (p3v[1]) begin
                        p3a     <= acc[p3ci[1]];
                        p3s2    <= p3s;
                        p3ci[2] <= p3ci[1];
                    end
                    if (p3v[2]) acc[p3ci[2]] <= p3a + p3s2;
                    if (cnt == 10'(AM_NCB + 3)) begin    // the last sum lands this clock
                        cnt <= '0;
                        fst <= F_P4;
                        sym_v <= 1'b1; sym_j <= j; sym_sh <= sh; sym_zs <= zs;
                    end
                end
                F_P4: begin
                    soft_we <= 1'b1;
                    soft_wa <= sbase + 12'(cnt);
                    soft_wd <= acc[cnt[6:0]];
                    cnt <= cnt + 1'b1;
                    if (cnt + 1'b1 == 10'(ncb)) begin
                        sbase <= sbase + 12'(ncb);
                        if (j == 8'(1 + AM_HDR_SYMS)) begin
                            vit_start <= 1'b1; vit_nbits <= 11'(AM_HDR_BITS); vit_hdr <= 1'b1;
                            fst <= F_HDR;
                        end else if (j > 8'(1 + AM_HDR_SYMS)) begin
                            logic [11:0] pb;
                            pb = pbits + 12'(ncb[6:1]);
                            pbits <= pb;
                            if (pb >= 12'({f_len, 3'b0}) + 12'd22) begin   // last symbol
                                vit_start <= 1'b1; vit_nbits <= 11'(pb); vit_hdr <= 1'b0;
                                resume_set <= 1'b1;
                                resume_val <= wend + 16'(AM_RESUME);
                                fst <= F_IDLE;
                            end else begin
                                fst <= F_NEXT;
                            end
                        end else begin
                            fst <= F_NEXT;
                        end
                    end
                end
                F_HDR: fst <= F_HDRW;
                F_HDRW: if (vit_done_q) begin            // (the last bit was written with done)
                    logic [7:0] l, c;
                    logic [1:0] md;
                    logic ok;
                    l  = hdr_bits[7:0];
                    md = hdr_bits[9:8];
                    for (int i = 0; i < 8; i++) c[7 - i] = hdr_bits[10 + i];
                    ok = c == crc8_10(hdr_bits[9:0]) && l != 0 && l <= 8'(AM_MAXLEN);
                    hdr_v <= 1'b1; hdr_ok <= ok; hdr_len <= l; hdr_mode <= md;
                    if (ok) begin
                        f_len <= l; f_mode <= md; pbits <= '0; sbase <= '0;
                        msel <= md; ncb <= 7'(AM_NCB / rep_of(md));
                        fst <= F_NEXT;
                    end else begin
                        resume_set <= 1'b1;
                        resume_val <= wend + 16'(AM_RESUME);
                        fst <= F_IDLE;
                    end
                end
                F_NEXT: begin                       // on to the next symbol's window
                    if (j == 8'd1) begin          // header next: 4 copies per coded bit
                        msel <= 2'd2; ncb <= 7'(AM_NCB / AM_HDR_REP); sbase <= '0;
                    end
                    j    <= j + 1'b1;
                    wend <= wend + 16'(AM_SYM);
                    fst  <= F_WAIT;
                end
                default: fst <= F_IDLE;
            endcase
        end
    end

    // ---- Viterbi and the payload pass --------------------------------------------------------
    am_vit u_vit (.clk, .rst_n, .start (vit_start), .nbits (vit_nbits), .soft_addr (sra),
                  .soft_q (srq), .busy (vit_busy), .done (vit_done), .bit_we (vit_bwe),
                  .bit_addr (vit_ba), .bit_d (vit_bd));

    logic bits [2048];
    logic [10:0] bra;
    logic        brq;
    always_ff @(posedge clk) begin
        if (vit_bwe) bits[vit_ba] <= vit_bd;
        brq <= bits[bra];
    end
    logic vit_done_q;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) vit_done_q <= 1'b0;
        else        vit_done_q <= vit_done;
    end
    always_ff @(posedge clk) begin
        if (vit_bwe && vit_hdr && vit_ba < 11'd18) hdr_bits[vit_ba[4:0]] <= vit_bd;
    end

    logic [7:0] obuf [AM_MAXLEN];
    always_ff @(posedge clk) ob_q <= obuf[ob_addr];

    typedef enum logic [1:0] {D_IDLE, D_RUN, D_END} dst_t;
    dst_t        dstate;
    logic [10:0] db;                    // bit being requested
    logic        dv;
    logic [10:0] db1;
    logic [15:0] crc;
    logic [6:0]  lf;
    logic [7:0]  byt;
    logic [10:0] nd;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dstate <= D_IDLE; db <= '0; dv <= 1'b0; db1 <= '0; crc <= 16'hFFFF; lf <= 7'h7F;
            byt <= '0; nd <= '0; msg_v <= 1'b0; msg_ok <= 1'b0; msg_len <= '0; bra <= '0;
        end else begin
            msg_v <= 1'b0;
            dv <= 1'b0;
            case (dstate)
                D_IDLE: if (vit_done && !vit_hdr) begin
                    nd  <= {f_len, 3'b0} + 11'd16;
                    db  <= '0; bra <= '0; crc <= 16'hFFFF; lf <= 7'h7F;
                    dstate <= D_RUN;
                end
                D_RUN: begin
                    if (db != nd) begin
                        dv  <= 1'b1;
                        db1 <= db;
                        db  <= db + 1'b1;
                        bra <= db + 1'b1;
                    end else if (!dv) begin
                        dstate <= D_END;
                    end
                    if (dv) begin                   // brq = bit db1
                        logic d;
                        d   = brq ^ lf[6] ^ lf[3];
                        lf  <= {lf[5:0], lf[6] ^ lf[3]};
                        crc <= (crc[15] ^ d) ? ((crc << 1) ^ 16'h1021) : (crc << 1);
                        if (db1 < {f_len, 3'b0}) begin
                            byt[db1[2:0]] <= d;
                            if (db1[2:0] == 3'd7)
                                obuf[db1[9:3]] <= {d, byt[6:0]};
                        end
                    end
                end
                D_END: begin
                    msg_v <= 1'b1; msg_ok <= crc == 16'h0000; msg_len <= f_len;
                    dstate <= D_IDLE;
                end
                default: dstate <= D_IDLE;
            endcase
        end
    end
endmodule
