// Front end of the 802.11a/g receiver: takes int8 I/Q samples one a clock (valid/ready),
// writes every sample into the sample ring and finds packets. The arithmetic and the decision
// rules are wf_model.py's Front and Front.detect/search, sample for sample:
//
//   P16  = sum of x[m] conj(x[m-16]) over the last 32 samples   (short training repeats every 16)
//   E    = sum of |x[m]|^2 over the last 32
//   P64, E64: the same at lag 64 over the last 64                 (long training repeats every 64)
//   X    = cross-correlation with the long training, taps conj(sign(L)) (adds only), in four
//          16-tap pieces added by magnitude (mx = sum of mag(X_g): carrier offset tolerant)
//   M    = mx[n] + mx[n-64],  S = L1 norm of the last 128 samples (two 64-sample sums)
//   detect: DET_N samples in a row with mag(P16) >= 5/8 E and E >= EMIN
//   then:   END_N in a row with mag(P16) < 3/8 E (the short training ended), then RUN64 in a row
//           with mag(P64) >= 3/8 E64 starting at a: the second long training symbol ends near
//           c = a + C_OFS; the peak is the first largest M in [c - XW, c + XW]; it must reach
//           1/4 S (else a false alarm). Coarse CFO from P16 at the detection, fine from P64
//           CFO_LAG samples before the peak (two CORDIC angles).
//
// The metrics come out of a pipeline that moves one step per accepted sample, each tagged with
// its sample index, so the decisions don't depend on when samples arrive. The pipeline stops
// while the state machine can't take a metric (CORDIC, waiting for the engine), which is also
// what stops the input. After a packet is found, the front end keeps taking samples (for the
// engine, through the ring) up to the packet's last sample, which the engine says once it has
// read the SIGNAL field; until then up to the end of the SIGNAL symbol (peak + 80). Detection
// starts again with the next sample. ring_ok keeps the writer from overtaking the engine.
//
// After reset, 128 zero samples are pushed through so the delay lines hold zeros (the model's
// "zeros before the start").
module wf_front import wf_pkg::*; (
    input  logic               clk,
    input  logic               rst_n,
    // samples in
    input  logic               in_valid,
    output logic               in_ready,
    input  logic signed [7:0]  in_i,
    input  logic signed [7:0]  in_q,
    // the sample ring's write port (sample n at address n mod RING)
    output logic               ring_we,
    output logic [9:0]         ring_waddr,
    output logic [15:0]        ring_wdata,
    output logic [SW-1:0]      n_acc,          // samples written so far
    // to the symbol engine
    output logic               pkt_valid,
    input  logic               pkt_ready,
    output logic [SW-1:0]      pkt_npk,        // index of the peak (end of the 2nd long training)
    output logic signed [23:0] pkt_cfo,        // 2^-24 turn per sample
    input  logic               end_valid,      // the packet's last sample is end_idx
    input  logic [SW-1:0]      end_idx,
    input  logic               low_valid,      // the engine still needs samples from eng_low on
    input  logic [SW-1:0]      eng_low,
    // counters
    output logic [31:0]        n_det,
    output logic [31:0]        n_false
);
    // ---- start-up flush ------------------------------------------------------------------
    logic [7:0] fl_cnt;
    logic       flushing;
    assign flushing = fl_cnt != 8'd128;

    // ---- the state machine's states (needed for ce) -------------------------------------------
    typedef enum logic [3:0] {S_DET, S_END, S_REP, S_PEAK, S_ANG16, S_ANG64, S_CFO, S_OFFER, S_PKT, S_WAIT} st_t;
    st_t st;
    logic take, ring_ok, ce;
    assign take    = st inside {S_DET, S_END, S_REP, S_PEAK, S_PKT};
    logic signed [SW-1:0] ahead;              // how far the writer is past the engine's next sample
    assign ahead   = n_acc - eng_low;
    // registered (the compare of two 32-bit counters would otherwise feed every pipeline
    // register's clock enable through ce): one clock old, so one sample of extra margin
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) ring_ok <= 1'b1;
        else        ring_ok <= !low_valid || ahead < SW'(RING - 9);
    end
    assign in_ready = !flushing && take && ring_ok;
    assign ce       = flushing || (in_valid && in_ready);

    // ---- stage A: the sample shift register (x[n] .. x[n-64]) ----------------------------------
    logic [64:0][7:0]  xi, xq;               // [k] = x[n-k] (packed: one reset)
    logic [3:0]        vld;                   // the sample in xs / B / C / D is a real one
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            xi <= '0; xq <= '0;
            fl_cnt <= '0;
            n_acc  <= '0;
            vld    <= '0;
        end else if (ce) begin
            xi <= {xi[63:0], flushing ? 8'd0 : in_i};
            xq <= {xq[63:0], flushing ? 8'd0 : in_q};
            if (flushing) fl_cnt <= fl_cnt + 1'b1;
            else          n_acc  <= n_acc + 1'b1;
            vld <= {vld[2:0], !flushing};
        end
    end
    assign ring_we    = ce && !flushing;
    assign ring_waddr = n_acc[9:0];
    assign ring_wdata = {in_i, in_q};

    // ---- stage B: products, cross-correlation partial sums ----------------------------------
    logic signed [7:0]  x0i, x0q, x16i, x16q, x64i, x64q;
    assign x0i  = $signed(xi[0]), x0q  = $signed(xq[0]);
    assign x16i = $signed(xi[16]), x16q = $signed(xq[16]);
    assign x64i = $signed(xi[64]), x64q = $signed(xq[64]);
    logic signed [16:0] c16r, c16i, c64r, c64i;
    logic [16:0]        e0;
    logic [8:0]         l1;
    logic signed [12:0] xpr [8];
    logic signed [12:0] xpi [8];
    always_ff @(posedge clk) begin
        if (ce) begin
            c16r <= 17'(x0i * x16i) + 17'(x0q * x16q);
            c16i <= 17'(x0q * x16i) - 17'(x0i * x16q);
            c64r <= 17'(x0i * x64i) + 17'(x0q * x64q);
            c64i <= 17'(x0q * x64i) - 17'(x0i * x64q);
            e0   <= 17'(x0i * x0i) + 17'(x0q * x0q);
            l1   <= 9'(x0i[7] ? -9'(x0i) : 9'(x0i)) + 9'(x0q[7] ? -9'(x0q) : 9'(x0q));
            for (int g = 0; g < 8; g++) begin
                logic signed [12:0] ar, ai;
                ar = '0; ai = '0;
                for (int t = 0; t < 8; t++) begin
                    // tap k multiplies x[n-63+k] = xs[63-k]: (xi + j xq)(a - j b)
                    automatic int k = 8 * g + t;
                    automatic logic signed [12:0] vi = 13'($signed(xi[63-k])), vq = 13'($signed(xq[63-k]));
                    ar = ar + (XC_A_NEG[k] ? -vi : vi) + (XC_B_NEG[k] ? -vq : vq);
                    ai = ai + (XC_A_NEG[k] ? -vq : vq) - (XC_B_NEG[k] ? -vi : vi);
                end
                xpr[g] <= ar;
                xpi[g] <= ai;
            end
        end
    end

    // delay lines (shift on ce, no reset: the flush fills them with zeros)
    logic signed [16:0] c16r_d [32];
    logic signed [16:0] c16i_d [32];
    logic [16:0]        e0_d32 [32];
    logic signed [16:0] c64r_d [64];
    logic signed [16:0] c64i_d [64];
    logic [16:0]        e0_d64 [64];
    logic [8:0]         l1_d [64];
    always_ff @(posedge clk) begin
        if (ce) begin
            c16r_d[0] <= c16r; c16i_d[0] <= c16i; e0_d32[0] <= e0;
            for (int k = 1; k < 32; k++) begin c16r_d[k] <= c16r_d[k-1]; c16i_d[k] <= c16i_d[k-1]; e0_d32[k] <= e0_d32[k-1]; end
            c64r_d[0] <= c64r; c64i_d[0] <= c64i; e0_d64[0] <= e0_d32[31]; l1_d[0] <= l1;
            for (int k = 1; k < 64; k++) begin c64r_d[k] <= c64r_d[k-1]; c64i_d[k] <= c64i_d[k-1]; l1_d[k] <= l1_d[k-1]; end
            for (int k = 1; k < 32; k++) e0_d64[k] <= e0_d64[k-1];
        end
    end

    // ---- stage C: moving sums, cross-correlation ---------------------------------------------
    // c16r_d[31] etc. are the values 32 (64) samples older than the one in stage B
    logic signed [21:0] p16r, p16i;
    logic signed [22:0] e32, p64r, p64i, e64;
    logic [15:0]        s1;
    logic signed [13:0] xgr [4];              // the four 16-tap pieces of the cross-correlation
    logic signed [13:0] xgi [4];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            p16r <= '0; p16i <= '0; e32 <= '0; p64r <= '0; p64i <= '0; e64 <= '0; s1 <= '0;
            for (int g = 0; g < 4; g++) begin xgr[g] <= '0; xgi[g] <= '0; end
        end else if (ce) begin
            if (!flushing) begin
                p16r <= p16r + 22'(c16r) - 22'(c16r_d[31]);
                p16i <= p16i + 22'(c16i) - 22'(c16i_d[31]);
                e32  <= e32 + 23'(e0) - 23'(e0_d32[31]);
                p64r <= p64r + 23'(c64r) - 23'(c64r_d[63]);
                p64i <= p64i + 23'(c64i) - 23'(c64i_d[63]);
                e64  <= e64 + 23'(e0) - 23'(e0_d64[31]);
                s1   <= s1 + 16'(l1) - 16'(l1_d[63]);
            end
            for (int g = 0; g < 4; g++) begin
                xgr[g] <= 14'(xpr[2*g]) + 14'(xpr[2*g+1]);
                xgi[g] <= 14'(xpi[2*g]) + 14'(xpi[2*g+1]);
            end
        end
    end

    // ---- stage D: magnitudes -------------------------------------------------------------------
    logic signed [21:0] p16r_d, p16i_d;
    logic signed [22:0] p64r_dd, p64i_dd, e32_d, e64_d;
    logic [24:0]        m16, m64;
    logic [16:0]        mx;
    logic [15:0]        s1_q;
    always_ff @(posedge clk) begin
        if (ce) begin
            m16     <= mag_approx(24'(p16r), 24'(p16i));
            m64     <= mag_approx(24'(p64r), 24'(p64i));
            mx      <= 17'(mag_approx(24'(xgr[0]), 24'(xgi[0]))) + 17'(mag_approx(24'(xgr[1]), 24'(xgi[1])))
                     + 17'(mag_approx(24'(xgr[2]), 24'(xgi[2]))) + 17'(mag_approx(24'(xgr[3]), 24'(xgi[3])));
            p16r_d  <= p16r; p16i_d <= p16i;
            p64r_dd <= p64r; p64i_dd <= p64i;
            e32_d   <= e32;  e64_d  <= e64;
            s1_q    <= s1;
        end
    end
    logic [16:0]        mx_d [64];
    logic [15:0]        s1_d [64];
    logic signed [22:0] p64r_d16 [16];
    logic signed [22:0] p64i_d16 [16];
    always_ff @(posedge clk) begin
        if (ce) begin
            mx_d[0] <= mx; s1_d[0] <= s1_q;
            for (int k = 1; k < 64; k++) begin mx_d[k] <= mx_d[k-1]; s1_d[k] <= s1_d[k-1]; end
            p64r_d16[0] <= p64r_dd; p64i_d16[0] <= p64i_dd;
            for (int k = 1; k < 16; k++) begin p64r_d16[k] <= p64r_d16[k-1]; p64i_d16[k] <= p64i_d16[k-1]; end
        end
    end

    // ---- stage E: decisions ----------------------------------------------------------------------
    logic               e_vld, plat, low, rep;
    logic [16:0]        mm, ss;
    logic signed [21:0] e_p16r, e_p16i;
    logic signed [22:0] e_p64r, e_p64i;
    logic [SW-1:0]      nm;                   // index of the metric in stage E
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            e_vld <= 1'b0; plat <= 1'b0; low <= 1'b0; rep <= 1'b0; mm <= '0; ss <= '0;
            e_p16r <= '0; e_p16i <= '0; e_p64r <= '0; e_p64i <= '0; nm <= '1;
        end else if (ce) begin
            e_vld  <= vld[3];
            if (vld[3]) nm <= nm + 1'b1;
            plat   <= (28'(m16) * THR_DEN >= 28'(e32_d) * THR_NUM) && (e32_d >= EMIN);
            low    <= (28'(m16) * END_DEN <  28'(e32_d) * END_NUM) || (e32_d < EMIN);
            rep    <= (28'(m64) * R64_DEN >= 28'(e64_d) * R64_NUM) && (e64_d >= 2 * EMIN);
            mm     <= mx + mx_d[63];
            ss     <= 17'(s1_q) + 17'(s1_d[63]);
            e_p16r <= p16r_d;  e_p16i <= p16i_d;
            e_p64r <= p64r_d16[15]; e_p64i <= p64i_d16[15];    // P64 of sample nm - 16
        end
    end

    // ---- the state machine --------------------------------------------------------------------
    logic [8:0]          run, tcnt;
    logic [SW-1:0]       a_n, c_n, npk, lim, last;
    logic                lim_final;
    logic [17:0]         best;                // M + 1, so 0 = none yet
    logic [16:0]         s_pk;
    logic signed [21:0]  cp16r, cp16i;
    logic signed [22:0]  cp64r, cp64i;
    logic                cor_start, cor_done;
    logic signed [23:0]  cor_x, cor_y;
    logic signed [15:0]  cor_a, th16;
    logic                eat;                 // stage E's metric is taken this clock
    assign eat = ce && !flushing && e_vld;

    wf_cordic u_cordic (.clk, .rst_n, .start (cor_start), .x_in (cor_x), .y_in (cor_y), .done (cor_done), .angle (cor_a));

    logic signed [SW-1:0] d_c;                // nm - (c - XW), signed
    assign d_c = nm - (c_n - SW'(XW));

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_DET; run <= '0; tcnt <= '0; a_n <= '0; c_n <= '0; npk <= '0; lim <= '0; last <= '0;
            lim_final <= 1'b0; best <= '0; s_pk <= '0; cp16r <= '0; cp16i <= '0; cp64r <= '0; cp64i <= '0;
            cor_start <= 1'b0; cor_x <= '0; cor_y <= '0; th16 <= '0; pkt_valid <= 1'b0; pkt_npk <= '0; pkt_cfo <= '0;
            n_det <= '0; n_false <= '0;
        end else begin
            cor_start <= 1'b0;
            if (end_valid) begin lim <= end_idx; lim_final <= 1'b1; end
            if (eat) last <= nm;
            case (st)
                S_DET: if (eat) begin
                    if (plat) begin
                        run <= run + 1'b1;
                        if (run + 1'b1 == 9'(DET_N)) begin
                            st <= S_END; run <= '0; tcnt <= '0; cp16r <= e_p16r; cp16i <= e_p16i;
                            n_det <= n_det + 1'b1;
                        end
                    end else run <= '0;
                end
                S_END: if (eat) begin
                    tcnt <= tcnt + 1'b1;
                    if (low) begin
                        run <= run + 1'b1;
                        if (run + 1'b1 == 9'(END_N)) begin st <= S_REP; run <= '0; tcnt <= '0; end
                        else if (tcnt + 1'b1 >= 9'(SRCH_MAX)) begin st <= S_DET; run <= '0; n_false <= n_false + 1'b1; end
                    end else begin
                        run <= '0;
                        if (tcnt + 1'b1 >= 9'(SRCH_MAX)) begin st <= S_DET; n_false <= n_false + 1'b1; end
                    end
                end
                S_REP: if (eat) begin
                    tcnt <= tcnt + 1'b1;
                    if (rep) begin
                        if (run == 0) a_n <= nm;
                        run <= run + 1'b1;
                        if (run + 1'b1 == 9'(RUN64)) begin
                            st <= S_PEAK; best <= '0;
                            c_n <= (run == 0 ? nm : a_n) + SW'(C_OFS);
                        end else if (tcnt + 1'b1 >= 9'(SRCH_MAX)) begin st <= S_DET; run <= '0; n_false <= n_false + 1'b1; end
                    end else begin
                        run <= '0;
                        if (tcnt + 1'b1 >= 9'(SRCH_MAX)) begin st <= S_DET; n_false <= n_false + 1'b1; end
                    end
                end
                S_PEAK: if (eat && !d_c[SW-1]) begin
                    if (18'(mm) + 1'b1 > best) begin
                        best <= 18'(mm) + 1'b1; npk <= nm; s_pk <= ss; cp64r <= e_p64r; cp64i <= e_p64i;
                    end
                    if (nm == c_n + SW'(XW)) begin
                        // the last one may be the best: decide on the updated values
                        automatic logic [16:0] bm = (18'(mm) + 1'b1 > best) ? mm : 17'(best - 1'b1);
                        automatic logic [16:0] bs = (18'(mm) + 1'b1 > best) ? ss : s_pk;
                        if (19'(bm) * XC_DEN >= 19'(bs) * XC_NUM) begin
                            st <= S_ANG16; cor_start <= 1'b1; cor_x <= 24'(cp16r); cor_y <= 24'(cp16i);
                        end else begin
                            st <= S_DET; run <= '0; n_false <= n_false + 1'b1;
                        end
                    end
                end
                S_ANG16: if (cor_done) begin
                    th16 <= cor_a; st <= S_ANG64; cor_start <= 1'b1; cor_x <= 24'(cp64r); cor_y <= 24'(cp64i);
                end
                S_ANG64: if (cor_done) begin
                    // cfo = 16 th16 + 4 wrap16(th64 - 4 th16)   (2^-24 turn per sample, 24 bits)
                    automatic logic signed [15:0] d = cor_a - (th16 <<< 2);
                    pkt_cfo   <= (24'(th16) <<< 4) + (24'(d) <<< 2);
                    pkt_npk   <= npk;
                    st        <= S_OFFER;
                    pkt_valid <= 1'b1;
                end
                S_OFFER: if (pkt_ready) begin
                    pkt_valid <= 1'b0; st <= S_PKT; lim <= npk + 32'd80; lim_final <= 1'b0;
                end
                S_PKT: if (eat && nm == lim) begin
                    if (lim_final) begin st <= S_DET; run <= '0; end
                    else st <= S_WAIT;
                end
                S_WAIT: if (lim_final) begin
                    if (lim == last) begin st <= S_DET; run <= '0; end
                    else st <= S_PKT;
                end
                default: st <= S_DET;
            endcase
        end
    end
endmodule
