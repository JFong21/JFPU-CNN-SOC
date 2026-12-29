// Human-voice detector for the search drone: hears a person shouting under the rotors.
// Bit for bit voice/model/vdmodel.py (voice/dv/test_vd.py checks every stage against it).
//
//   mic samples (beamformer/rtl/fir_dc.sv: 8 mics, 48.8 kHz, 16-bit, one per clock)
//     -> delay-and-sum, 9 beams: 0 straight down, 1..8 tilted 40 degrees towards azimuth
//        0, 45, ..., 315 (clockwise from the nose)                 48.8 kHz, 19-bit
//     -> low-pass FIR, 32 taps, keep 1 in 4                        12.2 kHz, 20-bit
//     -> biquad 0: high-pass 250 Hz; biquads 1..16: notches at the rotor harmonics
//        firmware sets from the motor RPM the flight controller reports
//     -> y16 = sat16(y >>> 3); per frame of 256 samples (21 ms) and beam: energy R0 and
//        autocorrelation R(L), L = 24..151 (a voice's pitch, 81..509 Hz)
//     -> per beam and frame: voiced, above the noise floor, pitch steady -> "speech";
//        detected when a beam has K speech frames of the last 16; the direction is the beam
//        with the most energy above its floor (the ring is small: at voice frequencies the
//        beams are wide, and a count of frames says little about where the voice is)
//
// One multiplier does the signal work, through a 4-stage pipeline (issue, read, multiply,
// accumulate). Per 12.2 kHz sample (8192 clocks) the work is about 4 x 80 (beams) + 9 x
// (37 decimator + 170 biquads + 135 autocorrelation + 6 decision) = ~3400 clocks; a 48.8 kHz
// beam pass (every 2048 clocks) may cut in between two beams. The once-a-frame decision has two
// small multiplies of its own. The RAMs (filter state, histories) are zeroed at power-up only;
// after rst_n the first frames see sound from before it.
//
// Registers (word offset adr[8:2] in the 512-byte window; whole-word writes only, anything
// else reads 0):
//   0x00 CTRL     RW [0] on (reset 1): frames are judged; off clears the floors and histories
//                 R  [15:8] beams (9)
//   0x01 CFG      RW [7:0] THR: speech needs 16 E > THR N (reset 24), [15:8] RHO: voiced
//                    needs R(L) >= RHO/256 R0 (reset 80), [20:16] K: detected with >= K speech
//                    frames of the last 16 (reset 3), [27:24] RISE: the floor creeps up by
//                    N >> RISE + 1 a frame (reset 7)
//   0x02 NOTCH_EN RW [15:0] notch k on
//   0x03 EVENT    R  [7:0] frames judged (wraps), [8] detected (a beam has >= K speech frames
//                    of the last 16), [9] speech in this frame, [15:12] the direction: the
//                    beam with the most energy above its floor, among those hearing speech in
//                    this frame if any, [20:16] the most speech frames of the last 16 any beam
//                    has, [31:24] the direction beam's pitch lag
//   0x04 FRAMES   R  frames judged
//   0x08..0x0B LAGMASK RW 128 bits, bit i: lag 24 + i is never a pitch (the rotors' periods)
//   0x10..0x1F NOTCH_C RW [17:0] notch k: 2 cos(2 pi f / 12207.03125) in Q14 (signed)
//   0x40 + 4b + i, beam b < 9: i = 0 E (mean y16^2 of the last frame), 1 N (noise floor),
//                 2 [0] above the floor, [1] voiced, [2] speech, [12:8] speech frames of the
//                 last 16, [23:16] pitch lag; 3 [15:0] speech history (bit 0 = last frame)
// The beam table and EVENT change together once a frame (every 21 ms); firmware that reads
// across that moment can see two frames mixed.
module vd_core import vd_pkg::*; (
    input  logic        clk,
    input  logic        rst_n,
    // mic samples, channel 0..7 in order
    input  logic        in_v,
    input  logic [2:0]  in_ch,
    input  logic signed [15:0] in_y,
    // registers
    input  logic        wr,              // whole-word write
    input  logic [6:0]  adr,             // word offset
    input  logic [31:0] dat_w,
    output logic [31:0] rd_dat,          // combinational, for adr
    // a frame was judged (for testbenches and interrupts)
    output logic        frame_done,
    output logic        s12_done         // a 12.2 kHz sample went through every beam
);
    localparam int NB  = VD_NBEAM;
    localparam int CF  = VD_COEF_FRAC;

    // ---- memories ---------------------------------------------------------------------
    logic signed [15:0] mh  [256];                    // {mic, slot[4:0]}
    logic signed [18:0] bh  [1024];                   // {beam, slot[5:0]}
    logic signed [19:0] z1  [512], z2 [512];          // {beam, signal[4:0]}: last two values
    logic signed [15:0] ah  [4096];                   // {beam, sample[7:0]}
    logic signed [39:0] rac [2048];                   // {beam, lag[6:0]}
    logic signed [39:0] r0acc [VD_NBEAM];             // R0 so far, per beam
    initial begin
        for (int i = 0; i < 256; i++)  mh[i] = '0;
        for (int i = 0; i < 1024; i++) bh[i] = '0;
        for (int i = 0; i < 512; i++)  begin z1[i] = '0; z2[i] = '0; end
        for (int i = 0; i < 4096; i++) ah[i] = '0;
        for (int i = 0; i < 2048; i++) rac[i] = '0;
        for (int i = 0; i < NB; i++)   r0acc[i] = '0;
    end

    // ---- registers --------------------------------------------------------------------
    logic               on;
    logic [7:0]         thr, rho;
    logic [4:0]         kmin;
    logic [3:0]         rise;
    logic [15:0]        nen;
    logic signed [17:0] nc [16];
    logic [127:0]       lmask;
    // snapshot taken as each 12.2 kHz sample starts
    logic [7:0]         s_thr, s_rho;
    logic [4:0]         s_k;
    logic [3:0]         s_rise;
    logic [15:0]        s_nen;
    logic signed [17:0] s_nc [16];
    logic [127:0]       s_lmask;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            on <= 1'b1;
            thr <= 8'(VD_THR_DEF); rho <= 8'(VD_RHO_DEF); kmin <= 5'(VD_K_DEF); rise <= 4'(VD_RISE_DEF);
            nen <= '0; lmask <= '0;
            for (int i = 0; i < 16; i++) nc[i] <= '0;
        end else if (wr) begin
            case (adr) inside
                7'h00: on <= dat_w[0];
                7'h01: begin thr <= dat_w[7:0]; rho <= dat_w[15:8]; kmin <= dat_w[20:16]; rise <= dat_w[27:24]; end
                7'h02: nen <= dat_w[15:0];
                [7'h08:7'h0B]: lmask[32 * adr[1:0] +: 32] <= dat_w;
                [7'h10:7'h1F]: nc[adr[3:0]] <= dat_w[17:0];
                default: ;
            endcase
        end
    end

    // per-beam results
    logic [31:0] bE [NB], bN [NB];
    logic [15:0] bhist [NB];
    logic [7:0]  blag [NB], plag [NB];
    logic        bsnr [NB], bvoi [NB], bsp [NB], binit [NB], pvoi [NB];
    logic [7:0]  seq;
    logic [31:0] nframes;
    logic        ev_det, ev_sp;
    logic [3:0]  ev_beam;
    logic [4:0]  ev_cnt;
    logic [7:0]  ev_lag;

    function automatic logic [4:0] popc(logic [15:0] v);
        logic [4:0] n = '0;
        for (int i = 0; i < 16; i++) n += 5'(v[i]);
        return n;
    endfunction

    always_comb begin
        rd_dat = '0;
        case (adr) inside
            7'h00: rd_dat = {16'd0, 8'(NB), 7'd0, on};
            7'h01: rd_dat = {4'd0, rise, 3'd0, kmin, rho, thr};
            7'h02: rd_dat = {16'd0, nen};
            7'h03: rd_dat = {ev_lag, 3'd0, ev_cnt, ev_beam, 2'd0, ev_sp, ev_det, seq};
            7'h04: rd_dat = nframes;
            [7'h08:7'h0B]: rd_dat = lmask[32 * adr[1:0] +: 32];
            [7'h10:7'h1F]: rd_dat = 32'(signed'(nc[adr[3:0]]));
            [7'h40:7'h7F]: if (adr[5:2] < 4'(NB)) begin
                case (adr[1:0])
                    2'd0: rd_dat = bE[adr[5:2]];
                    2'd1: rd_dat = bN[adr[5:2]];
                    2'd2: rd_dat = {8'd0, blag[adr[5:2]], 3'd0, popc(bhist[adr[5:2]]), 5'd0,
                                    bsp[adr[5:2]], bvoi[adr[5:2]], bsnr[adr[5:2]]};
                    default: rd_dat = {16'd0, bhist[adr[5:2]]};
                endcase
            end
            default: ;
        endcase
    end

    // ---- mic history and 48.8 kHz pass requests ---------------------------------------
    logic [4:0] mwp, bf_new;
    logic       pend48;
    logic       bf_take;                                 // the sequencer starts that pass
    always_ff @(posedge clk) if (in_v) mh[{in_ch, mwp}] <= in_y;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mwp <= '0; pend48 <= 1'b0; bf_new <= '0;
        end else begin
            if (bf_take) pend48 <= 1'b0;
            if (in_v && in_ch == 3'd7) begin
                pend48 <= 1'b1;
                bf_new <= mwp;
                mwp    <= mwp + 1'b1;
            end
        end
    end
    // a pass is ~80 clocks and samples come every 2048: one is never still pending
`ifndef SYNTHESIS
    always_ff @(posedge clk) if (rst_n && in_v && in_ch == 3'd7 && pend48 && !bf_take)
        $error("vd_core: 48.8 kHz pass overrun");
`endif

    // ---- the MAC pipeline ------------------------------------------------------------------
    typedef enum logic [2:0] {K_BF, K_DEC, K_BQ, K_R0, K_AC} kind_t;
    typedef struct packed {
        logic       v;
        kind_t      kind;
        logic       first, last;
        logic [3:0] b;
        logic [2:0] j;          // biquad term / unused
        logic [6:0] li;         // lag index
        logic [17:0] k;         // coefficient (or delay fraction)
    } tok_t;

    /* verilator lint_off UNUSEDSIGNAL */
    tok_t iss, t1, t2, t3;            // (t3 keeps only what the accumulate stage needs)
    /* verilator lint_on UNUSEDSIGNAL */
    // read addresses, set with iss
    logic [7:0]  a_mh0, a_mh1;
    logic [9:0]  a_bh;
    logic [8:0]  a_z;
    logic [11:0] a_ah;
    logic [10:0] a_rac;
    // read data (one clock after the address)
    logic signed [15:0] d_mh0, d_mh1, d_ah;
    logic signed [18:0] d_bh;
    logic signed [19:0] d_z1, d_z2;
    logic signed [39:0] d_rac;
    always_ff @(posedge clk) begin
        d_mh0 <= mh[a_mh0];
        d_mh1 <= mh[a_mh1];
        d_bh  <= bh[a_bh];
        d_z1  <= z1[a_z];
        d_z2  <= z2[a_z];
        d_ah  <= ah[a_ah];
        d_rac <= rac[a_rac];
    end

    logic signed [19:0] xq;               // the biquad chain's current input
    logic signed [15:0] ycur;             // this beam's y16
    logic signed [24:0] ma;
    logic signed [17:0] mb;
    logic signed [42:0] prod;
    logic signed [15:0] x0_2;             // beamformer: x0 carried to the accumulator
    logic signed [15:0] x0_3;
    logic signed [39:0] rac_2, rac_3;     // autocorrelation: the old sum carried along
    logic [10:0]        arac_1, arac_2, arac_3;
    logic signed [19:0] z1s, z1n;         // biquad: old z1[s], z1[s + 1]
    logic signed [47:0] acc;
    logic signed [47:0] res;
    logic               res_v;
    logic [3:0]         res_b;
    logic               ac_first;         // this sample starts a frame: overwrite, and scan
    logic signed [39:0] r0old;
    logic signed [39:0] bestr;
    logic [6:0]         bestli;
    logic               bestv;
    logic [5:0]         bwp;              // beam history write pointer

    always_ff @(posedge clk) begin
        // stage 1 -> 2: operands
        t2 <= t1;
        x0_2 <= d_mh0;
        rac_2 <= d_rac;
        arac_2 <= arac_1;
        case (t1.kind)
            K_BF:  begin ma <= 25'(d_mh1) - 25'(d_mh0); mb <= {9'd0, t1.k[8:0]}; end
            K_DEC: begin ma <= 25'(d_bh); mb <= t1.k; end
            K_BQ:  begin
                case (t1.j)
                    3'd0: ma <= 25'(xq);
                    3'd1: ma <= 25'(d_z1);
                    3'd2: ma <= 25'(d_z2);
                    3'd3: ma <= 25'(d_z1);
                    default: ma <= 25'(d_z2);
                endcase
                mb <= t1.k;
            end
            K_R0:  begin ma <= 25'(ycur); mb <= 18'(ycur); end
            default: begin ma <= 25'(ycur); mb <= 18'(d_ah); end
        endcase
        // stage 2 -> 3: multiply
        t3 <= t2;
        prod <= ma * mb;
        x0_3 <= x0_2;
        rac_3 <= rac_2;
        arac_3 <= arac_2;
    end
    always_ff @(posedge clk) begin
        t1 <= iss;
        arac_1 <= a_rac;
        if (t1.v && t1.kind == K_BQ && t1.j == 3'd1) z1s <= d_z1;
        if (t1.v && t1.kind == K_BQ && t1.j == 3'd3) z1n <= d_z1;
    end

    // stage 3: accumulate / write back
    logic signed [47:0] acc_n;
    logic signed [39:0] rac_n;
    always_comb begin
        acc_n = t3.first ? '0 : acc;
        case (t3.kind)
            K_BF:    acc_n = acc_n + 48'(x0_3) + (48'(prod) >>> VD_DLY_FRAC);
            default: acc_n = acc_n + 48'(prod);
        endcase
        rac_n = (ac_first ? 40'sd0 : rac_3) + 40'(prod);
    end
    always_ff @(posedge clk) begin
        res_v <= 1'b0;
        if (t3.v) begin
            if (t3.kind == K_AC) begin
                rac[arac_3] <= rac_n;
                if (t3.last) begin res_v <= 1'b1; res_b <= t3.b; end
            end else if (t3.kind == K_R0) begin
                r0old <= r0acc[t3.b];
                r0acc[t3.b] <= (ac_first ? 40'sd0 : r0acc[t3.b]) + 40'(prod);
            end else begin
                acc <= acc_n;
                if (t3.last) begin
                    res <= acc_n;
                    res_v <= 1'b1;
                    res_b <= t3.b;
                    if (t3.kind == K_BF) bh[{t3.b, bwp}] <= 19'(acc_n);
                end
            end
        end
    end
    // best lag of the frame that just ended: a later lag has to beat the best by 1/8.
    // The bar (bestr + bestr/8 when positive) is kept in its own register, worked out from rac_3
    // in the cycle bestr takes it, so the compare that enables bestr/bestli is one 40-bit compare
    // of two flops, not the add and then the compare (Vivado, drone build: bestr -> bestli CE,
    // 19 levels with 15 CARRY4, guide 68). bestthr always equals the old expression of bestr
    logic signed [39:0] bestthr;
    always_ff @(posedge clk) begin
        if (t3.v && t3.kind == K_R0) bestv <= 1'b0;
        if (t3.v && t3.kind == K_AC && ac_first && !s_lmask[t3.li]) begin
            if (!bestv || rac_3 > bestthr) begin
                bestv   <= 1'b1;
                bestr   <= rac_3;
                bestthr <= rac_3 + (rac_3 > 0 ? (rac_3 >>> 3) : 40'sd0);
                bestli  <= t3.li;
            end
        end
    end

    // ---- the sequencer -----------------------------------------------------------------------
    typedef enum logic [4:0] {
        S_IDLE, S_BF, S_BF_W, S_DEC, S_DEC_W, S_BQ, S_BQ_W, S_BQ_END, S_Y, S_AC, S_AC_W,
        S_D1, S_D2, S_D3, S_NEXT, S_NEXT_B, S_EV, S_FIN
    } st_t;
    st_t st;
    logic [1:0] phase;                    // 48.8 kHz passes into the current 12.2 kHz sample
    logic       pend12, in12, have_prev, decide;
    logic [5:0] dec_new;
    logic [3:0] b;                        // beam of the 12.2 kHz pass
    logic [3:0] ib;                       // issue loop: beam
    logic [7:0] ic;                       // issue loop: counter
    logic [4:0] sec;
    logic [7:0] sidx;
    // best-beam search across the frame's decisions
    logic [3:0]  bb;
    logic [4:0]  bc;
    logic signed [32:0] bbx;
    logic        bcv, bbsp;
    // decision temporaries
    logic [31:0] dE, dNold, dNn;
    logic        dsnr, dvoi, dsp;
    logic [63:0] drho;                   // rho * R0, a stage ahead of its compare (timing)
    logic [7:0]  dlag;

    function automatic logic signed [17:0] bq_k(logic [4:0] s, logic [2:0] j);
        logic signed [17:0] c;
        if (s == 5'd0) begin
            case (j)
                3'd0: return 18'(VD_HPF_K0);
                3'd1: return 18'(VD_HPF_K1);
                3'd2: return 18'(VD_HPF_K2);
                3'd3: return 18'(VD_HPF_K3);
                default: return 18'(VD_HPF_K4);
            endcase
        end
        c = s_nc[4'(s - 5'd1)];
        case (j)
            3'd0: return 18'sd16384;
            3'd1: return -c;
            3'd2: return 18'sd16384;
            3'd3: return c - (c >>> VD_NOTCH_RSH);
            default: return -18'(VD_NOTCH_A2);
        endcase
    endfunction

    function automatic logic signed [19:0] sat20(logic signed [47:0] v);
        if (v > 48'sd524287) return 20'sd524287;
        if (v < -48'sd524288) return -20'sd524288;
        return 20'(v);
    endfunction

    function automatic logic signed [15:0] sat16(logic signed [19:0] v);
        if (v > 20'sd32767) return 16'sd32767;
        if (v < -20'sd32768) return -16'sd32768;
        return 16'(v);
    endfunction

    function automatic logic near(logic [8:0] a, logic [8:0] bv);
        logic signed [10:0] d;
        d = 11'(a) - 11'(bv);
        if (d < 0) d = -d;
        return d <= 11'(bv) >> 3;
    endfunction

    logic signed [19:0] yq;
    assign yq = (sec == 5'd0 || s_nen[4'(sec - 5'd1)]) ? sat20((res + 48'sd8192) >>> CF) : xq;

    logic [4:0] dly_k;
    logic [7:0] dly_f;
    logic [12:0] dly_v;
    always_comb begin                     // ib < NB whenever it is used
        dly_v = '0;
        for (int i = 0; i < NB; i++) if (ib == 4'(i)) dly_v = VD_DLY[i][ic[2:0]];
    end
    assign dly_k = dly_v[12:8];
    assign dly_f = dly_v[7:0];

    assign bf_take = (st == S_IDLE || st == S_NEXT) && pend48;
    // testbench taps: the decimator's output (xq, beam b) / the chain's output
    /* verilator lint_off UNUSEDSIGNAL */
    logic mon_dec, mon_y;
    /* verilator lint_on UNUSEDSIGNAL */
    assign mon_dec = st == S_BQ && sec == '0 && ic == '0;
    assign mon_y   = st == S_Y;

    // RAM write ports for the sequencer's states, each in a plain clocked block (no reset)
    // so synthesis can map them to block RAM:
    //   S_BQ_W   biquad sec of beam b: z1 <- its input, z2 <- the old z1
    //   S_BQ_END the chain's output values, at slot NSEC
    //   S_Y      the y16 history
    logic               z_we, ah_we;
    logic [8:0]         z_wa;
    logic signed [19:0] z1_wd, z2_wd;
    always_comb begin
        z_we  = rst_n && ((st == S_BQ_W && res_v) || st == S_BQ_END);
        z_wa  = st == S_BQ_END ? {b, 5'(VD_NSEC)} : {b, sec};
        z1_wd = xq;
        z2_wd = st == S_BQ_END ? z1n : z1s;
        ah_we = rst_n && st == S_Y;
    end
    always_ff @(posedge clk) begin
        if (z_we) begin
            z1[z_wa] <= z1_wd;
            z2[z_wa] <= z2_wd;
        end
        if (ah_we) ah[{b, sidx}] <= sat16(xq >>> VD_AC_SHIFT);
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE;
            iss <= '0;
            phase <= '0; pend12 <= 1'b0; in12 <= 1'b0; have_prev <= 1'b0; decide <= 1'b0;
            dec_new <= '0; b <= '0; ib <= '0; ic <= '0; sec <= '0; sidx <= '0; bwp <= '0;
            ac_first <= 1'b0;
            a_mh0 <= '0; a_mh1 <= '0; a_bh <= '0; a_z <= '0; a_ah <= '0; a_rac <= '0;
            xq <= '0; ycur <= '0;
            seq <= '0; nframes <= '0; ev_det <= 1'b0; ev_beam <= '0; ev_cnt <= '0; ev_lag <= '0;
            bb <= '0; bc <= '0; bbx <= '0; bcv <= 1'b0; bbsp <= 1'b0; ev_sp <= 1'b0;
            frame_done <= 1'b0; s12_done <= 1'b0;
            s_thr <= '0; s_rho <= '0; s_k <= '0; s_rise <= '0; s_nen <= '0; s_lmask <= '0;
            for (int i = 0; i < 16; i++) s_nc[i] <= '0;
            for (int i = 0; i < NB; i++) begin
                bE[i] <= '0; bN[i] <= '0; bhist[i] <= '0; blag[i] <= '0; plag[i] <= '0;
                bsnr[i] <= 1'b0; bvoi[i] <= 1'b0; bsp[i] <= 1'b0; binit[i] <= 1'b0; pvoi[i] <= 1'b0;
            end
        end else begin
            iss <= '0;
            frame_done <= 1'b0;
            s12_done <= 1'b0;
            if (!on) begin                       // off: forget everything learned
                for (int i = 0; i < NB; i++) begin
                    binit[i] <= 1'b0; bhist[i] <= '0; pvoi[i] <= 1'b0;
                end
            end
            case (st)
            S_IDLE, S_NEXT: begin
                if (pend48) begin                // a beam pass first: it can't wait long
                    st <= S_BF; ib <= '0; ic <= '0;
                end else if (in12 && st == S_NEXT) begin
                    st <= S_DEC; ic <= '0;
                end else if (pend12) begin
                    pend12 <= 1'b0; in12 <= 1'b1; b <= '0; ic <= '0; st <= S_DEC;
                    s_thr <= thr; s_rho <= rho; s_k <= kmin; s_rise <= rise; s_nen <= nen;
                    s_lmask <= lmask;
                    for (int i = 0; i < 16; i++) s_nc[i] <= nc[i];
                    ac_first <= sidx == '0;
                    decide <= sidx == '0 && have_prev && on;
                    bcv <= 1'b0;
                    bc <= '0;
                end else begin
                    st <= S_IDLE;
                end
            end
            // ---- 48.8 kHz: 9 beams x 8 mics ----
            S_BF: begin
                iss.v <= 1'b1; iss.kind <= K_BF; iss.b <= ib;
                iss.first <= ic[2:0] == 3'd0; iss.last <= ic[2:0] == 3'd7;
                iss.k <= {10'd0, dly_f};
                a_mh0 <= {ic[2:0], bf_new - dly_k};
                a_mh1 <= {ic[2:0], bf_new - dly_k - 5'd1};
                if (ic[2:0] == 3'd7) begin
                    ic <= '0;
                    if (ib == 4'(NB - 1)) st <= S_BF_W;
                    else ib <= ib + 1'b1;
                end else ic <= ic + 1'b1;
            end
            S_BF_W: if (res_v && res_b == 4'(NB - 1)) begin
                bwp <= bwp + 1'b1;
                phase <= phase + 1'b1;
                if (phase == 2'd3) begin
                    pend12 <= 1'b1;
                    dec_new <= bwp;
`ifndef SYNTHESIS
                    if (pend12 || in12) $error("vd_core: 12.2 kHz pass overrun");
`endif
                end
                st <= in12 ? S_NEXT : S_IDLE;
            end
            // ---- 12.2 kHz, beam b: decimator ----
            S_DEC: begin
                iss.v <= 1'b1; iss.kind <= K_DEC; iss.b <= b;
                iss.first <= ic == 8'd0; iss.last <= ic == 8'(VD_DEC_TAPS - 1);
                iss.k <= 18'(VD_DEC_H[ic[4:0]]);
                a_bh <= {b, dec_new - 6'(ic[4:0])};
                if (ic == 8'(VD_DEC_TAPS - 1)) st <= S_DEC_W;
                ic <= ic + 1'b1;
            end
            S_DEC_W: if (res_v) begin
                xq <= sat20((res + 48'sd8192) >>> CF);
                sec <= '0; ic <= '0; st <= S_BQ;
            end
            // ---- biquad sec: 5 terms ----
            S_BQ: begin
                iss.v <= 1'b1; iss.kind <= K_BQ; iss.b <= b; iss.j <= ic[2:0];
                iss.first <= ic == 8'd0; iss.last <= ic == 8'd4;
                iss.k <= bq_k(sec, ic[2:0]);
                a_z <= {b, ic[2:0] >= 3'd3 ? sec + 5'd1 : sec};
                if (ic == 8'd4) st <= S_BQ_W;
                ic <= ic + 1'b1;
            end
            S_BQ_W: if (res_v) begin             // (z1/z2 written by the RAM port below)
                xq <= yq;
                ic <= '0;
                if (sec == 5'(VD_NSEC - 1)) st <= S_BQ_END;
                else begin sec <= sec + 1'b1; st <= S_BQ; end
            end
            S_BQ_END: begin                      // the chain's output keeps its own two values
                st <= S_Y;
            end
            S_Y: begin
                ycur <= sat16(xq >>> VD_AC_SHIFT);  // (and into ah, below)
                ic <= '0;
                st <= S_AC;
                // R0 first
                iss.v <= 1'b1; iss.kind <= K_R0; iss.b <= b;
            end
            // ---- autocorrelation: 128 lags ----
            S_AC: begin
                iss.v <= 1'b1; iss.kind <= K_AC; iss.b <= b; iss.li <= ic[6:0];
                iss.first <= ic == 8'd0; iss.last <= ic == 8'(VD_NLAG - 1);
                a_ah <= {b, sidx - 8'(VD_LAG0) - ic};
                a_rac <= {b, ic[6:0]};
                if (ic == 8'(VD_NLAG - 1)) st <= S_AC_W;
                ic <= ic + 1'b1;
            end
            S_AC_W: if (res_v) st <= decide ? S_D1 : S_NEXT_B;
            // ---- the frame that ended: this beam's verdict ----
            S_D1: begin
                logic [31:0] e;
                e = (r0old >>> VD_FRAME_LOG2) > 40'sh00FFFFFFFF ? 32'hFFFF_FFFF : 32'(r0old >>> VD_FRAME_LOG2);
                dE <= e;
                dNold <= binit[b] ? bN[b] : e;
                dlag <= 8'(VD_LAG0) + (bestv ? 8'(bestli) : 8'd0);
                drho <= 64'(s_rho) * 64'(r0old);
                st <= S_D2;
            end
            S_D2: begin
                logic st_ok;
                st_ok = pvoi[b] && (near({1'b0, dlag}, {1'b0, plag[b]}) || near({1'b0, dlag}, {plag[b], 1'b0}) ||
                                    near({dlag, 1'b0}, {1'b0, plag[b]}));
                dsnr <= 64'(dE) * 64'd16 > 64'(s_thr) * 64'(dNold);
                if (!binit[b])            dNn <= dE;
                else if (dE < dNold)      dNn <= dNold - ((dNold - dE) >> 2);
                else                      dNn <= (33'(dNold) + (33'(dNold) >> s_rise) + 33'd1) > 33'hFFFF_FFFF ?
                                                 32'hFFFF_FFFF : dNold + (dNold >> s_rise) + 32'd1;
                dvoi <= bestv && bestr > 0 && (64'(bestr) <<< 8) >= drho;
                dsp <= st_ok;                    // ANDed with snr and voiced in S_D3
                st <= S_D3;
            end
            S_D3: begin
                logic sp;
                logic [15:0] h;
                logic [4:0]  c;
                logic signed [32:0] ex;
                sp = dsnr && dvoi && dsp;
                h  = {bhist[b][14:0], sp};
                c  = popc(h);
                bE[b] <= dE; bN[b] <= dNn; bsnr[b] <= dsnr; bvoi[b] <= dvoi; bsp[b] <= sp;
                blag[b] <= dlag; bhist[b] <= h; binit[b] <= 1'b1;
                pvoi[b] <= dvoi; plag[b] <= dlag;
                ex = 33'(dE) - 33'(dNold);
                if (c > bc) bc <= c;
                // the direction: most energy above the floor, beams hearing speech now first
                if (!bcv || (sp && !bbsp) || (sp == bbsp && ex > bbx)) begin
                    bcv <= 1'b1; bb <= b; bbx <= ex; bbsp <= sp;
                end
                st <= S_NEXT_B;
            end
            S_NEXT_B: begin
                if (b == 4'(NB - 1)) st <= decide ? S_EV : S_FIN;
                else begin b <= b + 1'b1; ic <= '0; st <= S_NEXT; end
            end
            S_EV: begin
                seq <= seq + 1'b1;
                nframes <= nframes + 1'b1;
                ev_det <= bc >= s_k;
                ev_sp <= bbsp;
                ev_beam <= bb;
                ev_cnt <= bc;
                ev_lag <= blag[bb];
                frame_done <= 1'b1;
                st <= S_FIN;
            end
            S_FIN: begin
                sidx <= sidx + 1'b1;
                if (sidx == 8'hFF) have_prev <= 1'b1;
                in12 <= 1'b0;
                s12_done <= 1'b1;
                st <= S_IDLE;
            end
            default: st <= S_IDLE;
            endcase
        end
    end
endmodule
