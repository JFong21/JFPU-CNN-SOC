// Noise-removal engine: 48.8 kHz samples in, the cleaned samples out 576 samples (11.8 ms) later.
// Bit exact with dnmodel.run.
//
//   samples -> 1024-sample ring -> every HOP = 256 new samples, one frame of work:
//     LOAD  the last 512 samples, oldest first, x sqrt-Hann (Q15, rounded) -> dn_fft      516 clk
//     FFT1  forward FFT                                                                  ~4,700
//     BINS  bins 0..84: keep X[k] (xs RAM); p = re^2 + im^2 -> log2q -> minus L_OFS
//           -> the network's input RAM                                                    ~90
//     NN    dn_nn: 85 gains, Q14                                                       ~95,000
//     SYN   Y = g X >> 20 for bins 0..84 (g = 1 in bypass, else at least the floor), loaded as
//           conj(Y) into bins k and Y into N - k, zeros elsewhere: a forward FFT of conj(Y)
//           is N * the inverse FFT of Y, and Y's inverse is real                           516
//     FFT2  that FFT                                                                     ~4,700
//     OLA   v = Re * window >> 18; the first half plus the last frame's second half (OLA RAM)
//           -> output ring at the frame's first sample; the second half -> OLA RAM            516
//   About 106,000 clocks. The output ring is read LAT = 576 samples behind the input, so a frame
//   has 64 sample periods (131,072 clocks) to finish: the samples it finishes are due from then.
//   If a frame is still running when the next is due, the next is skipped (overruns counts it);
//   simulation also stops with an error if a frame finishes too late for its output.
//
// Switches (sw), latched when a frame starts: sw[2] bypass (gain 1 on bins 0..84: the same
// delay and band, no noise removal), sw[1:0] attenuation floor: 0 none, 1 -20 dB, 2 -12 dB,
// 3 -6 dB. The input gain and the volume are applied outside (dn_core).
// After reset: 256 clocks clearing the OLA RAM (and dn_nn its GRU state); the first frame is
// taken when 512 samples are in.
module dn_engine import dn_pkg::*; #(
    parameter WIN_INIT = "dn_win.hex",
    parameter TW_INIT  = "dn_tw.hex",
    parameter W_INIT   = "dn_w.hex",
    parameter B_INIT   = "dn_b.hex",
    parameter ACT_INIT = "dn_act.hex"
)(
    input  logic               clk,
    input  logic               rst_n,
    input  logic               s_v,             // a new input sample (every 2048 clocks)
    input  logic signed [15:0] s_x,
    input  logic [2:0]         sw,
    output logic               o_v,             // one clock after s_v: the played sample
    output logic signed [15:0] o_x,             //   (0 for the first LAT samples)
    output logic [7:0]         overruns,
    output logic               busy             // a frame is being worked on
);
    localparam int LN = DN_LOG2N;
    localparam int RL = 10;
    localparam int W  = DN_W;
    localparam int XW = 25;                      // |X| of a 16-bit frame < 2**23.4
    localparam int NB = DN_NB;
    localparam int VW = 26;                      // v = Re * w >> 18 < 2**24 (W-bit FFT words)

    // ---- input ring, hop counter, output ring and playback --------------------------------------
    logic [RL-1:0]      wp, ring_ra;
    logic signed [15:0] ring_q;
    dn_ram #(.AW (RL), .DW (16)) u_ring (.clk, .we (s_v), .wa (wp), .wd (s_x), .ra (ring_ra),
                                        .rq (ring_q));

    logic               ob_we;
    logic [RL-1:0]      ob_wa;
    logic signed [15:0] ob_wd, ob_q;
    dn_ram #(.AW (RL), .DW (16)) u_obuf (.clk, .we (ob_we), .wa (ob_wa), .wd (ob_wd),
                                        .ra (wp - RL'(DN_LAT)), .rq (ob_q));

    logic [7:0]  hcnt;
    logic        primed;
    logic [9:0]  nin;                            // samples in, saturating at LAT
    logic        rd_v, rd_ok;
    logic        trig;
    assign trig = s_v && &hcnt && primed;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wp <= '0; hcnt <= '0; primed <= 1'b0; nin <= '0; rd_v <= 1'b0; rd_ok <= 1'b0;
            o_v <= 1'b0; o_x <= '0;
        end else begin
            rd_v <= s_v;                         // ob_q is read at s_v (address wp - LAT)
            o_v  <= rd_v;
            if (rd_v) o_x <= rd_ok ? ob_q : 16'sd0;
            if (s_v) begin
                rd_ok <= nin >= 10'(DN_LAT);
                wp    <= wp + 1'b1;
                hcnt  <= hcnt + 1'b1;
                if (nin < 10'(DN_LAT)) nin <= nin + 1'b1;
                if (&hcnt) primed <= 1'b1;
            end
        end
    end

    // ---- frame state machine --------------------------------------------------------------------
    typedef enum logic [3:0] {CLR, IDLE, LOAD, F1GO, F1, BINS, NNGO, NN, SYN, F2GO, F2, OLA, FIN}
        st_t;
    st_t            st;
    logic [RL-9:0]  base;                        // first sample of the frame: {base, 8'b0}
    logic [LN:0]    li;                          // LOAD / SYN / OLA index, bit LN = all issued
    logic [3:0]     wt;
    logic           c_byp;
    logic [1:0]     c_floor;
    logic           fft_done, fft_busy, fft_go, nn_done, nn_busy, nn_start;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= CLR; base <= '0; li <= '0; wt <= '0; c_byp <= 1'b0; c_floor <= '0;
            overruns <= '0; fft_go <= 1'b0; nn_start <= 1'b0;
        end else begin
            fft_go   <= 1'b0;
            nn_start <= 1'b0;
            if (trig && st != IDLE && overruns != 8'hFF) overruns <= overruns + 1'b1;
            case (st)
                CLR: begin                       // OLA RAM to zero (the writes are below)
                    li <= li + 1'b1;
                    if (li == (LN+1)'(255)) begin
                        li <= '0;
                        st <= IDLE;
                    end
                end
                IDLE: if (trig && !nn_busy) begin
                    st      <= LOAD;
                    base    <= (RL-8)'((wp + 1'b1) >> 8) - (RL-8)'(DN_N >> 8);
                    li      <= '0;
                    c_byp   <= sw[2];
                    c_floor <= sw[1:0];
                end
                LOAD: if (li[LN]) begin
                    st <= F1GO; wt <= 4'd4;
                end else li <= li + 1'b1;
                F1GO: begin                      // let the last load write land
                    wt <= wt - 1'b1;
                    if (wt == 4'd1) begin
                        fft_go <= 1'b1; st <= F1;
                    end
                end
                F1: if (fft_done) begin
                    st <= BINS; li <= '0;
                end
                BINS: if (li == (LN+1)'(NB)) begin
                    st <= NNGO; wt <= 4'd7;
                end else li <= li + 1'b1;
                NNGO: begin
                    wt <= wt - 1'b1;
                    if (wt == 4'd1) begin
                        nn_start <= 1'b1; st <= NN;
                    end
                end
                NN: if (nn_done) begin
                    st <= SYN; li <= '0;
                end
                SYN: if (li[LN]) begin
                    st <= F2GO; wt <= 4'd5;
                end else li <= li + 1'b1;
                F2GO: begin
                    wt <= wt - 1'b1;
                    if (wt == 4'd1) begin
                        fft_go <= 1'b1; st <= F2;
                    end
                end
                F2: if (fft_done) begin
                    st <= OLA; li <= '0;
                end
                OLA: if (li[LN]) begin
                    st <= FIN; wt <= 4'd5;
                end else li <= li + 1'b1;
                FIN: begin
                    wt <= wt - 1'b1;
                    if (wt == 4'd1) st <= IDLE;
                end
                default: st <= IDLE;
            endcase
        end
    end
    assign busy = st != IDLE && st != CLR;

    // ---- window ROM (LOAD and OLA) ----------------------------------------------------------------
    logic [15:0] win_q;
    dn_rom #(.AW (LN), .DW (16), .INIT (WIN_INIT)) u_win (.clk, .ra (li[LN-1:0]), .rq (win_q));
    assign ring_ra = {base, 8'b0} + RL'(li[LN-1:0]);

    // ---- LOAD: ring x window -> FFT ----------------------------------------------------------------
    logic               l1, l2, l3;
    logic [LN-1:0]      li1, li2, li3;
    logic signed [31:0] lprod;
    logic signed [15:0] lx;
    // ---- SYN: g X -> FFT -----------------------------------------------------------------------------
    logic               y1, y2, y3, y4;
    logic [LN-1:0]      yi1, yi2, yi3;
    logic               yin1, yin2, yin3, yc1, yc2, yc3;   // in band, conjugate
    logic [15:0]        gsel;
    logic signed [XW+16:0] ypr, ypi;
    logic signed [W-1:0]   yre, yim;
    logic [6:0]         sk;                       // bin read in SYN
    logic [LN-1:0]      si;
    assign si = li[LN-1:0];
    always_comb sk = si <= LN'(256) ? 7'(si) : 7'(LN'(DN_N) - si);
    wire s_inb = li[LN] ? 1'b0 : (si <= LN'(256) ? si < LN'(NB) : (LN'(DN_N) - si) < LN'(NB));

    logic [6:0]         g_ra;
    logic [15:0]        g_q;
    logic [2*XW-1:0]    xs [128];
    logic [2*XW-1:0]    xs_q;
    logic               xs_we;
    logic [6:0]         xs_wa;
    logic [2*XW-1:0]    xs_wd;
    always_ff @(posedge clk) begin
        if (xs_we) xs[xs_wa] <= xs_wd;
        xs_q <= xs[sk];
    end
    assign g_ra = sk;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            l1 <= 1'b0; l2 <= 1'b0; l3 <= 1'b0; y1 <= 1'b0; y2 <= 1'b0; y3 <= 1'b0; y4 <= 1'b0;
        end else begin
            l1 <= st == LOAD && !li[LN];
            l2 <= l1;
            l3 <= l2;
            y1 <= st == SYN && !li[LN];
            y2 <= y1;
            y3 <= y2;
            y4 <= y3;
        end
    end
    wire [15:0] gfl = c_floor == 2'd1 ? 16'(DN_GFLOOR1) : c_floor == 2'd2 ? 16'(DN_GFLOOR2) :
                      c_floor == 2'd3 ? 16'(DN_GFLOOR3) : 16'd0;
    always_ff @(posedge clk) begin
        li1 <= li[LN-1:0]; li2 <= li1; li3 <= li2;
        lprod <= ring_q * $signed({1'b0, win_q[14:0]});
        begin
            logic signed [31:0] r;
            r = (lprod + 32'sd16384) >>> 15;
            lx <= r > 32767 ? 16'sd32767 : r < -32768 ? -16'sd32768 : r[15:0];
        end
        yi1 <= si; yi2 <= yi1; yi3 <= yi2;
        yin1 <= s_inb; yin2 <= yin1; yin3 <= yin2;
        yc1 <= si <= LN'(256); yc2 <= yc1; yc3 <= yc2;
        // clock 1: xs_q, g_q here
        gsel <= c_byp ? 16'd16384 : (g_q > gfl ? g_q : gfl);
        // (gsel lines up with xs_q one clock later: keep xs_q too)
    end
    logic [2*XW-1:0] xs_q2;
    always_ff @(posedge clk) begin
        xs_q2 <= xs_q;
        ypr <= $signed({1'b0, gsel}) * $signed(xs_q2[2*XW-1:XW]);
        ypi <= $signed({1'b0, gsel}) * $signed(xs_q2[XW-1:0]);
    end
    // the products are ready at clock 3 (yi3): round, shift, conjugate into registers (clock 4)
    logic [LN-1:0] yi4;
    always_ff @(posedge clk) begin
        logic signed [XW+16:0] rr, ri;
        rr = (ypr + (XW+17)'(1 << (13 + DN_PRE))) >>> (14 + DN_PRE);
        ri = (ypi + (XW+17)'(1 << (13 + DN_PRE))) >>> (14 + DN_PRE);
        yre <= yin3 ? W'(rr) : '0;
        yim <= yin3 ? (yc3 ? -W'(ri) : W'(ri)) : '0;
        yi4 <= yi3;
    end

    // pipeline alignment for SYN: xs_q and g_q arrive at clock 1, gsel/xs_q2 at 2, ypr at 3,
    // the load value at 4.
    logic               ld_we;
    logic [LN-1:0]      ld_idx;
    logic signed [W-1:0] ld_re, ld_im;
    always_comb begin
        ld_we = 1'b0; ld_idx = '0; ld_re = '0; ld_im = '0;
        if (l3) begin
            ld_we = 1'b1; ld_idx = li3; ld_re = W'(lx); ld_im = '0;
        end else if (y4) begin
            ld_we = 1'b1; ld_idx = yi4; ld_re = yre; ld_im = yim;
        end
    end

    // ---- the FFT -------------------------------------------------------------------------------------
    logic [LN-1:0]       fft_ra;
    logic signed [W-1:0] fre, fim;
    dn_fft #(.TW_INIT (TW_INIT)) u_fft (
        .clk, .rst_n, .ld_we, .ld_idx, .ld_re, .ld_im, .go (fft_go), .busy (fft_busy),
        .done (fft_done), .rd_addr (fft_ra), .rd_re (fre), .rd_im (fim));
    assign fft_ra = li[LN-1:0];

    // ---- BINS: keep X, power, log -> network input -------------------------------------------------
    logic               b1, b2, b3, b4;
    logic [6:0]         bk1, bk2, bk3, bk4;
    logic [2*XW-1:0]    sq_re, sq_im;
    logic [2*XW:0]      pw, pw4;
    logic [5:0]         lz4;
    logic               x_we;
    logic [6:0]         x_wa;
    logic signed [15:0] x_wd;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            b1 <= 1'b0; b2 <= 1'b0; b3 <= 1'b0; b4 <= 1'b0; x_we <= 1'b0; xs_we <= 1'b0;
        end else begin
            b1 <= st == BINS && li < (LN+1)'(NB);
            b2 <= b1; b3 <= b2; b4 <= b3;
            x_we  <= b4;
            xs_we <= b1;
        end
    end
    always_ff @(posedge clk) begin
        bk1 <= li[6:0]; bk2 <= bk1; bk3 <= bk2; bk4 <= bk3;
        // clock 1: fre/fim here
        xs_wa <= bk1;   // (xs_we follows b1: write at clock 2 the values registered at 1)
        xs_wd <= {XW'(fre), XW'(fim)};
        sq_re <= XW'(fre) * XW'(fre);
        sq_im <= XW'(fim) * XW'(fim);
        pw    <= (2*XW+1)'(sq_re) + (2*XW+1)'(sq_im);
        // clock 4: leading one of pw
        pw4 <= pw;
        begin
            logic [5:0] m;
            m = '0;
            for (int b = 0; b <= 2 * XW; b++) if (pw[b]) m = 6'(b);
            lz4 <= m;
        end
        // clock 5: log2q - L_OFS
        x_wa <= bk4;
        begin
            logic [2*XW:0] sh;
            logic [2:0]    fr;
            sh = lz4 >= 6'd3 ? pw4 >> (lz4 - 6'd3) : pw4 << (6'd3 - lz4);
            fr = sh[2:0];
            x_wd <= pw4 == '0 ? -16'(DN_L_OFS) : 16'({lz4, fr}) - 16'(DN_L_OFS);
        end
    end

    dn_nn #(.W_INIT (W_INIT), .B_INIT (B_INIT), .ACT_INIT (ACT_INIT)) u_nn (
        .clk, .rst_n, .start (nn_start), .busy (nn_busy), .done (nn_done),
        .x_we, .x_wa, .x_wd, .g_ra, .g_q);

    // ---- OLA: window, overlap-add, output ring -----------------------------------------------------
    logic               o1, o2, o3;
    logic [LN-1:0]      oi1, oi2, oi3;
    logic signed [W+16:0] oprod;
    logic signed [VW-1:0] ola [256];
    logic signed [VW-1:0] ola_q;
    logic               ola_we;
    logic [7:0]         ola_wa;
    logic signed [VW-1:0] ola_wd;
    always_ff @(posedge clk) begin
        if (ola_we) ola[ola_wa] <= ola_wd;
        ola_q <= ola[oi2[7:0]];
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            o1 <= 1'b0; o2 <= 1'b0; o3 <= 1'b0;
        end else begin
            o1 <= st == OLA && !li[LN];
            o2 <= o1; o3 <= o2;
        end
    end
    always_ff @(posedge clk) begin
        oi1 <= li[LN-1:0]; oi2 <= oi1; oi3 <= oi2;
        oprod <= fre * $signed({1'b0, win_q[14:0]});         // clock 2 (fre, win_q at 1)
    end
    wire signed [W+16:0] vfull = (oprod + (W+17)'(1 << 17)) >>> 18;      // clock 2
    logic signed [VW-1:0] v3;                                             // clock 3
    always_ff @(posedge clk) v3 <= VW'(vfull);
    wire signed [VW:0]   osum = (VW+1)'(ola_q) + (VW+1)'(v3);
    always_comb begin
        ola_we = 1'b0; ola_wa = '0; ola_wd = '0;
        if (st == CLR) begin
            ola_we = 1'b1; ola_wa = li[7:0]; ola_wd = '0;
        end else if (o3 && oi3[LN-1]) begin       // second half: keep for the next frame
            ola_we = 1'b1; ola_wa = oi3[7:0]; ola_wd = v3;
        end
    end
    // first half: finish (saturate) and write the output ring a clock later
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) ob_we <= 1'b0;
        else        ob_we <= o3 && !oi3[LN-1];
    end
    always_ff @(posedge clk) begin
        ob_wa <= {base, 8'b0} + RL'(oi3[7:0]);
        ob_wd <= osum > (VW+1)'(32767) ? 16'sd32767 : osum < -(VW+1)'(32768) ? -16'sd32768 : 16'(osum);
    end

`ifndef SYNTHESIS
    // a frame must be done before its first output sample is due (64 samples after its start)
    int unsigned since;
    always_ff @(posedge clk) if (rst_n) begin
        if (trig) since <= 0;
        else if (s_v) since <= since + 1;
        if (s_v && busy && since >= 64)
            $error("dn_engine: frame still running %0d samples after it started", since);
        if (b1) assert (fre < (1 <<< (XW - 1)) && fre >= -(1 <<< (XW - 1)) &&
                        fim < (1 <<< (XW - 1)) && fim >= -(1 <<< (XW - 1)))
            else $error("dn_engine: spectrum word wider than %0d bits", XW);
        if (o2) assert (vfull < (1 <<< (VW - 1)) && vfull >= -(1 <<< (VW - 1)))
            else $error("dn_engine: OLA word overflow");
    end
`endif
endmodule
