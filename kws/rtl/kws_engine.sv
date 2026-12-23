// Keyword-spotter feature engine: audio samples in, one row of 24 log band energies out every
// 1024 samples (21 ms). Bit exact with kws/model/kwsmodel.py features().
//
//   samples -> 1024-sample ring -> every 256 new samples: the last 512 x Hann -> sp_fft
//           -> |X|^2 of bins 0..255, summed over FPF = 4 FFT frames (bin RAM)
//           -> on the 4th frame: 24 triangular bands (BANDS) -> log -> feature byte (out_*)
//
// The window, FFT and log are the spectrogram's (spectro/rtl, spectro/model/spmodel.py).
//
// One FFT frame, in states:
//   LOAD   the last 512 samples, oldest first, times the window, into sp_fft (512 clocks)
//   FFT    wait for sp_fft (~4,700 clocks)
//   POWER  bins 0..255: p = re^2 + im^2 plus the bin's sum so far (0 on the first frame of a
//          feature frame) back into the bin RAM. Pipelined, one bin a clock, as in sp_engine
//   FINISH let the last bin through the pipeline; on the 4th frame go on to BANDS
//   BANDS  bins K0..K1 one at a time (13 clocks each, plenty: a frame is due every 524,288):
//          read the bin's sum s and its table entry (slot j, weight w); s*w by shift and add
//          (9 clocks, w is 9 bits), s*(256-w) = s*256 - s*w. Bin k adds s*w to band sum j and
//          s*(256-w) to band sum j+1. The slot never decreases and steps by at most 1 (model/
//          gen.py checks the table), so two running sums do it: LO (sum j) and HI (sum j+1).
//          When the slot steps, LO is final: it goes out, HI becomes LO. After K1, LO and HI
//          go out. Sum i is band i-1; sums 0 and NMEL+1 are the triangles' outer halves (dropped)
//   EMIT   a finished sum: leading one, then log = 8*msb + 3 bits after it (as spectro),
//          feature = clamp(log - FOFF, 0, 255), written as byte (frame, band) (3 clocks)
// If a frame is still running when the next one is due, that one is skipped and OVERRUN counts
// it (it can't happen at 100 MHz: the work is ~7,000 clocks of the 524,288 between frames).
//
// en = 0 holds everything in its start state: ring empty, first FFT frame after 512 samples,
// feature frame 0 = FFT frames 0..3. So the model's features(samples since en) is the reference.
module kws_engine import sp_pkg::*, kws_pkg::*; #(
    parameter HANN_INIT = "sp_hann.hex",
    parameter TW_INIT   = "sp_twiddle.hex",
    parameter MEL_INIT  = "kws_mel.hex"
)(
    input  logic               clk,
    input  logic               rst_n,
    input  logic               en,
    input  logic               s_v,
    input  logic signed [15:0] s_x,
    // one feature byte: frame number (low bits), band, value
    output logic               out_we,
    output logic [31:0]        out_frame,
    output logic [4:0]         out_band,
    output logic [7:0]         out_val,
    output logic [31:0]        frames,       // feature frames finished since en
    output logic [7:0]         overruns,     // saturating
    output logic [4:0]         level         // bit length of the loudest sample of the last hop
);
    localparam int LN = SP_LOG2N;
    localparam int RL = SP_RING_LOG2;
    localparam int NB = LN - 1;
    localparam int AW = KWS_BIN_W;
    localparam int MW = KWS_MEL_W;

    logic run_n;                                 // the engine's own reset: rst_n and en
    assign run_n = en;

    // ---- sample ring, hop counter, level --------------------------------------------------
    logic signed [15:0] ring [2 ** RL];
    logic [RL-1:0]      wp, ring_ra;
    logic signed [15:0] ring_q;
    always_ff @(posedge clk) begin
        if (s_v && run_n) ring[wp] <= s_x;
        ring_q <= ring[ring_ra];
    end

    logic [7:0]  hcnt;
    logic        primed;
    logic [15:0] peak;
    logic        trig;
    assign trig = s_v && &hcnt && primed;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wp <= '0; hcnt <= '0; primed <= 1'b0; peak <= '0; level <= '0;
        end else if (!run_n) begin
            wp <= '0; hcnt <= '0; primed <= 1'b0; peak <= '0; level <= '0;
        end else if (s_v) begin
            logic [15:0] a, pk;
            a  = s_x[15] ? 16'(-s_x) : 16'(s_x);
            pk = a > peak ? a : peak;
            wp   <= wp + 1'b1;
            hcnt <= hcnt + 1'b1;
            if (&hcnt) begin
                primed <= 1'b1;
                peak   <= '0;
                level  <= '0;
                for (int b = 0; b < 16; b++) if (pk > 16'((1 << b) - 1)) level <= 5'(b + 1);
            end else begin
                peak <= pk;
            end
        end
    end

    // ---- frame state machine ----------------------------------------------------------------
    typedef enum logic [3:0] {IDLE, LOAD, FFT, POWER, FINISH, B_RD, B_WT, B_LD, B_MUL, B_UPD,
                              F_LO, F_HI, E_MSB, E_LOG, E_OUT} st_t;
    st_t            st;
    logic [RL-9:0]  base;
    logic [LN-1:0]  li;
    logic [NB:0]    pk_i;
    logic [3:0]     fin;
    logic [1:0]     fc;                          // FFT frame within the feature frame
    logic           c_first;
    logic           fft_done, fft_busy;

    // BANDS / EMIT
    logic [NB-1:0]  bk;                          // bin
    logic           b_first;                     // first bin of the pass
    logic [4:0]     cur;                         // slot of LO
    logic [MW-1:0]  lo_s, hi_s;                  // running sums cur and cur+1
    logic [AW-1:0]  s_r;
    logic [4:0]     slot_r;
    logic [8:0]     w_r;
    logic [3:0]     mcnt;
    logic [MW-1:0]  plo;
    logic [MW-1:0]  ev;                          // the sum being emitted
    logic [4:0]     ei;                          // its index (band + 1)
    logic [1:0]     after;                       // after the emit: 0 next bin, 1 F_LO, 2 F_HI, 3 done
    logic [5:0]     em;                          // leading one of ev
    logic [8:0]     el;                          // log of ev

    logic [AW-1:0]  bin_q;
    logic [13:0]    mel_q;

    function automatic logic [5:0] msb(input logic [MW-1:0] x);
        msb = '0;
        for (int i = 0; i < MW; i++) msb = x[i] ? 6'(i) : msb;
    endfunction

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= IDLE; base <= '0; li <= '0; pk_i <= '0; fin <= '0; fc <= '0; c_first <= 1'b0;
            overruns <= '0; frames <= '0;
            bk <= '0; b_first <= 1'b0; cur <= '0; lo_s <= '0; hi_s <= '0;
            s_r <= '0; slot_r <= '0; w_r <= '0; mcnt <= '0; plo <= '0; ev <= '0; ei <= '0;
            after <= '0; em <= '0; el <= '0;
            out_we <= 1'b0; out_frame <= '0; out_band <= '0; out_val <= '0;
        end else if (!run_n) begin
            st <= IDLE; fc <= '0; overruns <= '0; frames <= '0; out_we <= 1'b0;
        end else begin
            out_we <= 1'b0;
            if (trig && st != IDLE && overruns != 8'hFF) overruns <= overruns + 1'b1;
            case (st)
                IDLE: if (trig) begin
                    st   <= LOAD;
                    // a hop ends with the sample at wp: the frame's 512 samples start at wp+1-512
                    base <= (RL-8)'((wp + 1'b1) >> 8) - (RL-8)'(SP_N >> 8);
                    li   <= '0;
                end
                LOAD: begin
                    li <= li + 1'b1;
                    if (&li) st <= FFT;
                end
                FFT: if (fft_done) begin
                    st      <= POWER;
                    pk_i    <= '0;
                    c_first <= fc == '0;
                end
                POWER: begin
                    if (!pk_i[NB]) pk_i <= pk_i + 1'b1;
                    else begin
                        st  <= FINISH;
                        fin <= 4'd8;             // let the last bin through the pipeline
                    end
                end
                FINISH: begin
                    fin <= fin - 1'b1;
                    if (fin == 4'd1) begin
                        fc <= fc + 1'b1;
                        if (fc == 2'(KWS_FPF - 1)) begin
                            st      <= B_RD;
                            bk      <= NB'(KWS_K0);
                            b_first <= 1'b1;
                        end else begin
                            st <= IDLE;
                        end
                    end
                end
                // ---- bands: one bin ----
                B_RD: st <= B_WT;                // bin RAM and table read at bk
                B_WT: st <= B_LD;                // (registered outputs)
                B_LD: begin
                    s_r    <= bin_q;
                    slot_r <= mel_q[13:9];
                    w_r    <= mel_q[8:0];
                    plo    <= '0;
                    mcnt   <= '0;
                    st     <= B_MUL;
                end
                B_MUL: begin                     // plo = s * w, one bit of w a clock
                    if (w_r[mcnt]) plo <= plo + (MW'(s_r) << mcnt);
                    mcnt <= mcnt + 1'b1;
                    if (mcnt == 4'd8) st <= B_UPD;
                end
                B_UPD: begin
                    logic [MW-1:0] phi;
                    logic          step, last;
                    phi  = (MW'(s_r) << 8) - plo;     // s * (256 - w)
                    step = !b_first && slot_r != cur;
                    last = bk == NB'(KWS_K1);
                    b_first <= 1'b0;
                    bk      <= bk + 1'b1;
                    if (b_first) begin
                        lo_s <= plo; hi_s <= phi; cur <= slot_r;
                    end else if (!step) begin
                        lo_s <= lo_s + plo; hi_s <= hi_s + phi;
                    end else begin               // the slot stepped by one: LO is final
                        ev   <= lo_s; ei <= cur;
                        lo_s <= hi_s + plo; hi_s <= phi; cur <= slot_r;
                    end
                    if (step) begin
                        st    <= E_MSB;
                        after <= last ? 2'd1 : 2'd0;
                    end else begin
                        st    <= last ? F_LO : B_RD;
                    end
                end
                // ---- after the last bin: LO, then HI ----
                F_LO: begin
                    ev <= lo_s; ei <= cur; after <= 2'd2; st <= E_MSB;
                end
                F_HI: begin
                    ev <= hi_s; ei <= cur + 1'b1; after <= 2'd3; st <= E_MSB;
                end
                // ---- emit one finished sum ----
                E_MSB: begin
                    em <= msb(ev);
                    st <= E_LOG;
                end
                E_LOG: begin
                    logic [MW+2:0] sh;
                    sh = (MW+3)'(ev) << 3;
                    sh = sh >> em;
                    el <= (ev == '0) ? 9'd0 : 9'({em, 3'b000}) + 9'(sh[2:0]);
                    st <= E_OUT;
                end
                E_OUT: begin
                    logic signed [10:0] v;
                    v = 11'(el) - 11'(KWS_FOFF);
                    out_we    <= ei >= 5'd1 && ei <= 5'(KWS_NMEL);
                    out_band  <= ei - 1'b1;
                    out_frame <= frames;
                    out_val   <= v < 0 ? 8'd0 : v > 255 ? 8'd255 : v[7:0];
                    case (after)
                        2'd0: st <= B_RD;
                        2'd1: st <= F_LO;
                        2'd2: st <= F_HI;
                        default: begin
                            st     <= IDLE;
                            frames <= frames + 1'b1;
                        end
                    endcase
                end
                default: st <= IDLE;
            endcase
        end
    end

    // ---- LOAD: ring x window -> FFT ---------------------------------------------------------
    logic [15:0] hann [SP_N];
    initial $readmemh(HANN_INIT, hann);
    logic [15:0] hann_q;
    logic        lv1, lv2;
    logic signed [31:0] lprod;
    logic        fin_v;
    logic signed [15:0] fin_x;
    assign ring_ra = {base, 8'b0} + RL'(li);
    always_ff @(posedge clk) hann_q <= hann[li];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            lv1 <= 1'b0; lv2 <= 1'b0; fin_v <= 1'b0;
        end else begin
            lv1   <= st == LOAD;
            lv2   <= lv1;
            fin_v <= lv2;
        end
    end
    always_ff @(posedge clk) begin
        logic signed [31:0] r;
        lprod <= ring_q * $signed({1'b0, hann_q[14:0]});
        r = (lprod + 32'sd16384) >>> 15;
        fin_x <= r > 32767 ? 16'sd32767 : r < -32768 ? -16'sd32768 : r[15:0];
    end

    logic [LN-1:0]          fft_ra;
    logic signed [SP_W-1:0] fre, fim;
    sp_fft #(.TW_INIT (TW_INIT)) u_fft (
        .clk, .rst_n, .in_v (fin_v), .in_x (fin_x), .busy (fft_busy), .done (fft_done),
        .rd_addr (fft_ra), .rd_re (fre), .rd_im (fim));

    // ---- POWER: |X|^2 summed per bin over the feature frame ---------------------------------
    logic [AW-1:0] bin_ram [SP_NBIN];
    logic [NB-1:0] bin_ra, bin_wa;
    logic          bin_we;
    logic [AW-1:0] bin_wd;
    assign fft_ra = LN'(pk_i[NB-1:0]);
    always_ff @(posedge clk) begin
        if (bin_we) bin_ram[bin_wa] <= bin_wd;
        bin_q <= bin_ram[bin_ra];
    end

    logic [13:0] mel [SP_NBIN];
    initial $readmemh(MEL_INIT, mel);
    always_ff @(posedge clk) mel_q <= mel[bk];

    // pipeline as sp_engine, by the clock (pvN) in which bin pkN is here: 1 X[k] out of the FFT
    // RAM  2 registered  3 squares (DSP product register)  4 squares again (DSP output register),
    // the bin's sum so far out of the bin RAM: add  5 the new sum -> bin RAM
    logic          pv1, pv2, pv3, pv4, pv5;
    logic [NB-1:0] pk1, pk2, pk3, pk4, pk5;
    logic signed [SP_W-1:0] fre2, fim2;
    logic [2*SP_W-1:0] sq_r3, sq_i3, sq_r, sq_i;
    logic [AW-1:0] s4;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pv1 <= 1'b0; pv2 <= 1'b0; pv3 <= 1'b0; pv4 <= 1'b0; pv5 <= 1'b0;
        end else begin
            pv1 <= st == POWER && !pk_i[NB];
            pv2 <= pv1; pv3 <= pv2; pv4 <= pv3; pv5 <= pv4;
        end
    end
    always_ff @(posedge clk) begin
        pk1 <= pk_i[NB-1:0]; pk2 <= pk1; pk3 <= pk2; pk4 <= pk3; pk5 <= pk4;
        fre2  <= fre;
        fim2  <= fim;
        sq_r3 <= $unsigned((2*SP_W)'(fre2) * (2*SP_W)'(fre2));
        sq_i3 <= $unsigned((2*SP_W)'(fim2) * (2*SP_W)'(fim2));
        sq_r  <= sq_r3;
        sq_i  <= sq_i3;
        s4    <= AW'(sq_r) + AW'(sq_i) + (c_first ? AW'(0) : bin_q);
    end
    assign bin_ra = (st == POWER || st == FINISH) ? pk3 : bk;
    assign bin_we = pv5;
    assign bin_wa = pk5;
    assign bin_wd = s4;
endmodule
