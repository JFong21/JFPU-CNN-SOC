// Asynchronous sample-rate converter (fm_model.Asrc): audio written at the stream's pace (the PC's
// clock, 32 kHz nominal) comes out at the board's jack rate (tick: 48.828 kHz from the 50 MHz clock).
//
//   buffer 2048 samples, w = samples written, n + mu = the read position (mu: 32-bit fraction)
//   at a tick: f = w - 1 - n (the fill, taken before a write in the same clock)
//     not running: start once f >= 1024 (n = w - 1 - 1024, mu = 0) and 1056 samples were written since
//       reset (the buffer RAM isn't cleared: the 32 taps must all read samples written); output 0
//     f < 32 or f > 1984: stop (an underrun or overrun, counted); output 0
//     else: y = sat16((sum_k x[n - k] c_k + 2^15) >>> 16), k = 0..31,
//           c_k = h0 + ((h1 - h0) fr) >>> 10, h0 = H[64k + ph], h1 = H[64k + ph + 1], ph = mu[31:26], fr = mu[25:16]
//           the loop: fq = (f << 8) - mu[31:24];  faa += fq - (faa >> 15);  e = (faa >> 15) - 1024 x 256
//                     integ = clamp(integ + e, +-2^33);  step = STEP0 + (e << 8) + (integ >>> 11)
//                     n += (mu + step) >> 32;  mu = (mu + step) mod 2^32
// A tick takes about 40 clocks (ticks are 1024 apart).
module fm_asrc (
    input  logic               clk,
    input  logic               rst_n,
    input  logic               wv,
    input  logic signed [15:0] wd,
    input  logic               tick,
    output logic               ov,
    output logic signed [15:0] y,
    output logic               run,
    output logic [15:0]        fill,
    output logic signed [34:0] step_o,   // step - STEP0
    output logic [15:0]        n_resync,
    output logic [15:0]        n_under
);
`include "fm_tables.svh"
    localparam int AW = $clog2(FM_AS_N);
    logic signed [15:0] bufm [FM_AS_N];
    logic [15:0]        w, n;
    logic               primed;              // TARGET + 32 samples written since reset: every tap reads a real one
    logic [31:0]        mu;
    logic [39:0]        faa;
    logic signed [35:0] integ;
    always_ff @(posedge clk) if (wv) bufm[w[AW-1:0]] <= wd;

    typedef enum logic [2:0] {IDLE, TAPS, DRAIN, LOOP, STEP} st_t;
    logic signed [25:0] e_q;                     // the fill error, from LOOP to STEP
    st_t                st;
    logic signed [16:0] f;               // the fill at the tick
    logic [5:0]         k;
    logic               p1, p2, p3, p4, l1, l2, l3, l4;
    logic [AW-1:0]      ra;
    logic [11:0]        ha;
    logic signed [15:0] xd, x2, x3;
    logic signed [17:0] h0, h1;
    logic signed [28:0] dfr;
    logic signed [18:0] cf;
    logic signed [39:0] acc;
    wire  [5:0]         ph = mu[31:26];
    wire  [9:0]         fr = mu[25:16];
    always_ff @(posedge clk) begin
        xd <= bufm[ra];
        h0 <= fm_asrc_h(ha);
        h1 <= fm_asrc_h(ha + 12'd1);
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            w <= '0; primed <= 1'b0; n <= '0; mu <= '0; faa <= '0; integ <= '0; st <= IDLE; f <= '0; k <= '0; ra <= '0; ha <= '0;
            p1 <= 1'b0; p2 <= 1'b0; p3 <= 1'b0; p4 <= 1'b0; l1 <= 1'b0; l2 <= 1'b0; l3 <= 1'b0; l4 <= 1'b0;
            x2 <= '0; x3 <= '0; dfr <= '0; cf <= '0; acc <= '0; ov <= 1'b0; y <= '0; run <= 1'b0;
            step_o <= '0; n_resync <= '0; n_under <= '0; fill <= '0; e_q <= '0;
        end else begin
            ov <= 1'b0;
            if (wv) w <= w + 1'b1;
            if (wv && w >= 16'(FM_AS_TARGET + 31)) primed <= 1'b1;
            fill <= w - 1'b1 - n;
            case (st)
                IDLE: if (tick) begin
                    automatic logic signed [16:0] fi = $signed({1'b0, 16'(w - 1'b1 - n)});
                    if (fi >= 17'sd32768) fi = fi - 17'sd65536;
                    f <= fi;
                    if (!run) begin
                        if (fi >= 17'(FM_AS_TARGET) && primed) begin
                            run <= 1'b1; n <= w - 1'b1 - 16'(FM_AS_TARGET); mu <= '0;
                            faa <= 40'(FM_AS_TARGET) << (8 + FM_AS_FA_SH); n_resync <= n_resync + 1'b1;
                        end
                        y <= '0; ov <= 1'b1;
                    end else if (fi < 17'(FM_AS_LOW) || fi > 17'(FM_AS_HIGH)) begin
                        run <= 1'b0; n_under <= n_under + 1'b1; y <= '0; ov <= 1'b1;
                    end else begin
                        st <= TAPS; k <= '0; ra <= n[AW-1:0]; ha <= {6'd0, ph};
                    end
                end
                TAPS: begin
                    k  <= k + 1'b1;
                    ra <= ra - 1'b1;
                    ha <= ha + 12'd64;
                    if (k == 6'd31) st <= DRAIN;
                end
                DRAIN: if (!p1 && !p2 && !p3 && !p4 && !l4) st <= LOOP;
                LOOP: begin                              // the fill average and the integral ...
                    automatic logic signed [25:0] fq = (26'(f) <<< 8) - $signed({18'd0, mu[31:24]});
                    automatic logic [39:0]        fa = faa + 40'(fq) - (faa >> FM_AS_FA_SH);
                    automatic logic signed [25:0] e = $signed(26'(fa >> FM_AS_FA_SH)) - 26'(FM_AS_TARGET << 8);
                    automatic logic signed [35:0] ig = integ + 36'(e);
                    ig = (ig > 36'(FM_AS_I_MAX)) ? 36'(FM_AS_I_MAX) : (ig < -36'(FM_AS_I_MAX)) ? -36'(FM_AS_I_MAX) : ig;
                    faa <= fa; integ <= ig; e_q <= e;
                    st <= STEP;
                end
                STEP: begin                              // ... then the step and the next read position
                    automatic logic signed [35:0] sp = 36'(FM_AS_STEP0) + (36'(e_q) <<< FM_AS_KP) + (integ >>> FM_AS_KI);
                    automatic logic [33:0]        t  = 34'(mu) + 34'(sp);
                    step_o <= 35'(sp - 36'(FM_AS_STEP0));
                    n  <= n + 16'(t[33:32]);
                    mu <= t[31:0];
                    y  <= ((acc + 40'sd32768) >>> 16) > 40'sd32767 ? 16'sd32767 :
                          ((acc + 40'sd32768) >>> 16) < -40'sd32768 ? -16'sd32768 : 16'((acc + 40'sd32768) >>> 16);
                    ov <= 1'b1;
                    st <= IDLE;
                end
                default: st <= IDLE;
            endcase
            // the tap pipeline: 1 data and taps registered, 2 interpolation product, 3 the tap, 4 multiply-add
            p1 <= st == TAPS; l1 <= st == TAPS && k == 6'd31;
            p2 <= p1; l2 <= l1; p3 <= p2; l3 <= l2; p4 <= p3; l4 <= l3;
            if (p1) begin dfr <= (29'(h1) - 29'(h0)) * $signed({19'd0, fr}); x2 <= xd; end
            if (p2) begin cf <= 19'(h0_d + 19'(dfr >>> 10)); x3 <= x2; end
            if (p3) acc <= (p4 ? acc : 40'sd0) + 40'(cf) * 40'(x3);
        end
    end
    // h0 a stage later (beside dfr)
    logic signed [17:0] h0_d;
    always_ff @(posedge clk) h0_d <= h0;
endmodule
