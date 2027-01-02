// x3 interpolator, 16,276 Hz -> 48.8 kHz: each new sample enters a 16-sample history and three outputs
// are computed, y[p] = sat16(round(sum_m H[3m + p] x[n - m] >> 15)), p = 0, 1, 2 (48 taps, a Blackman
// windowed sinc to 7.2 kHz, gain 3). Bit exact with tts_model.Up3. One multiply-add a clock, 48 clocks,
// pipelined: tap and sample registered, product registered (the DSP's own registers), accumulate, then
// round and saturate (before: one ~18 ns nextpnr path from the tap index through the multiply, the add
// and the saturation). The outputs are ready ~150 clocks after the push, long before their ticks.
module tt_up (
    input  logic               clk,
    input  logic               rst_n,
    input  logic               push,
    input  logic signed [15:0] x,
    output logic signed [15:0] y0,
    output logic signed [15:0] y1,
    output logic signed [15:0] y2
);
    `include "tt_cfg.svh"
    logic signed [15:0] hist [TT_UP_TAPS];
    logic [1:0]         p;
    logic [3:0]         m;
    logic               run;
    // stage 1: tap and sample
    logic               v1, f1, l1;
    logic [1:0]         p1;
    logic signed [17:0] h1;
    logic signed [15:0] x1;
    // stage 2: product
    logic               v2, f2, l2;
    logic [1:0]         p2;
    logic signed [33:0] pr2;
    // stage 3: sum; stage 4: the output
    logic               v3;
    logic [1:0]         p3;
    logic signed [39:0] acc;
    wire signed [39:0]  rv = (acc + 40'sd16384) >>> 15;
    wire signed [15:0]  sv = (rv > 40'sd32767) ? 16'sd32767 : (rv < -40'sd32768) ? -16'sd32768 : 16'(rv);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int i = 0; i < TT_UP_TAPS; i++) hist[i] <= '0;
            p <= '0; m <= '0; run <= 1'b0;
        end else if (push) begin
            hist[0] <= x;
            for (int i = 1; i < TT_UP_TAPS; i++) hist[i] <= hist[i - 1];
            run <= 1'b1;
            p   <= '0;
            m   <= '0;
        end else if (run) begin
            m <= m + 4'd1;
            if (m == 4'(TT_UP_TAPS - 1)) begin
                p <= p + 2'd1;
                if (p == 2'd2) run <= 1'b0;
            end
        end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            v1 <= 1'b0; f1 <= 1'b0; l1 <= 1'b0; p1 <= '0; h1 <= '0; x1 <= '0;
            v2 <= 1'b0; f2 <= 1'b0; l2 <= 1'b0; p2 <= '0; pr2 <= '0;
            v3 <= 1'b0; p3 <= '0; acc <= '0; y0 <= '0; y1 <= '0; y2 <= '0;
        end else begin
            v1 <= run && !push;
            f1 <= m == 4'd0;
            l1 <= m == 4'(TT_UP_TAPS - 1);
            p1 <= p;
            h1 <= TT_UPH[6'(3 * m) + 6'(p)];
            x1 <= hist[m];
            v2 <= v1; f2 <= f1; l2 <= l1; p2 <= p1;
            pr2 <= h1 * x1;
            v3 <= v2 && l2;
            p3 <= p2;
            if (v2) acc <= (f2 ? 40'sd0 : acc) + 40'(pr2);
            if (v3) begin
                case (p3)
                    2'd0:    y0 <= sv;
                    2'd1:    y1 <= sv;
                    default: y2 <= sv;
                endcase
            end
        end
    end
endmodule
