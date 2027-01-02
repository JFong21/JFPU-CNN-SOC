// x3 interpolator, 16,276 Hz -> 48.8 kHz: each new sample enters a 16-sample history and three outputs
// are computed, y[p] = sat16(round(sum_m H[3m + p] x[n - m] >> 15)), p = 0, 1, 2 (48 taps, a Blackman
// windowed sinc to 7.2 kHz, gain 3). Bit exact with tts_model.Up3. One multiply-add a clock, 48 clocks.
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
    logic signed [39:0] acc;
    wire signed [39:0]  a  = (m == 4'd0 ? 40'sd0 : acc) + 40'(TT_UPH[6'(3 * m) + 6'(p)] * hist[m]);
    wire signed [39:0]  rv = (a + 40'sd16384) >>> 15;
    wire signed [15:0]  sv = (rv > 40'sd32767) ? 16'sd32767 : (rv < -40'sd32768) ? -16'sd32768 : 16'(rv);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int i = 0; i < TT_UP_TAPS; i++) hist[i] <= '0;
            p <= '0; m <= '0; run <= 1'b0; acc <= '0; y0 <= '0; y1 <= '0; y2 <= '0;
        end else if (push) begin
            hist[0] <= x;
            for (int i = 1; i < TT_UP_TAPS; i++) hist[i] <= hist[i - 1];
            run <= 1'b1;
            p   <= '0;
            m   <= '0;
        end else if (run) begin
            acc <= a;
            m   <= m + 4'd1;
            if (m == 4'(TT_UP_TAPS - 1)) begin
                case (p)
                    2'd0:    y0 <= sv;
                    2'd1:    y1 <= sv;
                    default: y2 <= sv;
                endcase
                p <= p + 2'd1;
                if (p == 2'd2) run <= 1'b0;
            end
        end
    end
endmodule
