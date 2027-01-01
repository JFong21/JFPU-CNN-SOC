// Decimate by 3 with a 96-tap low-pass (si_model.dec3): 24.4 kHz from the beamformer front end ->
// 8.14 kHz for the recognizer. Output k = sat((sum_t h[t] x[3k+2-t] + 2^14) >> 15), inputs before
// the first one counting as 0. One multiply-add a clock: 96 clocks an output, and inputs come
// every 2,048 clocks. Taps older than the first input since reset read as 0 (a count, not the
// history memory's contents, which a reset doesn't clear).
module si_dec3 import si_pkg::*; (
    input  logic               clk,
    input  logic               rst_n,
    input  logic               in_v,
    input  logic signed [15:0] in_x,
    output logic               out_v,
    output logic signed [15:0] out_y
);
`include "si_tables.svh"
    localparam int NT = SI_DEC_TAPS;
    logic signed [15:0] hist [128];
    initial for (int i = 0; i < 128; i++) hist[i] = '0;
    logic [6:0]  wp, newest, nin, nav;     // nin: inputs since reset (up to 127); nav: at this output
    logic [1:0]  ph;
    logic        run, a_v, m_v, last_a, last_m;
    logic [6:0]  ti;
    logic signed [15:0] a_x, a_h;
    logic signed [31:0] prod;
    logic signed [39:0] acc;
    always_ff @(posedge clk) begin
        if (in_v) hist[wp] <= in_x;
        a_x <= (ti < nav) ? hist[7'(newest - ti)] : 16'sd0;
        a_h <= si_dec_h(ti);
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wp <= '0; newest <= '0; nin <= '0; nav <= '0; ph <= '0; run <= 1'b0; ti <= '0; a_v <= 1'b0; m_v <= 1'b0;
            last_a <= 1'b0; last_m <= 1'b0; prod <= '0; acc <= '0; out_v <= 1'b0; out_y <= '0;
        end else begin
            out_v <= 1'b0;
            if (in_v) begin
                wp <= wp + 1'b1;
                if (nin != 7'd127) nin <= nin + 1'b1;
                ph <= (ph == 2'd2) ? 2'd0 : ph + 1'b1;
                if (ph == 2'd2) begin
                    run <= 1'b1; ti <= '0; newest <= wp;
                    nav <= (nin == 7'd127) ? nin : nin + 1'b1;
                end
            end
            if (run && !in_v) begin              // (the write of the newest input is done)
                ti <= ti + 1'b1;
                if (ti == 7'(NT - 1)) run <= 1'b0;
            end
            a_v <= run && !in_v;
            last_a <= run && !in_v && ti == 7'(NT - 1);
            m_v <= a_v; last_m <= last_a;
            prod <= a_x * a_h;
            if (m_v) begin
                automatic logic signed [39:0] s = acc + 40'(prod);
                if (last_m) begin
                    automatic logic signed [39:0] r = (s + 40'sd16384) >>> 15;
                    out_y <= (r > 40'sd32767) ? 16'sd32767 : (r < -40'sd32768) ? -16'sd32768 : 16'(r);
                    out_v <= 1'b1;
                    acc <= '0;
                end else acc <= s;
            end
        end
    end
endmodule
