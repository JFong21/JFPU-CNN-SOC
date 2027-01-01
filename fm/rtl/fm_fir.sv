// Decimating FIR filter, one or two channels, one multiplier per channel (fm_model.fir):
//
//     y[m] = sat18((sum_j h[j] x[mD + D-1 - j] + 2^(SH-1)) >>> SH),   x before the first input = 0
//
// Every input is written to a circular buffer ({x1, x0} in one word); on every D-th input the taps run
// from the newest sample backwards, one a clock, while later inputs keep arriving (the buffer holds
// N + D, so they never overwrite a sample still in use). Taps older than the number of inputs seen
// since reset read as zero, so a reset mid-stream restarts exactly like the model.
//
// Pipeline of one tap (clock 0 = address issued): 1 data + coefficient registered, 2 product
// registered, 3 accumulated. An output is ready N + 4 clocks after its last input; the next output
// trigger must come later (asserted): fm_core keeps inputs at least 20 clocks apart.
//
// A sideband (sb_i) is taken with the input that triggers an output and comes out with it (the
// blend value rides with the stereo samples, so the model can say which one applies).
module fm_fir #(
    parameter int ID  = 0,               // fm_coef's filter: 0 HB1 1 HB2 2 CH 3 ST4 4 ST2 5 R8 6 R2
    parameter int N   = 11,              // taps
    parameter int D   = 2,               // decimation
    parameter int SH  = 17,
    parameter int SBW = 1
)(
    input  logic                clk,
    input  logic                rst_n,
    input  logic                iv,
    input  logic signed [17:0]  x0,
    input  logic signed [17:0]  x1,
    input  logic [SBW-1:0]      sb_i,
    output logic                ov,
    output logic signed [17:0]  y0,
    output logic signed [17:0]  y1,
    output logic [SBW-1:0]      sb_o,
    output logic                busy
);
`include "fm_tables.svh"
    localparam int BW = $clog2(N + D);
    localparam int DW = $clog2(D) > 0 ? $clog2(D) : 1;
    localparam int NW = $clog2(N + 1);
    localparam int TW = $clog2(N) > 0 ? $clog2(N) : 1;

    logic [35:0]   buf_m [2**BW];
    logic [BW-1:0] wp;                   // the next write address
    logic [DW-1:0] dc;
    logic [NW-1:0] seen;                 // inputs since reset, up to N
    always_ff @(posedge clk) if (iv) buf_m[wp] <= {x1, x0};

    // the tap sequencer
    logic          run;
    logic [TW-1:0] j;                    // the tap being addressed
    logic [BW-1:0] ra;
    logic          p1, p2, p3;           // a tap in pipeline stage 1, 2, 3
    logic          l1, l2, l3;           // ... and it is the last
    logic          z1;                   // stage 1's tap is older than the inputs seen (reads 0)
    logic [35:0]   rd;
    logic signed [17:0] cf;
    logic signed [35:0] m0, m1;
    logic signed [47:0] a0, a1;
    logic [NW-1:0] seen_at;              // seen when this output started

    always_ff @(posedge clk) begin
        rd <= buf_m[ra];
        cf <= fm_coef({3'(ID), 7'(j)});
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wp <= '0; dc <= '0; seen <= '0; run <= 1'b0; j <= '0; ra <= '0;
            p1 <= 1'b0; p2 <= 1'b0; p3 <= 1'b0; l1 <= 1'b0; l2 <= 1'b0; l3 <= 1'b0; z1 <= 1'b0;
            m0 <= '0; m1 <= '0; a0 <= '0; a1 <= '0; ov <= 1'b0; y0 <= '0; y1 <= '0; sb_o <= '0; seen_at <= '0;
        end else begin
            ov <= 1'b0;
            if (iv) begin
                wp <= wp + 1'b1;
                if (seen != NW'(N)) seen <= seen + 1'b1;
                dc <= (dc == DW'(D - 1)) ? '0 : dc + 1'b1;
                if (dc == DW'(D - 1)) begin
                    run <= 1'b1; j <= '0; ra <= wp; sb_o <= sb_i;
                    seen_at <= (seen != NW'(N)) ? seen + 1'b1 : seen;
                end
            end
            if (run) begin
                j  <= j + 1'b1;
                ra <= ra - 1'b1;
                if (j == TW'(N - 1)) run <= 1'b0;
            end
            p1 <= run; l1 <= run && j == TW'(N - 1); z1 <= 32'(j) >= 32'(seen_at);
            p2 <= p1; l2 <= l1;
            p3 <= p2; l3 <= l2;
            if (p1) begin
                m0 <= z1 ? 36'sd0 : $signed(rd[17:0]) * cf;
                m1 <= z1 ? 36'sd0 : $signed(rd[35:18]) * cf;
            end
            if (p2) begin
                a0 <= (p3 ? a0 : '0) + 48'(m0);
                a1 <= (p3 ? a1 : '0) + 48'(m1);
            end
            if (l3) begin
                ov <= 1'b1;
                y0 <= sat18((a0 + (48'sd1 <<< (SH - 1))) >>> SH);
                y1 <= sat18((a1 + (48'sd1 <<< (SH - 1))) >>> SH);
            end
        end
    end
    assign busy = run || p1 || p2 || p3;

    function automatic logic signed [17:0] sat18(input logic signed [47:0] v);
        if (v > 48'sd131071)  return 18'sd131071;
        if (v < -48'sd131072) return -18'sd131072;
        return 18'(v);
    endfunction

`ifndef SYNTHESIS
    always_ff @(posedge clk) if (rst_n && iv && dc == DW'(D - 1) && busy)
        $error("fm_fir %0d: an output started before the last one finished", ID);
`endif
endmodule
