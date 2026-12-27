// Audio out: 48.8 kHz samples -> linear interpolation x32 -> 2nd-order delta-sigma -> one pin.
// Bit exact with symodel.interp_ds.
//
// At each sample tick: prev <= cur, cur <= smp (the sample the engine finished last period).
// Every 64 clocks (ds_stb, 32 per sample) the interpolator steps a 1/32 of the way from prev
// to cur:  x_k = (32 prev + k (cur - prev)) >> 5, k = 1..32, so the output is a straight line
// through the samples instead of a staircase: the copies of the sound around 48.8, 97.7, ...
// kHz drop (sinc**2 instead of sinc), and the board's analog low-pass removes the rest.
// The modulator is the acoustic modem's (am_tx.sv): two integrators, 1-bit feedback +-DS_FS;
// its quantization noise rises 40 dB/decade, mostly above the audio band.
// aud = 1: release the pin (the board's pull-up makes it high), 0: pull it low.
module sy_out import sy_pkg::*; (
    input  logic               clk,
    input  logic               rst_n,
    input  logic               tick,
    input  logic               ds_stb,
    input  logic signed [15:0] smp,
    output logic               aud,
    output logic signed [15:0] x_dbg           // the interpolated value (tb)
);
    logic signed [15:0]       prev, cur;
    logic signed [21:0]       a;
    logic signed [SY_DS_W-1:0] i1, i2;
    wire  signed [16:0]       dlt = 17'(cur) - 17'(prev);
    wire  signed [21:0]       an  = a + 22'(dlt);
    wire  signed [16:0]       xk  = 17'(an >>> 5);
    wire  signed [SY_DS_W-1:0] fb = aud ? SY_DS_W'(SY_DS_FS) : -SY_DS_W'(SY_DS_FS);
    wire  signed [SY_DS_W-1:0] n1 = i1 + SY_DS_W'(xk) - fb;
    wire  signed [SY_DS_W-1:0] n2 = i2 + n1 - fb;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            prev <= '0; cur <= '0; a <= '0; i1 <= '0; i2 <= '0; aud <= 1'b1; x_dbg <= '0;
        end else begin
            if (tick) begin
                prev <= cur;
                cur  <= smp;
                a    <= 22'(cur) <<< 5;
            end else if (ds_stb) begin
                a     <= an;
                x_dbg <= 16'(xk);
                i1  <= n1;
                i2  <= n2;
                aud <= !n2[SY_DS_W-1];
            end
        end
    end
endmodule
