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
    wire  signed [SY_DS_W-1:0] fb = aud ? SY_DS_W'(SY_DS_FS) : -SY_DS_W'(SY_DS_FS);

    // Pipelined ahead of the step (review 2026-12-27): a, cur, prev, i2 and aud change only at
    // tick or ds_stb, and the next ds_stb is 32 clocks away, so these registers hold the next
    // step's values long before it. The step itself is then two adds: n1 = i1 + xf,
    // n2 = i2f + n1 (before: interpolator + four adds, ~8 ns, in the 1-bit feedback loop).
    // Needs at least 3 clocks from any tick or ds_stb to the next ds_stb.
    logic signed [21:0]        an;            // a + dlt
    logic signed [SY_DS_W-1:0] xf;            // x_k - fb
    logic signed [SY_DS_W-1:0] i2f;           // i2 - fb
    wire  signed [16:0]        xk = 17'(an >>> 5);
    wire  signed [SY_DS_W-1:0] n1 = i1 + xf;
    wire  signed [SY_DS_W-1:0] n2 = i2f + n1;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            prev <= '0; cur <= '0; a <= '0; i1 <= '0; i2 <= '0; aud <= 1'b1; x_dbg <= '0;
            an <= '0; xf <= '0; i2f <= '0;
        end else begin
            an  <= a + 22'(dlt);
            xf  <= SY_DS_W'(xk) - fb;
            i2f <= i2 - fb;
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
