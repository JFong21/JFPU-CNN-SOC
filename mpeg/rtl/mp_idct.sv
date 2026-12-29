// One 8-point pass of the inverse DCT: ffmpeg's "simple" integer IDCT (libavcodec/
// simple_idct_template.c, 8-bit), which mp_model.idct copies, one row or column a clock, three
// clocks of latency. Rows: s = W4*x0 + 2^10 + ...; the caller keeps bits [26:11] (ffmpeg's
// (int)sum >> 11 stored in an int16_t). Columns: s = W4*(x0 + 32) + ...; the caller keeps bits
// [31:20] ((int)sum >> 20 of the 32-bit sum). Full-width sums here, so those bit slices equal
// ffmpeg's wrapping 32-bit arithmetic for any input.
module mp_idct1d (
    input  logic               clk,
    input  logic               in_v,
    input  logic               in_col,      // 0 row pass, 1 column pass
    input  logic [2:0]         in_tag,      // which row / column (passed through)
    input  logic               in_dc,       // (row pass) the row is DC only (passed through)
    input  logic signed [16:0] x [8],
    output logic               out_v,
    output logic               out_col,
    output logic [2:0]         out_tag,
    output logic               out_dc,
    output logic signed [16:0] out_x0,      // x[0] passed through (the DC-only row's value)
    output logic signed [35:0] s [8]        // a0+b0, a1+b1, a2+b2, a3+b3, a3-b3, a2-b2, a1-b1, a0-b0
);
    localparam int W1 = 22725, W2 = 21407, W3 = 19266, W4 = 16383, W5 = 12873, W6 = 8867, W7 = 4520;

    // stage 1: the products
    logic               v1, col1, dc1;
    logic [2:0]         tag1;
    logic signed [16:0] x01;
    logic signed [35:0] e0, p2a, p2b, p4, p6a, p6b;
    logic signed [35:0] p1 [4], p3 [4], p5 [4], p7 [4];
    always_ff @(posedge clk) begin
        automatic logic signed [17:0] x0a = in_col ? 18'(x[0]) + 18'sd32 : 18'(x[0]);
        v1 <= in_v; col1 <= in_col; tag1 <= in_tag; dc1 <= in_dc; x01 <= x[0];
        e0  <= 36'(x0a) * W4 + (in_col ? 36'sd0 : 36'sd1024);
        p2a <= 36'(x[2]) * W2;  p2b <= 36'(x[2]) * W6;
        p4  <= 36'(x[4]) * W4;
        p6a <= 36'(x[6]) * W2;  p6b <= 36'(x[6]) * W6;
        p1[0] <= 36'(x[1]) * W1; p1[1] <= 36'(x[1]) * W3; p1[2] <= 36'(x[1]) * W5; p1[3] <= 36'(x[1]) * W7;
        p3[0] <= 36'(x[3]) * W3; p3[1] <= 36'(x[3]) * W7; p3[2] <= 36'(x[3]) * W1; p3[3] <= 36'(x[3]) * W5;
        p5[0] <= 36'(x[5]) * W5; p5[1] <= 36'(x[5]) * W1; p5[2] <= 36'(x[5]) * W7; p5[3] <= 36'(x[5]) * W3;
        p7[0] <= 36'(x[7]) * W7; p7[1] <= 36'(x[7]) * W5; p7[2] <= 36'(x[7]) * W3; p7[3] <= 36'(x[7]) * W1;
    end

    // stage 2: the even (a) and odd (b) halves
    logic               v2, col2, dc2;
    logic [2:0]         tag2;
    logic signed [16:0] x02;
    logic signed [35:0] a [4], b [4];
    always_ff @(posedge clk) begin
        v2 <= v1; col2 <= col1; tag2 <= tag1; dc2 <= dc1; x02 <= x01;
        a[0] <= e0 + p2a + p4 + p6b;
        a[1] <= e0 + p2b - p4 - p6a;
        a[2] <= e0 - p2b - p4 + p6a;
        a[3] <= e0 - p2a + p4 - p6b;
        b[0] <= p1[0] + p3[0] + p5[0] + p7[0];
        b[1] <= p1[1] - p3[1] - p5[1] - p7[1];
        b[2] <= p1[2] - p3[2] + p5[2] + p7[2];
        b[3] <= p1[3] - p3[3] + p5[3] - p7[3];
    end

    // stage 3: the outputs
    always_ff @(posedge clk) begin
        out_v <= v2; out_col <= col2; out_tag <= tag2; out_dc <= dc2; out_x0 <= x02;
        s[0] <= a[0] + b[0]; s[7] <= a[0] - b[0];
        s[1] <= a[1] + b[1]; s[6] <= a[1] - b[1];
        s[2] <= a[2] + b[2]; s[5] <= a[2] - b[2];
        s[3] <= a[3] + b[3]; s[4] <= a[3] - b[3];
    end
endmodule
