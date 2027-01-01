// Magnitude of an 8-bit unsigned I/Q sample (ab_model.magnitude): I = 2x - 255, Q = 2y - 255,
// m = floor(sqrt(I^2 + Q^2)), 0..360. A sample marked zero (a filled gap) gives m = 0.
// A pipeline of 11 stages (squares, sum, nine square-root steps), all moving together while the
// output is free: a sample a clock.
module ab_mag (
    input  logic       clk,
    input  logic       rst_n,
    input  logic       in_valid,
    output logic       in_ready,
    input  logic [7:0] in_i,
    input  logic [7:0] in_q,
    input  logic       in_zero,
    output logic       out_valid,
    input  logic       out_ready,
    output logic [8:0] out_m
);
    localparam int NS = 9;
    logic              ce;
    logic [NS+1:0]     v;                 // stage valids: 0 squares, 1 sum, 2.. root steps
    logic [16:0]       sq_i, sq_q;
    logic [16:0]       rem [NS+1];
    logic [17:0]       res [NS+1];
    logic signed [8:0] si, sq;
    assign ce       = !out_valid || out_ready;
    assign in_ready = ce;
    assign si       = $signed({in_i, 1'b1}) - 9'sd256;     // 2x - 255
    assign sq       = $signed({in_q, 1'b1}) - 9'sd256;
    assign out_valid = v[NS+1];
    assign out_m     = res[NS][8:0];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) v <= '0;
        else if (ce) v <= {v[NS:0], in_valid};
    end
    always_ff @(posedge clk) if (ce) begin
        sq_i <= in_zero ? 17'd0 : 17'(si * si);
        sq_q <= in_zero ? 17'd0 : 17'(sq * sq);
        rem[0]  <= sq_i + sq_q;
        res[0]  <= '0;
        // step s, bit = 4^(8 - s): rem >= res + bit -> rem -= res + bit, res = res/2 + bit; else res /= 2
        for (int s = 0; s < NS; s++) begin
            automatic logic [17:0] bit_s = 18'(1) << (2 * (NS - 1 - s));
            automatic logic [17:0] rb = res[s] + bit_s;
            if ({1'b0, rem[s]} >= rb) begin
                rem[s+1] <= 17'({1'b0, rem[s]} - rb);
                res[s+1] <= (res[s] >> 1) + bit_s;
            end else begin
                rem[s+1] <= rem[s];
                res[s+1] <= res[s] >> 1;
            end
        end
    end
endmodule
