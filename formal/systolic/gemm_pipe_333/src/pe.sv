// One processing element of the output-stationary array (spec 6.4).
//   prod <= a * b              int8 x int8 -> int16
//   acc  <= load ? bias : acc + prod
// a passes right and b passes down, one register each. The product register adds
// one cycle of latency uniformly, which keeps the DSP48E1 multiply-accumulate
// off a single combinational path.
module pe (
    input  logic               clk,
    input  logic               load,
    input  logic signed [31:0] bias,
    input  logic signed [7:0]  a_in,
    input  logic signed [7:0]  b_in,
    output logic signed [7:0]  a_out,
    output logic signed [7:0]  b_out,
    output logic signed [31:0] acc
);
    logic signed [15:0] prod;
    always_ff @(posedge clk) begin
        a_out <= a_in;
        b_out <= b_in;
        prod  <= a_in * b_in;
        acc   <= load ? bias : acc + 32'(prod);
    end
endmodule
