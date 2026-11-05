// pe_array with its unpacked ports flattened, so cocotb can reach them
module pe_array_tb (
    input  logic          clk,
    input  logic          load,
    input  logic [255:0]  bias_flat,        // bias[j] = bits 32j +: 32
    input  logic [63:0]   act,
    input  logic [63:0]   wt,
    output logic [2047:0] acc_flat          // acc[i][j] = bits 32*(8i+j) +: 32
);
    logic signed [31:0] bias [8];
    logic signed [31:0] acc  [8][8];
    for (genvar j = 0; j < 8; j++) begin : g_b
        assign bias[j] = bias_flat[32*j +: 32];
    end
    for (genvar i = 0; i < 8; i++) begin : g_i
        for (genvar j = 0; j < 8; j++) begin : g_j
            assign acc_flat[32*(8*i+j) +: 32] = acc[i][j];
        end
    end
    pe_array #(.N(8)) dut (.clk, .load, .bias, .act, .wt, .acc);
endmodule
