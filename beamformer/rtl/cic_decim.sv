// CIC decimator for all NMIC channels: order BF_CIC_N, decimation BF_CIC_R, no multipliers.
//
// A CIC is N integrators at the input rate, keep every R-th value, then N combs (y = x - x_old)
// at the output rate. Together that is a moving sum of R inputs, done N times over: a cheap
// low-pass whose nulls land exactly on the frequencies that would fold onto DC when we
// decimate. Gain is R**N = 65536, so with +-1 inputs the output fits in BF_CIC_W = 18 bits.
// The integrators overflow all the time, and that is fine: two's complement wrap-around
// cancels in the combs as long as the registers are as wide as the final result (Hogenauer).
//
// The integrator chain is combinational (4 adders deep), which matches the model's cumulative
// sums exactly. The combs run one clock later from the last integrator's register, so no path
// is more than 4 adders long (an 8-adder path through both chains is close to 10 ns).
module cic_decim import bf_pkg::*; (
    input  logic                         clk,
    input  logic                         rst_n,
    input  logic                         in_stb,
    input  logic [BF_NMIC-1:0]           in_bits,
    output logic                         out_stb,
    output logic signed [BF_CIC_W-1:0]   out [BF_NMIC]
);
    localparam int W = BF_CIC_W;
    logic signed [W-1:0] integ [BF_NMIC][BF_CIC_N];
    logic signed [W-1:0] comb  [BF_NMIC][BF_CIC_N];
    logic [$clog2(BF_CIC_R)-1:0] phase;
    logic                        comb_go;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            phase   <= '0;
            comb_go <= 1'b0;
            out_stb <= 1'b0;
            for (int m = 0; m < BF_NMIC; m++) begin
                out[m] <= '0;
                for (int s = 0; s < BF_CIC_N; s++) begin
                    integ[m][s] <= '0;
                    comb[m][s]  <= '0;
                end
            end
        end else begin
            out_stb <= 1'b0;
            comb_go <= in_stb && &phase;
            if (in_stb) begin
                phase <= phase + 1'b1;
                for (int m = 0; m < BF_NMIC; m++) begin
                    logic signed [W-1:0] acc;
                    acc = in_bits[m] ? W'(1) : -W'(1);
                    for (int s = 0; s < BF_CIC_N; s++) begin
                        acc = integ[m][s] + acc;
                        integ[m][s] <= acc;
                    end
                end
            end
            // in_stb comes once per 32 clocks, so integ doesn't change under the combs
            if (comb_go) begin
                for (int m = 0; m < BF_NMIC; m++) begin
                    logic signed [W-1:0] c;
                    c = integ[m][BF_CIC_N-1];
                    for (int s = 0; s < BF_CIC_N; s++) begin
                        comb[m][s] <= c;              // the stage's input, for next time
                        c = c - comb[m][s];
                    end
                    out[m] <= c;
                end
                out_stb <= 1'b1;
            end
        end
    end
endmodule
