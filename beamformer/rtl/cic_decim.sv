// CIC decimator for all NMIC channels: order BF_CIC_N, decimation BF_CIC_R, no multipliers.
//
// A CIC is N integrators at the input rate, keep every R-th value, then N combs (y = x - x_old)
// at the output rate. Together that is a moving sum of R inputs, done N times over: a cheap
// low-pass whose nulls land exactly on the frequencies that would fold onto DC when we
// decimate. Gain is R**N = 65536, so with +-1 inputs the output fits in BF_CIC_W = 18 bits.
// The integrators overflow all the time, and that is fine: two's complement wrap-around
// cancels in the combs as long as the registers are as wide as the final result (Hogenauer).
//
// Each stage gets its own clock: integrator s updates the clock after integrator s-1, then the
// combs one per clock. Every path is one 18-bit adder, and because each stage reads the value
// its predecessor just computed, the result is exactly the model's cumulative sums. Inputs
// come only once per 32 clocks, so the 8-clock ripple never overlaps the next sample.
module cic_decim import bf_pkg::*; (
    input  logic                         clk,
    input  logic                         rst_n,
    input  logic                         in_stb,
    input  logic [BF_NMIC-1:0]           in_bits,
    output logic                         out_stb,
    output logic signed [BF_CIC_W-1:0]   out [BF_NMIC]
);
    localparam int W = BF_CIC_W;
    localparam int N = BF_CIC_N;
    logic signed [W-1:0] integ [BF_NMIC][N];
    logic signed [W-1:0] comb  [BF_NMIC][N];      // each comb's previous input
    logic signed [W-1:0] cv    [BF_NMIC][N];      // each comb's output
    logic [$clog2(BF_CIC_R)-1:0] phase;
    logic [N-1:0] ist;                            // integrator stage s updates when ist[s]
    logic [N-1:0] dec;                            // ...and this one ends a group of R
    logic [N-1:0] cst;                            // comb stage s updates when cst[s]

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            phase <= '0; ist <= '0; dec <= '0; cst <= '0;
            out_stb <= 1'b0;
            for (int m = 0; m < BF_NMIC; m++) begin
                out[m] <= '0;
                for (int s = 0; s < N; s++) begin
                    integ[m][s] <= '0;
                    comb[m][s]  <= '0;
                    cv[m][s]    <= '0;
                end
            end
        end else begin
            ist <= {ist[N-2:0], in_stb};
            dec <= {dec[N-2:0], in_stb && &phase};
            cst <= {cst[N-2:0], ist[N-1] && dec[N-1]};
            out_stb <= cst[N-1];
            if (in_stb) phase <= phase + 1'b1;
            for (int m = 0; m < BF_NMIC; m++) begin
                // integrators: stage s adds stage s-1's value from the clock before, which is
                // already this sample's, so the result equals the model's cumulative sums
                if (in_stb) integ[m][0] <= integ[m][0] + (in_bits[m] ? W'(1) : -W'(1));
                for (int s = 1; s < N; s++)
                    if (ist[s-1]) integ[m][s] <= integ[m][s] + integ[m][s-1];
                // combs, one stage per clock after the last integrator, every R-th sample
                for (int s = 0; s < N; s++) begin
                    logic signed [W-1:0] cin;
                    cin = (s == 0) ? integ[m][N-1] : cv[m][s-1];
                    if (s == 0 ? (ist[N-1] && dec[N-1]) : cst[s-1]) begin
                        comb[m][s] <= cin;
                        cv[m][s]   <= cin - comb[m][s];
                    end
                end
                if (cst[N-1]) out[m] <= cv[m][N-1];
            end
        end
    end
endmodule
