// Small building blocks of the ray tracer's pipelines. None has a reset: they only carry data,
// and a thread's valid bit (which is reset) says whether the data means anything. Without a
// reset Vivado can pack rt_dly into shift-register LUTs (SRL32) and rt_mul into a DSP48 with
// its input, multiplier and output registers.

// signed a * b, LAT clocks later (LAT >= 1; 3 = DSP48 AREG/BREG + MREG + PREG)
module rt_mul #(
    parameter int WA  = 18,
    parameter int WB  = 18,
    parameter int LAT = 3
)(
    input  logic                     clk,
    input  logic signed [WA-1:0]     a,
    input  logic signed [WB-1:0]     b,
    output logic signed [WA+WB-1:0]  p
);
    logic signed [WA-1:0]    ar;
    logic signed [WB-1:0]    br;
    logic signed [WA+WB-1:0] pipe [LAT];
    generate
        if (LAT == 1) begin : g1
            always_ff @(posedge clk) pipe[0] <= a * b;
        end else begin : gn
            always_ff @(posedge clk) begin
                ar      <= a;
                br      <= b;
                pipe[0] <= ar * br;
                for (int i = 1; i < LAT - 1; i++) pipe[i] <= pipe[i-1];
            end
        end
    endgenerate
    assign p = pipe[(LAT == 1) ? 0 : LAT - 2];
endmodule

// a W-bit value, N clocks later (N = 0: a wire)
module rt_dly #(
    parameter int W = 1,
    parameter int N = 1
)(
    input  logic         clk,
    input  logic [W-1:0] d,
    output logic [W-1:0] q
);
    generate
        if (N == 0) begin : g0
            assign q = d;
        end else begin : gn
            // Vivado: a flop on each end of the shift-register LUTs (an SRL's output is slow)
            (* srl_style = "reg_srl_reg" *) logic [W-1:0] sr [N];
            always_ff @(posedge clk) begin
                sr[0] <= d;
                for (int i = 1; i < N; i++) sr[i] <= sr[i-1];
            end
            assign q = sr[N-1];
        end
    endgenerate
endmodule

// floor(sqrt(x)) of an unsigned 2N-bit x, one result bit per clock: latency N.
// Stage i decides bit N-1-i: the root so far r, the remainder x - r^2 so far; the bit is 1 if
// (2r + 1) shifted to its place still fits in the remainder (the schoolbook method in base 2).
// (Each stage has its own registers in its generate block: one array written both by an
// always_comb for stage 0 and by always_ff for the rest is two drivers to some tools.)
module rt_isqrt #(
    parameter int N = 16
)(
    input  logic           clk,
    input  logic [2*N-1:0] x,
    output logic [N-1:0]   r
);
    localparam int WR = 2 * N + 2;
    generate
        for (genvar i = 0; i < N; i++) begin : g
            localparam int B = N - 1 - i;                 // the bit this stage decides
            logic [WR-1:0] rem_i, rem_q;
            logic [N-1:0]  root_i, root_q;
            if (i == 0) begin : g_in
                assign rem_i  = WR'(x);
                assign root_i = '0;
            end else begin : g_chain
                assign rem_i  = g[i-1].rem_q;
                assign root_i = g[i-1].root_q;
            end
            // trial = (2 * root + 1) << (2B), with root holding only bits above B
            wire [WR-1:0] trial = (WR'(root_i) << (B + 1)) + (WR'(1) << (2 * B));
            always_ff @(posedge clk) begin
                if (rem_i >= trial) begin
                    rem_q  <= rem_i - trial;
                    root_q <= root_i | (N'(1) << B);
                end else begin
                    rem_q  <= rem_i;
                    root_q <= root_i;
                end
            end
        end
    endgenerate
    assign r = g[N-1].root_q;
endmodule

// floor(num / den) for a quotient known to be below 2^Q (checked by the caller), one
// quotient bit per clock: latency Q. Restoring division: subtract den << b where it fits.
module rt_div #(
    parameter int WN = 40,
    parameter int WD = 18,
    parameter int Q  = 19
)(
    input  logic          clk,
    input  logic [WN-1:0] num,
    input  logic [WD-1:0] den,
    output logic [Q-1:0]  q
);
    localparam int WR = WN + 1;
    generate
        for (genvar i = 0; i < Q; i++) begin : g
            localparam int B = Q - 1 - i;
            logic [WR-1:0] rem_i, rem_q;
            logic [WD-1:0] dd_i, dd_q;
            logic [Q-1:0]  qq_i, qq_q;
            if (i == 0) begin : g_in
                assign rem_i = WR'(num);
                assign dd_i  = den;
                assign qq_i  = '0;
            end else begin : g_chain
                assign rem_i = g[i-1].rem_q;
                assign dd_i  = g[i-1].dd_q;
                assign qq_i  = g[i-1].qq_q;
            end
            wire [WR+Q-1:0] sub = (WR+Q)'(dd_i) << B;
            always_ff @(posedge clk) begin
                dd_q <= dd_i;
                if ((WR+Q)'(rem_i) >= sub) begin
                    rem_q <= rem_i - sub[WR-1:0];
                    qq_q  <= qq_i | (Q'(1) << B);
                end else begin
                    rem_q <= rem_i;
                    qq_q  <= qq_i;
                end
            end
        end
    endgenerate
    assign q = g[Q-1].qq_q;
endmodule
