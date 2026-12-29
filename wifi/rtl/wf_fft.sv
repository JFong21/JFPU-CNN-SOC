// 64-point FFT, radix-2 decimation in frequency, as a streaming pipeline ("single-path delay
// feedback", R2SDF): one sample in and one out every clock, always running.
//
// A window is 64 samples on 64 clocks in a row, starting when in_cnt is 0 (the stages' block
// counters run all the time, so windows must be aligned to them). Its 64 results come out
// LAT clocks later on 64 clocks in a row, in bit-reversed order: out_pos = j holds bin
// bitrev(j). Samples that aren't part of a window can be anything; they never mix into a
// window's results (each stage works on aligned blocks).
//
// Stage s (0..5, D = 32 >> s) pairs sample i of a 2D block with sample i + D: the first D go
// into a D-deep delay line; for the next D the stage outputs a + b and stores a - b, which come
// out (times the twiddle W[s][i], rounded >> 14) while the next block's first half goes in.
// Widths grow one bit a stage (13 in, 19 out); wf_model.fft64 is the same arithmetic.
module wf_fft import wf_pkg::*; #(
    localparam int P   = 3,                   // output registers of a stage
    localparam int LAT = 63 + 6 * P
)(
    input  logic               clk,
    input  logic               rst_n,
    output logic [5:0]         in_cnt,        // a window starts on a clock where this is 0
    input  logic               in_valid,      // (only delayed to out_valid)
    input  logic signed [12:0] in_r,
    input  logic signed [12:0] in_i,
    output logic               out_valid,
    output logic [5:0]         out_pos,
    output logic signed [18:0] out_r,
    output logic signed [18:0] out_i
);
    function automatic int ofs(input int s);   // clocks from the FFT input to stage s's input
        int o = 0;
        for (int t = 0; t < s; t++) o += (32 >> t) + P;
        return o;
    endfunction

    logic signed [18:0] sr [7];               // stage s input (stage 6 = the output)
    logic signed [18:0] si [7];
    assign sr[0] = 19'(in_r);
    assign si[0] = 19'(in_i);

    logic [5:0] cnt0;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) cnt0 <= '0;
        else        cnt0 <= cnt0 + 1'b1;
    assign in_cnt = cnt0;

    for (genvar s = 0; s < 6; s++) begin : g_st
        localparam int D  = 32 >> s;
        localparam int WI = 13 + s;
        localparam int WO = 14 + s;
        logic [5:0] j;                         // this stage's index of the sample at its input
        assign j = cnt0 - 6'(ofs(s));
        logic h;
        logic [4:0] i;
        assign h = j[5 - s];
        assign i = 5'(j & 6'(D - 1));

        logic signed [WI-1:0] x_r, x_i;
        assign x_r = WI'(sr[s]);
        assign x_i = WI'(si[s]);

        // the delay line
        logic signed [WO-1:0] dl_r [D];
        logic signed [WO-1:0] dl_i [D];
        logic signed [WO-1:0] fo_r, fo_i, push_r, push_i, pre_r, pre_i;
        assign fo_r = dl_r[D-1];
        assign fo_i = dl_i[D-1];
        always_comb begin
            if (!h) begin
                push_r = WO'(x_r);  push_i = WO'(x_i);
                pre_r  = fo_r;      pre_i  = fo_i;            // a - b of the last block: twiddle it
            end else begin
                push_r = WO'(fo_r) - WO'(x_r);  push_i = WO'(fo_i) - WO'(x_i);
                pre_r  = WO'(fo_r) + WO'(x_r);  pre_i  = WO'(fo_i) + WO'(x_i);
            end
        end
        always_ff @(posedge clk) begin
            dl_r[0] <= push_r;
            dl_i[0] <= push_i;
            for (int k = 1; k < D; k++) begin dl_r[k] <= dl_r[k-1]; dl_i[k] <= dl_i[k-1]; end
        end

        // output: twiddle the differences, pass the sums (both P clocks)
        logic signed [15:0] wr, wi;
        if (s < 5) begin : g_tw
            logic signed [15:0] tr [D];
            logic signed [15:0] ti [D];
            for (genvar k = 0; k < D; k++) begin : g_k
                case (s)
                    0: begin assign tr[k] = TWR0[k]; assign ti[k] = TWI0[k]; end
                    1: begin assign tr[k] = TWR1[k]; assign ti[k] = TWI1[k]; end
                    2: begin assign tr[k] = TWR2[k]; assign ti[k] = TWI2[k]; end
                    3: begin assign tr[k] = TWR3[k]; assign ti[k] = TWI3[k]; end
                    default: begin assign tr[k] = TWR4[k]; assign ti[k] = TWI4[k]; end
                endcase
            end
            assign wr = h ? 16'sd16384 : tr[i];
            assign wi = h ? 16'sd0     : ti[i];
        end else begin : g_one
            assign wr = 16'sd16384;
            assign wi = 16'sd0;
        end
        logic signed [WO-1:0] p1_r, p1_i;
        logic signed [15:0]   p1_wr, p1_wi;
        logic signed [WO+15:0] m_rr, m_ii, m_ri, m_ir;
        logic signed [WO-1:0] p3_r, p3_i;
        always_ff @(posedge clk) begin
            p1_r <= pre_r; p1_i <= pre_i; p1_wr <= wr; p1_wi <= wi;
            m_rr <= p1_r * p1_wr; m_ii <= p1_i * p1_wi; m_ri <= p1_r * p1_wi; m_ir <= p1_i * p1_wr;
            p3_r <= WO'(((WO+17)'(m_rr) - (WO+17)'(m_ii) + (WO+17)'(8192)) >>> 14);
            p3_i <= WO'(((WO+17)'(m_ri) + (WO+17)'(m_ir) + (WO+17)'(8192)) >>> 14);
        end
        assign sr[s+1] = 19'(p3_r);
        assign si[s+1] = 19'(p3_i);
    end

    // the valid tag, LAT clocks late
    logic [LAT-1:0] vd;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) vd <= '0;
        else        vd <= {vd[LAT-2:0], in_valid};
    assign out_valid = vd[LAT-1];
    assign out_pos   = cnt0 - 6'(LAT);
    assign out_r     = sr[6];
    assign out_i     = si[6];
endmodule
