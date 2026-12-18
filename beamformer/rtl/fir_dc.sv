// FIR decimator (low-pass, keep 1 of BF_FIR_DEC) and DC blocker for all NMIC channels,
// time-multiplexed through one multiplier.
//
// Why one multiplier is enough: a new output is needed only every BF_FIR_DEC CIC samples,
// i.e. every 4 x 512 = 2048 clocks, and it costs NMIC * BF_FIR_TAPS = 384 multiply-adds. So
// one DSP slice, busy 19% of the time, does the whole filter bank. Computing only the outputs we keep
// (instead of filtering at the full rate and throwing 3 of 4 away) is what makes that work.
//
// History RAM: NMIC channels x 64 slots of 18 bits, address {channel, slot}. CIC samples are
// written on port A while the filter reads port B. A pass takes ~390 clocks and CIC samples
// come every 512, so at most one arrives during a pass, and 64 slots > 48 taps + 1: a pass
// never reads a slot that is being overwritten.
//
// DC blocker after the FIR, per channel: y = x - x_prev + (1 - 2**-DC_SHIFT) * y_prev, a
// first-order high-pass near 500 Hz. Low frequencies have wavelengths far longer than the
// array, so they carry almost no direction information but plenty of rumble and DC offset.
// Its state keeps DC_FRAC extra fraction bits so the small feedback term isn't lost.
module fir_dc import bf_pkg::*; #(
    parameter COEF_INIT = "fir_coef.hex"
)(
    input  logic                         clk,
    input  logic                         rst_n,
    input  logic                         in_stb,
    input  logic signed [BF_CIC_W-1:0]   in [BF_NMIC],
    output logic                         out_v,
    output logic [$clog2(BF_NMIC)-1:0]   out_ch,      // channels come out 0..NMIC-1 in order
    output logic signed [15:0]           out_y
);
    localparam int CHW = $clog2(BF_NMIC);
    localparam int SW  = 6;                           // 64 slots per channel
    localparam int TW  = $clog2(BF_FIR_TAPS);
    localparam int AW  = 48;

    // ---- history RAM and coefficient ROM --------------------------------------------
    logic signed [BF_CIC_W-1:0] hist [2 ** (CHW + SW)];
    logic signed [15:0]         coef [2 ** TW];
    initial begin
        for (int i = 0; i < 2 ** (CHW + SW); i++) hist[i] = '0;
        for (int i = 0; i < 2 ** TW; i++)         coef[i] = '0;
        $readmemh(COEF_INIT, coef, 0, BF_FIR_TAPS - 1);
    end

    // ---- write side: 8 samples, one per clock, after each CIC strobe --------------------
    logic           wr_on;
    logic [CHW-1:0] wr_ch;
    logic [SW-1:0]  wptr, newest;
    logic [$clog2(BF_FIR_DEC)-1:0] dphase;
    logic           go;

    always_ff @(posedge clk) begin
        if (wr_on) hist[{wr_ch, wptr}] <= in[wr_ch];
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_on <= 1'b0; wr_ch <= '0; wptr <= '0; newest <= '0; dphase <= '0; go <= 1'b0;
        end else begin
            go <= 1'b0;
            if (in_stb) begin
                wr_on <= 1'b1;
                wr_ch <= '0;
            end else if (wr_on) begin
                wr_ch <= wr_ch + 1'b1;
                if (&wr_ch) begin
                    wr_on  <= 1'b0;
                    wptr   <= wptr + 1'b1;
                    dphase <= dphase + 1'b1;
                    if (&dphase) begin
                        newest <= wptr;
                        go     <= 1'b1;
                    end
                end
            end
        end
    end

    // ---- filter: issue NMIC x TAPS reads, 4-stage multiply-accumulate pipeline -----------
    logic           iss;
    logic [CHW-1:0] ich;
    logic [TW-1:0]  itap;
    logic [CHW+SW-1:0] raddr;
    logic signed [BF_CIC_W-1:0] x_q;
    logic signed [15:0]         h_q;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            iss <= 1'b0; ich <= '0; itap <= '0;
        end else if (go) begin
            iss <= 1'b1; ich <= '0; itap <= '0;
        end else if (iss) begin
            if (itap == TW'(BF_FIR_TAPS - 1)) begin
                itap <= '0;
                ich  <= ich + 1'b1;
                if (&ich) iss <= 1'b0;
            end else begin
                itap <= itap + 1'b1;
            end
        end
    end

    assign raddr = {ich, newest - SW'(itap)};
    always_ff @(posedge clk) begin
        x_q <= hist[raddr];
        h_q <= coef[itap];
    end

    // pipeline tags: [1] operands x_q/h_q ready, [2] product ready
    logic [2:1]     v, first, last;
    logic [CHW-1:0] ch [2:1];
    logic signed [BF_CIC_W+15:0] prod;
    logic signed [AW-1:0]        acc;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            v <= '0; first <= '0; last <= '0;
            for (int i = 1; i <= 2; i++) ch[i] <= '0;
        end else begin
            v     <= {v[1], iss};
            first <= {first[1], itap == '0};
            last  <= {last[1], itap == TW'(BF_FIR_TAPS - 1)};
            ch[1] <= ich; ch[2] <= ch[1];
        end
    end

    always_ff @(posedge clk) prod <= x_q * h_q;

    function automatic logic signed [15:0] sat16(input logic signed [AW-1:0] x);
        if (x > 32767)       return 16'sd32767;
        else if (x < -32768) return -16'sd32768;
        else                 return x[15:0];
    endfunction

    logic                  fir_v;
    logic [CHW-1:0]        fir_ch;
    logic signed [15:0]    fir_y;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            acc <= '0; fir_v <= 1'b0; fir_ch <= '0; fir_y <= '0;
        end else begin
            logic signed [AW-1:0] a;
            fir_v <= 1'b0;
            if (v[2]) begin
                a   = (first[2] ? '0 : acc) + AW'(prod);
                acc <= a;
                if (last[2]) begin
                    fir_v  <= 1'b1;
                    fir_ch <= ch[2];
                    fir_y  <= sat16((a + AW'(1 << (BF_FIR_SHIFT - 1))) >>> BF_FIR_SHIFT);
                end
            end
        end
    end

    // ---- DC blocker -----------------------------------------------------------------
    localparam int YW = 24;
    logic signed [15:0]   xprev [BF_NMIC];
    logic signed [YW-1:0] yq    [BF_NMIC];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            out_v <= 1'b0; out_ch <= '0; out_y <= '0;
            for (int i = 0; i < BF_NMIC; i++) begin
                xprev[i] <= '0;
                yq[i]    <= '0;
            end
        end else begin
            logic signed [YW-1:0] yn;
            out_v <= 1'b0;
            if (fir_v) begin
                yn = ((YW'(fir_y) - YW'(xprev[fir_ch])) <<< BF_DC_FRAC)
                   + yq[fir_ch] - (yq[fir_ch] >>> BF_DC_SHIFT);
                xprev[fir_ch] <= fir_y;
                yq[fir_ch]    <= yn;
                out_v  <= 1'b1;
                out_ch <= fir_ch;
                out_y  <= sat16(AW'(YW'(yn >>> BF_DC_FRAC)));
            end
        end
    end
endmodule
