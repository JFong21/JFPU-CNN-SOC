// 512-point radix-2 FFT, decimation in time, complex input, in place in one block RAM.
//
// The spectrogram's sp_fft (spectro/rtl) with two changes: the input is complex and is written
// by index through a load port (so the same FFT can run the inverse transform as a forward
// transform of conj(Y)), and the words are DN_W = 28 bits wide.
//
//   LOAD  while idle: ld_we writes (ld_re, ld_im) for sample ld_idx to address bitrev(ld_idx).
//         All N samples must be written before go.
//   RUN   go starts LOG2N stages of N/2 butterflies (pairs ia, ia + 2**s):
//             t = b * W^k (each component rounded once, Q16 twiddles),  a' = a + t,  b' = a - t
//         one butterfly every 2 clocks (one read and one write port), the pipeline drained
//         between stages. 9 * (512 + 8) = 4,680 clocks.
//   DONE  one-clock pulse; X[k] is then at address k (rd_addr, data one clock later) until the
//         next load.
// No scaling between stages: the caller keeps the input small enough for the 9 bits of growth
// (model/dnmodel.py checks every word of every stage).
module dn_fft import dn_pkg::*; #(
    parameter TW_INIT = "dn_tw.hex"
)(
    input  logic                    clk,
    input  logic                    rst_n,
    input  logic                    ld_we,
    input  logic [DN_LOG2N-1:0]     ld_idx,
    input  logic signed [DN_W-1:0]  ld_re,
    input  logic signed [DN_W-1:0]  ld_im,
    input  logic                    go,
    output logic                    busy,
    output logic                    done,
    input  logic [DN_LOG2N-1:0]     rd_addr,
    output logic signed [DN_W-1:0]  rd_re,
    output logic signed [DN_W-1:0]  rd_im
);
    localparam int LN    = DN_LOG2N;
    localparam int W     = DN_W;
    localparam int TW    = DN_TW_W;
    localparam int DRAIN = 8;

    function automatic logic [LN-1:0] bitrev(input logic [LN-1:0] x);
        for (int i = 0; i < LN; i++) bitrev[i] = x[LN-1-i];
    endfunction

    logic           we;
    logic [LN-1:0]  wa, ra;
    logic [2*W-1:0] wd, rq;
    dn_ram #(.AW(LN), .DW(2 * W)) u_mem (.clk, .we, .wa, .wd, .ra, .rq);
    assign rd_re = rq[2*W-1:W];
    assign rd_im = rq[W-1:0];

    logic [2*TW-1:0] twrom [DN_N/2];
    initial $readmemh(TW_INIT, twrom);
    logic [LN-2:0]   tk;
    logic [2*TW-1:0] twq;
    always_ff @(posedge clk) twq <= twrom[tk];

    logic           run;
    logic [3:0]     stage;
    logic [LN-1:0]  c;             // {butterfly j, phase}: phase 0 reads a, 1 reads b
    logic [3:0]     drain;

    logic [LN-2:0]  j;
    logic [LN-1:0]  mask, ia, ib;
    assign j    = c[LN-1:1];
    assign mask = (LN'(1) << stage) - LN'(1);
    assign ia   = ((LN'(j) & ~mask) << 1) | (LN'(j) & mask);
    assign ib   = ia | (LN'(1) << stage);
    assign tk   = (LN-1)'((LN'(j) & mask) << (4'(LN - 1) - stage));

    logic issue;
    assign issue = run && drain == '0;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            run <= 1'b0; stage <= '0; c <= '0; drain <= '0; done <= 1'b0;
        end else begin
            done <= 1'b0;
            if (!run) begin
                if (go) begin
                    run <= 1'b1; stage <= '0; c <= '0; drain <= '0;
                end
            end else if (drain != '0) begin
                drain <= drain - 1'b1;
                if (drain == 4'd1 && stage == 4'(LN)) begin
                    run  <= 1'b0;
                    done <= 1'b1;
                end
            end else begin
                c <= c + 1'b1;
                if (&c) begin
                    stage <= stage + 1'b1;
                    drain <= 4'(DRAIN);
                end
            end
        end
    end
    assign busy = run;
    assign ra   = issue ? (c[0] ? ib : ia) : rd_addr;

    // ---- butterfly pipeline (as sp_fft) ------------------------------------------------------
    logic           v1, ph1;
    logic [LN-1:0]  ia1, ib1;
    logic           v2, v3, v4;
    logic [LN-1:0]  ia2, ib2, ia3, ib3, ia4, ib4;
    logic signed [W-1:0]    ahr, ahi;
    logic signed [W-1:0]    a2r, a2i, b2r, b2i, a3r, a3i;
    logic signed [TW-1:0]   w2r, w2i;
    logic signed [W+TW-1:0] prr, pii, pri, pir;
    logic signed [W-1:0]    yar, yai, ybr, ybi;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            v1 <= 1'b0; v2 <= 1'b0; v3 <= 1'b0; v4 <= 1'b0;
        end else begin
            v1 <= issue;
            v2 <= v1 && ph1;
            v3 <= v2;
            v4 <= v3;
        end
    end

    always_ff @(posedge clk) begin
        ph1 <= c[0]; ia1 <= ia; ib1 <= ib;
        if (v1 && !ph1) begin
            ahr <= rq[2*W-1:W]; ahi <= rq[W-1:0];
        end
        if (v1 && ph1) begin
            a2r <= ahr; a2i <= ahi;
            b2r <= rq[2*W-1:W]; b2i <= rq[W-1:0];
            w2r <= twq[2*TW-1:TW]; w2i <= twq[TW-1:0];
            ia2 <= ia1; ib2 <= ib1;
        end
        prr <= b2r * w2r;
        pii <= b2i * w2i;
        pri <= b2r * w2i;
        pir <= b2i * w2r;
        a3r <= a2r; a3i <= a2i; ia3 <= ia2; ib3 <= ib2;
        begin
            logic signed [W+TW:0] sr, si;
            logic signed [W-1:0]  tr, ti;
            sr = (W+TW+1)'(prr) - (W+TW+1)'(pii) + (W+TW+1)'(1 << (DN_TW_FRAC - 1));
            si = (W+TW+1)'(pri) + (W+TW+1)'(pir) + (W+TW+1)'(1 << (DN_TW_FRAC - 1));
            tr = W'(sr >>> DN_TW_FRAC);
            ti = W'(si >>> DN_TW_FRAC);
            yar <= a3r + tr; yai <= a3i + ti;
            ybr <= a3r - tr; ybi <= a3i - ti;
            ia4 <= ia3; ib4 <= ib3;
        end
    end

    logic           wb_pend;
    logic [LN-1:0]  wb_addr;
    logic [2*W-1:0] wb_data;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) wb_pend <= 1'b0;
        else        wb_pend <= v4;
    end
    always_ff @(posedge clk) begin
        wb_addr <= ib4;
        wb_data <= {ybr, ybi};
    end

    always_comb begin
        we = 1'b0; wa = '0; wd = '0;
        if (!run && ld_we) begin
            we = 1'b1; wa = bitrev(ld_idx); wd = {ld_re, ld_im};
        end else if (v4) begin
            we = 1'b1; wa = ia4; wd = {yar, yai};
        end else if (wb_pend) begin
            we = 1'b1; wa = wb_addr; wd = wb_data;
        end
    end

`ifndef SYNTHESIS
    always_ff @(posedge clk) if (rst_n) begin
        assert (!(ld_we && run)) else $error("dn_fft: load while running");
        assert (!(v4 && wb_pend)) else $error("dn_fft: write collision");
    end
`endif
endmodule
