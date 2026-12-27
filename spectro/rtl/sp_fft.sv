// 512-point radix-2 FFT, decimation in time, in place in one block RAM, one butterfly.
//
// How it runs:
//   LOAD  N real samples arrive (in_v), oldest first. Sample i is written to address
//         bitrev(i), imaginary part 0. Loading in bit-reversed order is what lets every stage
//         read and write the same addresses and still leave the result in natural order.
//   RUN   LOG2N stages. Stage s does N/2 butterflies on pairs (ia, ib = ia + 2**s):
//             t   = b * W^k          W^k = exp(-2 pi i k / N), k = (j mod 2**s) << (8 - s)
//             a'  = a + t,  b' = a - t
//         written back over a and b. One butterfly every 2 clocks: the RAM has one read and
//         one write port, and a butterfly reads 2 words and writes 2. Between stages the
//         pipeline drains so stage s+1 never reads a word stage s hasn't written yet.
//   DONE  one-cycle pulse; X[k] is then at address k until the next LOAD starts.
//
// Fixed point: no scaling between stages. A 16-bit input can grow by at most N = 2**9 over
// the 9 stages, so 26-bit words (16 + 9 + 1 spare) never overflow (model/spmodel.py checks
// this on every butterfly). Twiddles are Q16 in 18 bits (+1.0 = 65536 fits); each product
// component is rounded once: t = (b.re*w.re - b.im*w.im + 2**15) >>> 16.
//
// Budget: N + LOG2N * (N + DRAIN) = 512 + 9 * 520 = 5192 clocks a transform. A new frame comes
// every 256 audio samples = 524,288 clocks, so the FFT is busy 1% of the time; 4 multipliers.
//
// Pipeline of one butterfly (clock 0 = its a-read is issued):
//   0 read a     1 read b; a arrives      2 b and W^k arrive -> operand registers
//   3 4 products 4 round, a+t, a-t        5 write a'      6 write b'
// The next butterfly is two clocks behind, so its writes land in clocks 7 and 8: one write port
// is enough.
module sp_fft import sp_pkg::*; #(
    parameter TW_INIT = "sp_twiddle.hex"
)(
    input  logic                    clk,
    input  logic                    rst_n,
    input  logic                    in_v,
    input  logic signed [15:0]      in_x,
    output logic                    busy,        // from the first sample in to done
    output logic                    done,
    input  logic [SP_LOG2N-1:0]     rd_addr,     // result read port: data one clock later,
    output logic signed [SP_W-1:0]  rd_re,       //   valid while !busy
    output logic signed [SP_W-1:0]  rd_im
);
    localparam int LN    = SP_LOG2N;
    localparam int W     = SP_W;
    localparam int TW    = SP_TW_W;
    localparam int DRAIN = 8;

    function automatic logic [LN-1:0] bitrev(input logic [LN-1:0] x);
        for (int i = 0; i < LN; i++) bitrev[i] = x[LN-1-i];
    endfunction

    // ---- data RAM: {re, im}, one write and one (registered) read port ------------------
    logic           we;
    logic [LN-1:0]  wa, ra;
    logic [2*W-1:0] wd, rq;
    sp_ram #(.AW(LN), .DW(2 * W)) u_mem (
        .clk, .we, .wa, .wd, .re(1'b1), .ra, .rq);
    assign rd_re = rq[2*W-1:W];
    assign rd_im = rq[W-1:0];

    // ---- twiddle ROM: {re[17:0], im[17:0]}, k = 0 .. N/2-1 -------------------------------
    logic [2*TW-1:0] twrom [SP_N/2];
    initial $readmemh(TW_INIT, twrom);
    logic [LN-2:0]   tk;
    logic [2*TW-1:0] twq;
    always_ff @(posedge clk) twq <= twrom[tk];

    // ---- control --------------------------------------------------------------------------
    typedef enum logic [1:0] {IDLE, LOAD, RUN} st_t;
    st_t            st;
    logic [LN-1:0]  lcnt;          // samples loaded
    logic [3:0]     stage;
    logic [LN-1:0]  c;             // {butterfly j, phase}: phase 0 reads a, 1 reads b
    logic [3:0]     drain;

    // butterfly addresses for the current issue slot
    logic [LN-2:0]  j;
    logic [LN-1:0]  mask, ia, ib;
    assign j    = c[LN-1:1];
    assign mask = (LN'(1) << stage) - LN'(1);
    assign ia   = ((LN'(j) & ~mask) << 1) | (LN'(j) & mask);
    assign ib   = ia | (LN'(1) << stage);
    assign tk   = (LN-1)'((LN'(j) & mask) << (4'(LN - 1) - stage));

    logic issue;
    assign issue = st == RUN && drain == '0;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= IDLE; lcnt <= '0; stage <= '0; c <= '0; drain <= '0; done <= 1'b0;
        end else begin
            done <= 1'b0;
            case (st)
                IDLE, LOAD: if (in_v) begin
                    st   <= LOAD;
                    lcnt <= lcnt + 1'b1;
                    if (&lcnt) begin
                        st <= RUN; stage <= '0; c <= '0; drain <= '0;
                    end
                end
                RUN: begin
                    if (drain != '0) begin
                        drain <= drain - 1'b1;
                        if (drain == 4'd1 && stage == 4'(LN)) begin
                            st   <= IDLE;
                            done <= 1'b1;
                        end
                    end else begin
                        c <= c + 1'b1;
                        if (&c) begin               // last read of the stage issued
                            stage <= stage + 1'b1;
                            drain <= 4'(DRAIN);
                        end
                    end
                end
                default: st <= IDLE;
            endcase
        end
    end
    assign busy = st == LOAD || st == RUN;
    assign ra   = issue ? (c[0] ? ib : ia) : rd_addr;

    // ---- butterfly pipeline ------------------------------------------------------------------
    logic           v1, ph1;
    logic [LN-1:0]  ia1, ib1;
    logic           v2, v3, v4;
    logic [LN-1:0]  ia2, ib2, ia3, ib3, ia4, ib4;
    logic signed [W-1:0]    ahr, ahi;                 // a, held until b arrives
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
        // t1/t2: the word read last clock is here
        if (v1 && !ph1) begin
            ahr <= rq[2*W-1:W]; ahi <= rq[W-1:0];
        end
        if (v1 && ph1) begin
            a2r <= ahr; a2i <= ahi;
            b2r <= rq[2*W-1:W]; b2i <= rq[W-1:0];
            w2r <= twq[2*TW-1:TW]; w2i <= twq[TW-1:0];
            ia2 <= ia1; ib2 <= ib1;
        end
        // t3: products
        prr <= b2r * w2r;
        pii <= b2i * w2i;
        pri <= b2r * w2i;
        pir <= b2i * w2r;
        a3r <= a2r; a3i <= a2i; ia3 <= ia2; ib3 <= ib2;
        // t4: round and add
        begin
            logic signed [W+TW:0] sr, si;
            logic signed [W-1:0]  tr, ti;
            sr = (W+TW+1)'(prr) - (W+TW+1)'(pii) + (W+TW+1)'(1 << (SP_TW_FRAC - 1));
            si = (W+TW+1)'(pri) + (W+TW+1)'(pir) + (W+TW+1)'(1 << (SP_TW_FRAC - 1));
            tr = W'(sr >>> SP_TW_FRAC);
            ti = W'(si >>> SP_TW_FRAC);
            yar <= a3r + tr; yai <= a3i + ti;
            ybr <= a3r - tr; ybi <= a3i - ti;
            ia4 <= ia3; ib4 <= ib3;
        end
    end

    // writes: a' at t5, b' at t6 (v4 comes every other clock); LOAD writes in between runs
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
        if ((st == IDLE || st == LOAD) && in_v) begin
            we = 1'b1;
            wa = bitrev(lcnt);
            wd = {W'(in_x), W'(0)};
        end else if (v4) begin
            we = 1'b1; wa = ia4; wd = {yar, yai};
        end else if (wb_pend) begin
            we = 1'b1; wa = wb_addr; wd = wb_data;
        end
    end

`ifndef SYNTHESIS
    // the pipeline must have drained before anything else uses the RAM
    always_ff @(posedge clk) if (rst_n) begin
        assert (!(in_v && st == RUN)) else $error("sp_fft: sample in while running");
        assert (!(v4 && wb_pend)) else $error("sp_fft: write collision");
    end
`endif
endmodule

// Simple dual-port RAM with a registered read, kept as its own level of hierarchy. Without
// keep_hierarchy Vivado 2023.2 hands the read register to whatever reads it next (DSP input
// registers in the FFT, the colour map ROM in sp_vga), the RAM is left with an asynchronous
// read and becomes LUT RAM: 25k RAM64M cells for the spectrogram, more than the part has.
/* verilator lint_off DECLFILENAME */
(* keep_hierarchy = "yes" *)
module sp_ram #(parameter int AW = 9, parameter int DW = 8) (
    input  logic          clk,
    input  logic          we,
    input  logic [AW-1:0] wa,
    input  logic [DW-1:0] wd,
    input  logic          re,
    input  logic [AW-1:0] ra,
    output logic [DW-1:0] rq
);
    logic [DW-1:0] mem [2 ** AW];
    always_ff @(posedge clk) begin
        if (we) mem[wa] <= wd;
        if (re) rq <= mem[ra];
    end
endmodule
/* verilator lint_on DECLFILENAME */
