// The sample engine: once per speech sample (go), step the glottal phase and the noise generator,
// then run the microprogram (tts/mem/tt_prog.hex, from gen.program()) on a 32 x 24-bit register file
// with one 24 x 18 multiplier. Bit exact with tts_model.Dsp.
//
// Microprogram word: t[1:0] k[7:2] ra[12:8] rb[17:13] clr[18] sh[22:19]
//   MAC (0)  acc = (clr ? 0 : acc) + K[k] * R[ra]
//   ST  (1)  R[ra] = sat24(round(acc >>> sh))
//   MV  (2)  R[ra] = R[rb]
//   OUT (3)  smp = sat16(round(acc >>> sh))
// Five clocks an op (fetch, read, RAM out, multiply, execute): 74 ops ~ 370 clocks of the 6,144 a
// sample.
//
// Coefficients: two banks of 64; the coefficient engine writes bank ~sel while the samples read bank
// sel; swap (at a frame boundary, between samples) flips sel and takes the new phase increment.
// After reset the register file and both banks are cleared (clr state) before the first sample.
module tt_dsp #(
    parameter PROG_INIT = "tt_prog.hex",
    parameter GLOT_INIT = "tt_glot.hex"
)(
    input  logic               clk,
    input  logic               rst_n,
    input  logic               go,            // start a sample (ignored while busy or clearing)
    input  logic               swap,
    input  logic               kw_en,         // coefficient write, into the bank not in use
    input  logic [5:0]         kw_a,
    input  logic signed [17:0] kw_d,
    input  logic [23:0]        inc_in,
    output logic signed [15:0] smp,
    output logic               smp_v,         // a clock: smp is new
    output logic               busy,
    output logic [15:0]        sat_cnt        // saturations (ST or OUT), saturating count
);
    `include "tt_cfg.svh"

    logic [22:0]        prog [TT_NPROG];
    logic signed [15:0] glot [256];
    initial begin
        $readmemh(PROG_INIT, prog);
        $readmemh(GLOT_INIT, glot);
    end

    // register file and coefficient banks (single write port, one registered read each)
    logic signed [23:0] rf [32];
    logic signed [17:0] kb [128];
    logic               sel;
    logic               rf_we, kb_we2;
    logic [4:0]         rf_wa, rf_ra;
    logic signed [23:0] rf_wd, rf_q;
    logic [6:0]         kb_wa, kb_ra;
    logic signed [17:0] kb_wd, kb_q;
    always_ff @(posedge clk) begin
        if (rf_we) rf[rf_wa] <= rf_wd;
        rf_q <= rf[rf_ra];
        if (kb_we2) kb[kb_wa] <= kb_wd;
        kb_q <= kb[kb_ra];
    end

    typedef enum logic [2:0] {S_CLR, S_IDLE, S_SRC, S_FETCH, S_READ, S_MUL, S_MUL2, S_EXEC} st_t;
    st_t                st;
    logic [6:0]         pc;
    logic [6:0]         clr_a;
    logic [22:0]        op;
    logic [23:0]        phase, inc;
    logic [31:0]        seed;
    logic signed [47:0] acc;
    logic signed [41:0] mul;
    logic signed [15:0] g_q;

    wire [1:0] op_t   = op[1:0];
    wire [5:0] op_k   = op[7:2];
    wire [4:0] op_ra  = op[12:8];
    wire [4:0] op_rb  = op[17:13];
    wire       op_clr = op[18];
    wire [3:0] op_sh  = op[22:19];

    // xorshift32
    wire [31:0] s1 = seed ^ (seed << 13);
    wire [31:0] s2 = s1 ^ (s1 >> 17);
    wire [31:0] s3 = s2 ^ (s2 << 5);

    // round and saturate acc >>> sh, in three registered steps while an op is read and multiplied
    // (acc is final from the previous op's EXEC, op from FETCH): S_READ adds the rounding bit, S_MUL
    // shifts, S_MUL2 saturates; EXEC stores. (Before: one 12-level path, ~10.7 ns est.)
    logic signed [47:0] rnd_a, rnd_v;
    logic signed [23:0] st_v;
    logic signed [15:0] out_v;
    logic               st_sat, out_sat;
    always_ff @(posedge clk) begin
        if (st == S_READ) rnd_a <= acc + (48'sd1 <<< (op_sh - 4'd1));
        if (st == S_MUL)  rnd_v <= rnd_a >>> op_sh;
        if (st == S_MUL2) begin
            st_v    <= (rnd_v > 48'sd8388607)  ? 24'sd8388607 :
                       (rnd_v < -48'sd8388608) ? -24'sd8388608 : 24'(rnd_v);
            st_sat  <= (rnd_v > 48'sd8388607) || (rnd_v < -48'sd8388608);
            out_v   <= (rnd_v > 48'sd32767)  ? 16'sd32767 :
                       (rnd_v < -48'sd32768) ? -16'sd32768 : 16'(rnd_v);
            out_sat <= (rnd_v > 48'sd32767) || (rnd_v < -48'sd32768);
        end
    end

    // coefficient writes share the bank port with the clear pass
    always_comb begin
        kb_we2 = 1'b0;
        kb_wa  = '0;
        kb_wd  = '0;
        if (st == S_CLR) begin
            kb_we2 = 1'b1;
            kb_wa  = clr_a;
        end else if (kw_en) begin
            kb_we2 = 1'b1;
            kb_wa  = {~sel, kw_a};
            kb_wd  = kw_d;
        end
    end
    assign busy = st != S_IDLE;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_CLR; pc <= '0; clr_a <= '0; op <= '0; phase <= '0; inc <= '0;
            seed <= 32'(TT_SEED); acc <= '0; mul <= '0; smp <= '0; smp_v <= 1'b0; sel <= 1'b0;
            rf_we <= 1'b0; rf_wa <= '0; rf_wd <= '0; rf_ra <= '0; kb_ra <= '0; g_q <= '0; sat_cnt <= '0;
        end else begin
            smp_v <= 1'b0;
            rf_we <= 1'b0;
            if (swap) begin
                sel <= ~sel;
                inc <= inc_in;
            end
            case (st)
                S_CLR: begin
                    rf_we <= clr_a < 7'd32;
                    rf_wa <= clr_a[4:0];
                    rf_wd <= '0;
                    clr_a <= clr_a + 7'd1;
                    if (clr_a == 7'd127) st <= S_IDLE;
                end
                S_IDLE: if (go) begin
                    g_q   <= glot[phase[23:16]];
                    phase <= phase + inc;
                    seed  <= s3;
                    pc    <= '0;
                    st    <= S_SRC;
                end
                S_SRC: begin                  // two writes: GLOT then NOISE
                    rf_we <= 1'b1;
                    if (!rf_we) begin
                        rf_wa <= 5'(TT_R_GLOT);
                        rf_wd <= 24'(g_q);
                    end else begin
                        rf_wa <= 5'(TT_R_NOISE);
                        rf_wd <= 24'($signed(seed[31:16]));
                        st    <= S_FETCH;
                    end
                end
                S_FETCH: begin
                    op <= prog[pc];
                    st <= S_READ;
                end
                S_READ: begin
                    rf_ra <= (op_t == 2'd2) ? op_rb : op_ra;
                    kb_ra <= {sel, op_k};
                    st    <= S_MUL;
                end
                S_MUL: st <= S_MUL2;
                S_MUL2: begin
                    mul <= kb_q * rf_q;
                    st  <= S_EXEC;
                end
                S_EXEC: begin
                    case (op_t)
                        2'd0: acc <= (op_clr ? 48'sd0 : acc) + 48'(mul);
                        2'd1: begin
                            rf_we <= 1'b1; rf_wa <= op_ra; rf_wd <= st_v;
                            if (st_sat && sat_cnt != 16'hFFFF) sat_cnt <= sat_cnt + 1'b1;
                        end
                        2'd2: begin
                            rf_we <= 1'b1; rf_wa <= op_ra; rf_wd <= rf_q;
                        end
                        default: begin
                            smp   <= out_v;
                            smp_v <= 1'b1;
                            if (out_sat && sat_cnt != 16'hFFFF) sat_cnt <= sat_cnt + 1'b1;
                        end
                    endcase
                    if (pc == 7'(TT_NPROG - 1)) st <= S_IDLE;
                    else begin
                        pc <= pc + 7'd1;
                        st <= S_FETCH;
                    end
                end
                default: st <= S_IDLE;
            endcase
        end
    end
endmodule
