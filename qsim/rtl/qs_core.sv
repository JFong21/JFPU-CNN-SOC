// The quantum simulator's 100 MHz side: the program memory, the controller that runs a circuit on
// the state engine (gates, measurements, resets, conditions on the classical bits), shots, the
// probability bars and the VGA picture (docs/learn/88; qs_model.QSim is the specification).
//
// Commands come from qs_udp (50 MHz) as a toggle: cmd_t differs from cmd_a while one waits; its
// fields hold still until cmd_a catches up. Both clocks come from one MMCM (the 50 MHz edges are
// every other 100 MHz edge), so the toggles need no synchronizers.
//   OP_LOAD i ins       write instruction i
//   OP_SETN n / OP_ZERO the qubit count (1..16) / as it is; the state back to |0...0>, cbits 0
//   OP_RUN i n fpg      run instructions i .. i+n-1, fpg video frames between them (0: none)
//   OP_SHOTS n          n shots (samples of the register, no collapse) into the shot buffer
//   OP_ABORT            stop a run or shots after the instruction / shot under way
//   OP_SEED s           the random generator: fmix32(s ^ SEED_DEF) (1 if that is 0), 68 clocks
//   OP_AMP i / OP_SHOT i   read amplitude i / shot i into cmd_q
// Out of reset the state is set to |0...0> (a reset pass, busy meanwhile), 16 qubits.
// SETN, ZERO, RUN and SHOTS are answered at once (busy goes high) and again when they are done
// (done_t toggles). Commands other than ABORT wait for the controller to be idle (qs_udp only sends
// them then).
module qs_core import qs_pkg::*; #(
    parameter int SEC = 100_000_000
)(
    input  logic                 clk,
    input  logic                 rst_n,
    input  logic                 cmd_t,
    input  op_t                  cmd_op,
    input  logic [15:0]          cmd_i,
    input  logic [15:0]          cmd_n,
    input  logic [7:0]           cmd_fpg,
    input  logic [31:0]          cmd_seed,
    input  ins_t                 cmd_ins,
    output logic                 cmd_a,
    output logic [35:0]          cmd_q,
    output logic                 done_t,
    // VGA
    output logic [3:0]           vga_r, vga_g, vga_b,
    output logic                 vga_hs, vga_vs,
    // status
    output logic                 busy,
    output logic                 running,
    output logic [31:0]          stv [16],
    output logic [TW-1:0]        tot,
    output logic [TW-1:0]        marg [NQ],
    output logic [8:0]           pc_o,
    output logic [4:0]           nq_o
);
    // ---- the engine ----
    logic               e_go, e_busy, e_done, e_rd, e_rd_v;
    mode_t              e_mode;
    logic [3:0]         e_t;
    logic [15:0]        e_cm, e_cv, sample, e_rd_i;
    logic [7:0][CW-1:0] e_u;
    logic [TW-1:0]      e_thr;
    logic signed [5:0]  s_pend;
    logic signed [31:0] e_exp;
    logic [31:0]        n_sat, n_pass, pass_clk;
    logic signed [W-1:0] rd_re, rd_im;
    logic [BA-1:0]      vd_loc;
    logic [3:0]         vd_bank;
    logic [7:0]         vd_q;
    logic [4:0]         nq;
    qs_engine u_eng (
        .clk, .rst_n, .go (e_go), .mode (e_mode), .t (e_t), .nq, .cmask (e_cm), .cval (e_cv), .u (e_u),
        .thr (e_thr), .busy (e_busy), .done (e_done), .tot, .marg, .s_pend, .e_exp, .sample, .n_sat, .n_pass,
        .pass_clk, .rd (e_rd), .rd_i (e_rd_i), .rd_v (e_rd_v), .rd_re, .rd_im, .vd_loc, .vd_bank, .vd_q
    );

    // ---- program memory and shot buffer ----
    localparam int IW = $bits(ins_t);
    logic [PA-1:0]  p_ra, p_wa;
    logic [IW-1:0]  p_q, p_d;
    logic           p_we;
    qs_ram #(.W (IW), .D (1 << PA)) u_prog (.clk, .a_addr (p_ra), .a_q (p_q), .b_addr (p_wa), .b_we (p_we), .b_d (p_d));
    logic [SA-1:0]  s_ra, s_wa;
    logic [15:0]    s_q, s_d;
    logic           s_we;
    qs_ram #(.W (16), .D (1 << SA)) u_shots (.clk, .a_addr (s_ra), .a_q (s_q), .b_addr (s_wa), .b_we (s_we), .b_d (s_d));

    // ---- the VGA ----
    logic        vblank;
    logic [7:0]  bars [NQ];
    logic [15:0] creg;
    qs_vga u_vga (.clk, .rst_n, .nq, .bars, .creg, .vd_loc, .vd_bank, .vd_q, .vblank,
                  .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs);

    // ---- the controller ----
    typedef enum logic [3:0] {
        C_IDLE, C_FETCH, C_DEC, C_DRAW, C_MUL, C_BOOT, C_P2, C_P1, C_NEXT, C_PACE, C_SPASS, C_RST, C_RD, C_FIN, C_BOOT2
    } cst_t;
    cst_t        cs;
    logic        pend, abort, shots_m;
    logic [8:0]  pc;
    logic [15:0] left, sk, sn;
    logic [7:0]  fpg, fc;
    logic [2:0]  wc;
    ins_t        ins;
    logic [31:0] rng, n_ins, run_clk, frames, n_load;
    logic [83:0] macc;
    logic [TW-1:0] tm;                     // T - M_t (P(outcome 0) x T), ready before the multiply ends
    logic [5:0]  mk;
    logic [2:0]  hs;                       // seeding: fmix32's step (0 = not seeding)
    logic [5:0]  hk;
    logic [31:0] hx, hm;
    logic        outc;
    assign pend = cmd_t != cmd_a;
    assign ins = ins_t'(p_q);

    function automatic logic [31:0] xorshift(input logic [31:0] x);
        logic [31:0] y;
        y = x ^ (x << 13);
        y = y ^ (y >> 17);
        return y ^ (y << 5);
    endfunction

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cs <= C_BOOT; cmd_a <= 1'b0; cmd_q <= '0; done_t <= 1'b0; abort <= 1'b0; shots_m <= 1'b0;
            busy <= 1'b1; running <= 1'b0; pc <= '0; left <= '0; sk <= '0; sn <= '0; fpg <= '0; fc <= '0;
            wc <= '0; rng <= SEED_DEF; n_ins <= '0; run_clk <= '0; n_load <= '0; macc <= '0; mk <= '0;
            outc <= 1'b0; creg <= '0; nq <= 5'd16; tm <= '0; hs <= '0; hk <= '0; hx <= '0; hm <= '0;
            e_go <= 1'b0; e_mode <= M_GATE; e_t <= '0; e_cm <= '0; e_cv <= '0; e_u <= U_I; e_thr <= '0;
            e_rd <= 1'b0; e_rd_i <= '0; p_ra <= '0; p_wa <= '0; p_d <= '0; p_we <= 1'b0;
            s_ra <= '0; s_wa <= '0; s_d <= '0; s_we <= 1'b0;
        end else begin
            e_go <= 1'b0; e_rd <= 1'b0; p_we <= 1'b0; s_we <= 1'b0;
            if (busy) run_clk <= run_clk + 1'b1;
            if (pend && cmd_op == OP_ABORT) begin
                if (busy) abort <= 1'b1;
                cmd_a <= cmd_t;
            end
            case (cs)
                // seeding: MurmurHash3's fmix32 (qs_model.fmix32), the two multiplies by constants
                // a bit a clock (shift and add, MSB first): ^>>16, *C1, ^>>13, *C2, ^>>16
                C_IDLE: if (hs != '0) begin
                    case (hs)
                        3'd1: begin hx <= hx ^ (hx >> 16); hm <= '0; hk <= 6'd32; hs <= 3'd2; end
                        3'd2, 3'd4: if (hk != '0) begin
                            hm <= {hm[30:0], 1'b0} + (((hs == 3'd2) ? FMIX_C1[hk - 1] : FMIX_C2[hk - 1]) ? hx : 32'd0);
                            hk <= hk - 1'b1;
                        end else begin
                            hx <= (hs == 3'd2) ? hm ^ (hm >> 13) : hm ^ (hm >> 16);
                            hm <= '0; hk <= 6'd32; hs <= hs + 1'b1;
                        end
                        3'd3: hs <= 3'd4;
                        default: begin rng <= (hx == '0) ? 32'd1 : hx; hs <= '0; end
                    endcase
                end
                else if (pend) begin
                    case (cmd_op)
                        OP_LOAD: begin
                            p_wa <= PA'(cmd_i); p_d <= cmd_ins; p_we <= 1'b1; n_load <= n_load + 1'b1;
                            cmd_a <= cmd_t;
                        end
                        OP_SEED: begin hx <= cmd_seed ^ SEED_DEF; hs <= 3'd1; cmd_a <= cmd_t; end
                        OP_SETN, OP_ZERO: begin
                            if (cmd_op == OP_SETN) nq <= cmd_n[4:0];
                            creg <= '0; busy <= 1'b1; abort <= 1'b0; run_clk <= '0;
                            e_mode <= M_RESET; e_go <= 1'b1; cs <= C_RST; cmd_a <= cmd_t;
                        end
                        OP_RUN: begin
                            pc <= PA'(cmd_i); left <= cmd_n; fpg <= cmd_fpg; busy <= 1'b1; running <= 1'b1;
                            abort <= 1'b0; run_clk <= '0; cs <= C_FETCH; wc <= '0; cmd_a <= cmd_t;
                        end
                        OP_SHOTS: begin
                            sk <= '0; sn <= cmd_n; busy <= 1'b1; shots_m <= 1'b1; abort <= 1'b0; run_clk <= '0;
                            cs <= C_DRAW; cmd_a <= cmd_t;
                        end
                        OP_AMP: begin e_rd_i <= cmd_i; e_rd <= 1'b1; cs <= C_RD; end
                        OP_SHOT: begin s_ra <= SA'(cmd_i); wc <= '0; cs <= C_RD; end
                        default: cmd_a <= cmd_t;          // OP_ABORT (above), OP_NONE
                    endcase
                end
                C_RD: begin       // an amplitude (engine) or a shot (buffer)
                    wc <= wc + 1'b1;
                    if (cmd_op == OP_AMP && e_rd_v) begin
                        cmd_q <= {rd_re, rd_im}; cmd_a <= cmd_t; cs <= C_IDLE;
                    end else if (cmd_op == OP_SHOT && wc == 3'd3) begin
                        cmd_q <= 36'(s_q); cmd_a <= cmd_t; cs <= C_IDLE;
                    end
                end
                C_RST: if (e_done) cs <= C_FIN;
                // ---- a run ----
                C_FETCH: begin
                    p_ra <= pc; wc <= wc + 1'b1;
                    if (wc == 3'd3) cs <= C_DEC;          // (address at 1, data at 3)
                end
                C_DEC: begin
                    if ((creg & ins.ccmask) != ins.ccval) cs <= C_NEXT;
                    else case (ins.op)
                        I_GATE: if (5'(ins.t) >= nq) cs <= C_NEXT;
                                else begin
                                    e_mode <= M_GATE; e_t <= ins.t; e_cm <= ins.cmask; e_cv <= ins.cval;
                                    e_u <= ins.u; e_go <= 1'b1; cs <= C_P1;
                                end
                        I_MEAS, I_RESETQ: if (5'(ins.t) >= nq) cs <= C_NEXT; else cs <= C_DRAW;
                        I_RESET: begin e_mode <= M_RESET; e_go <= 1'b1; cs <= C_P1; end
                        default: cs <= C_NEXT;
                    endcase
                end
                C_DRAW: begin     // a draw: r = (rand * T) >> 32 (32 clocks, one bit a clock)
                    rng <= xorshift(rng); macc <= '0; mk <= 6'd32; cs <= C_MUL;
                end
                C_MUL: if (mk != '0) begin
                    macc <= {macc[82:0], 1'b0} + (rng[mk - 1] ? 84'(tot) : 84'd0);
                    mk <= mk - 1'b1;
                    tm <= tot - marg[ins.t];
                end else if (shots_m) begin
                    e_mode <= M_SAMPLE; e_thr <= macc[83:32]; e_go <= 1'b1; cs <= C_SPASS;
                end else begin
                    automatic logic o = macc[83:32] >= tm;
                    outc <= o;
                    e_mode <= M_GATE; e_t <= ins.t; e_cm <= '0; e_cv <= '0;
                    e_u <= (ins.op == I_MEAS) ? (o ? mat(0, 0, 0, K1) : mat(K1, 0, 0, 0))
                                              : (o ? mat(0, K1, 0, 0) : mat(K1, 0, 0, 0));
                    e_go <= 1'b1; cs <= C_P2;
                end
                C_P2: if (e_done) begin    // the projection is done: an identity pass for the shift
                    e_mode <= M_GATE; e_t <= '0; e_cm <= '0; e_cv <= '0; e_u <= U_I; e_go <= 1'b1;
                    if (ins.op == I_MEAS) creg[ins.cbit] <= outc;
                    cs <= C_P1;
                end
                C_P1: if (e_done) cs <= C_NEXT;
                C_NEXT: begin
                    n_ins <= n_ins + 1'b1; pc <= pc + 1'b1; left <= left - 1'b1; wc <= '0; fc <= '0;
                    if (left <= 16'd1 || abort) cs <= C_FIN;
                    else if (fpg != '0) cs <= C_PACE;
                    else cs <= C_FETCH;
                end
                C_PACE: begin
                    if (vblank) fc <= fc + 1'b1;
                    if (abort) cs <= C_FIN;
                    else if (fc == fpg) cs <= C_FETCH;
                end
                // ---- shots ----
                C_SPASS: if (e_done) begin
                    s_wa <= SA'(sk); s_d <= sample; s_we <= 1'b1;
                    sk <= sk + 1'b1;
                    cs <= (sk + 1'b1 >= sn || abort) ? C_FIN : C_DRAW;
                end
                // ---- out of reset: a reset pass, so the state is |0...0> ----
                C_BOOT: begin e_mode <= M_RESET; e_go <= 1'b1; cs <= C_BOOT2; end
                C_BOOT2: if (e_done) begin busy <= 1'b0; cs <= C_IDLE; end
                default: begin    // C_FIN
                    busy <= 1'b0; running <= 1'b0; shots_m <= 1'b0; done_t <= !done_t; cs <= C_IDLE;
                end
            endcase
        end
    end

    // ---- frames ----
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) frames <= '0; else if (vblank) frames <= frames + 1'b1;

    // ---- the bars: B_q = M_q 144 / T, one qubit after another, over and over (restoring division,
    // 8 quotient bits: B_q <= 144) ----
    logic [3:0]    bq;
    logic [3:0]    bk;
    logic          bact;
    logic [TW+8:0] bnum, bsub;
    logic          bz;
    logic [7:0]    bres;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bq <= '0; bk <= '0; bact <= 1'b0; bnum <= '0; bsub <= '0; bz <= 1'b1; bres <= '0;
            for (int q = 0; q < NQ; q++) bars[q] <= '0;
        end else if (!bact) begin
            bnum <= (TW+9)'(marg[bq]) * (TW+9)'(144);
            bsub <= (TW+9)'(tot) << 7;
            bz <= tot == '0; bres <= '0; bk <= 4'd8; bact <= 1'b1;
        end else if (bk != '0) begin
            if (bnum >= bsub) begin bnum <= bnum - bsub; bres <= {bres[6:0], 1'b1}; end
            else bres <= {bres[6:0], 1'b0};
            bsub <= bsub >> 1;
            bk <= bk - 1'b1;
        end else begin
            bars[bq] <= (bz || 5'(bq) >= nq) ? 8'd0 : bres;
            bq <= bq + 1'b1; bact <= 1'b0;
        end
    end

    // ---- status ----
    assign stv = '{n_ins, n_pass, pass_clk,
                   {7'd0, pc, 3'd0, nq, 5'd0, shots_m, running, busy},
                   32'(creg), e_exp, 32'(s_pend), 32'd0, 32'd0, 32'd0,
                   32'(sk), frames, run_clk, n_sat, n_load, rng};
    assign pc_o = pc;
    assign nq_o = nq;
endmodule
