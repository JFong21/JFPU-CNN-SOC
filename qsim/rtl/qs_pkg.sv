// The quantum computer simulator's numbers (qsim/model/qs_model.py is the specification).
package qs_pkg;
    localparam int NQ    = 16;             // qubits
    localparam int LB    = 4;              // lane bits: 16 lanes, 8 pair units, 16 memory banks
    localparam int LANES = 1 << LB;
    localparam int NPU   = LANES / 2;
    localparam int BA    = NQ - LB;        // a bank's address bits (4,096 amplitudes a bank)
    localparam int W     = 18;             // amplitude component bits
    localparam int CW    = 25;             // gate coefficient bits
    localparam int FB    = 23;             // their fraction bits
    localparam int PW    = 36;             // p = re^2 + im^2
    localparam int TW    = 52;             // T and the marginals M_q
    localparam int PA    = 9;              // program addresses (512 instructions)
    localparam int SA    = 12;             // shot buffer addresses (4,096 shots)
    localparam int ONE   = 1 << 15;        // |0...0> after a reset
    localparam logic [15:0] PORT = 16'd28950;
    localparam logic [31:0] SEED_DEF = 32'h2545_F491;
    localparam logic [31:0] FMIX_C1 = 32'h85EB_CA6B, FMIX_C2 = 32'hC2B2_AE35;   // MurmurHash3 fmix32

    // instructions
    localparam logic [2:0] I_NOP = 3'd0, I_GATE = 3'd1, I_MEAS = 3'd2, I_RESETQ = 3'd3, I_RESET = 3'd4;
    typedef logic signed [CW-1:0] coef_t;
    typedef struct packed {
        logic [2:0]          op;
        logic [3:0]          t;
        logic [3:0]          cbit;
        logic [15:0]         cmask;
        logic [15:0]         cval;
        logic [15:0]         ccmask;
        logic [15:0]         ccval;
        logic [7:0][CW-1:0]  u;           // u[0] = u00.re, u[1] = u00.im, u[2] = u01.re ... u[7] = u11.im
    } ins_t;

    // the engine's passes
    typedef enum logic [1:0] {M_GATE, M_SAMPLE, M_RESET} mode_t;

    function automatic logic [7:0][CW-1:0] mat(input int a, b, c, d);   // real 2x2 matrix (units of 2^FB)
        logic [7:0][CW-1:0] m;
        m = '0;
        m[0] = CW'(a); m[2] = CW'(b); m[4] = CW'(c); m[6] = CW'(d);
        return m;
    endfunction
    localparam int K1 = 1 << FB;
    localparam logic [7:0][CW-1:0] U_I = mat(K1, 0, 0, K1);

    // the bank layout (qs_engine): amplitude i is in bank fold(i) at address i >> 4. In a pass on
    // target t (tb = t mod 4), lane r of the group with base b holds index qs_idx(b, r, t), which is in
    // bank fold(b) ^ r at address qs_loc(b, r, t). (formal/qs_agen proves the layout.)
    function automatic logic [3:0] qs_fold(input logic [15:0] i);
        return i[3:0] ^ i[7:4] ^ i[11:8] ^ i[15:12];
    endfunction
    function automatic logic [15:0] qs_idx(input logic [15:0] b, input logic [3:0] r, input logic [3:0] t);
        return b | 16'(r & ~(4'd1 << t[1:0])) | (16'(r[t[1:0]]) << t);
    endfunction
    function automatic logic [BA-1:0] qs_loc(input logic [15:0] b, input logic [3:0] r, input logic [3:0] t);
        return b[15:4] | ((t >= 4'd4 && r[t[1:0]]) ? (12'd1 << (t - 4'd4)) : 12'd0);
    endfunction
    // the base of group g in a pass on target t: g's bits go to the free index bits (all but t and the
    // three of 0..3 other than t mod 4), lowest first
    function automatic logic [15:0] qs_base(input logic [11:0] g, input logic [3:0] t);
        logic [11:0] hx;
        if (t < 4'd4) return {g, 4'd0};
        hx = '0;
        for (int b = 0; b < 12; b++)
            if (b < int'(t) - 4)      hx[b] = g[b + 1];
            else if (b > int'(t) - 4) hx[b] = g[b];
        return {hx, 4'd0} | (16'(g[0]) << t[1:0]);
    endfunction

    // commands from the network side (qs_udp -> qs_core)
    typedef enum logic [3:0] {
        OP_NONE, OP_LOAD, OP_SETN, OP_ZERO, OP_RUN, OP_ABORT, OP_SHOTS, OP_SEED, OP_AMP, OP_SHOT
    } op_t;
endpackage
