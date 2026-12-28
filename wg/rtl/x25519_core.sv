// X25519 (RFC 7748 section 5): the Diffie-Hellman function of WireGuard's handshake,
// out = scalar * u on Curve25519, x-coordinate only.
//
// A small microcoded field processor. Field elements (mod p = 2^255 - 19, always fully reduced)
// live in a 16 x 256-bit register file (LUT RAM); three operations work on them:
//     MUL  d = a * b mod p   digit-serial: a times 16 bits of b a step, MSB first,
//                            acc = (acc << 16) + a * b_i, folded back below 2^256 with
//                            2^255 = 19 (mod p); 2 clocks a digit, 37 clocks in all
//     ADD  d = a + b mod p   (a + b, minus p if that is >= p)
//     SUB  d = a - b mod p   (a - b, plus p if that went negative)
//     SET  d = 0, 1, 121665 or the input u
// The program (ucode below) is RFC 7748's Montgomery ladder: 255 steps of 10 multiplies and 8
// additions/subtractions, then 1/z by Fermat's little theorem (z^(p-2): 254 squarings and 11
// multiplies), then x * (1/z). About 140k clocks, 1.4 ms at 100 MHz, the same for every input:
// no operation's time depends on a value, and the ladder's conditional swap is done by renaming
// registers (the step's scalar bit picks which physical registers play x2/z2 and x3/z3), never
// by a branch. The renaming does make register-file addresses depend on the secret scalar,
// which a power-analysis attacker could look for: see docs/learn/62-wireguard-vpn.md.
//
// The scalar is clamped here (bits 0-2 and 255 cleared, bit 254 set) and u's top bit masked,
// as RFC 7748 says; u at or above p is reduced. Interface: write scalar and u, pulse start,
// wait for done, read out. Bytes are little-endian as in RFC 7748 (byte 0 in [7:0]).
module x25519_core (
    input  logic         clk,
    input  logic         rst_n,
    input  logic         start,
    input  logic [255:0] scalar,
    input  logic [255:0] u,
    output logic         busy,
    output logic         done,        // one clock; out valid until the next start
    output logic [255:0] out
);
    localparam logic [255:0] P = {1'b0, {250{1'b1}}, 5'b01101};   // 2^255 - 19

    // ---- the program ---------------------------------------------------------------------
    typedef enum logic [1:0] {OP_MUL, OP_ADD, OP_SUB, OP_SET} op_t;
    // registers: 0 x1 (u), 1-4 the ladder's x2 z2 x3 z3 (renamed by the scalar bit),
    // 5-13 temporaries, 14 the constant 121665, 15 zero
    localparam logic [3:0] X1 = 0, X2 = 1, Z2 = 2, X3 = 3, Z3 = 4, RA = 5, AA = 6, RB = 7, BB = 8,
                           RE = 9, RC = 10, RD = 11, DA = 12, CB = 13, K24 = 14, ZR = 15;
    // SET constants (in field b)
    localparam logic [3:0] C_0 = 0, C_1 = 1, C_A24 = 2, C_U = 3;
    typedef struct packed {
        op_t        op;
        logic [3:0] d, a, b;
        logic [6:0] rep;          // MUL: then square d in place rep more times
    } uop_t;
    localparam int N_INIT = 8, N_STEP = 18, N_INV = 23;
    localparam int PC_STEP = N_INIT, PC_INV = N_INIT + N_STEP, PC_END = PC_INV + N_INV;

    function automatic uop_t ucode(input logic [5:0] pc);
        case (pc)
            // init: constants, x1 = u mod p, (x2, z2) = (1, 0), (x3, z3) = (u, 1)
            0:  return '{OP_SET, K24, 4'd0, C_A24, 7'd0};
            1:  return '{OP_SET, ZR,  4'd0, C_0,   7'd0};
            2:  return '{OP_SET, X1,  4'd0, C_U,   7'd0};
            3:  return '{OP_ADD, X1,  X1,   ZR,    7'd0};    // reduce u mod p
            4:  return '{OP_SET, X2,  4'd0, C_1,   7'd0};
            5:  return '{OP_SET, Z2,  4'd0, C_0,   7'd0};
            6:  return '{OP_ADD, X3,  X1,   ZR,    7'd0};
            7:  return '{OP_SET, Z3,  4'd0, C_1,   7'd0};
            // one ladder step (RFC 7748 5), x2..z3 renamed by the step's scalar bit
            8:  return '{OP_ADD, RA,  X2,   Z2,    7'd0};    // A  = x2 + z2
            9:  return '{OP_MUL, AA,  RA,   RA,    7'd0};    // AA = A^2
            10: return '{OP_SUB, RB,  X2,   Z2,    7'd0};    // B  = x2 - z2
            11: return '{OP_MUL, BB,  RB,   RB,    7'd0};    // BB = B^2
            12: return '{OP_SUB, RE,  AA,   BB,    7'd0};    // E  = AA - BB
            13: return '{OP_ADD, RC,  X3,   Z3,    7'd0};    // C  = x3 + z3
            14: return '{OP_SUB, RD,  X3,   Z3,    7'd0};    // D  = x3 - z3
            15: return '{OP_MUL, DA,  RD,   RA,    7'd0};    // DA = D * A
            16: return '{OP_MUL, CB,  RC,   RB,    7'd0};    // CB = C * B
            17: return '{OP_ADD, X3,  DA,   CB,    7'd0};    // x3 = (DA + CB)^2
            18: return '{OP_MUL, X3,  X3,   X3,    7'd0};
            19: return '{OP_SUB, Z3,  DA,   CB,    7'd0};    // z3 = x1 * (DA - CB)^2
            20: return '{OP_MUL, Z3,  Z3,   Z3,    7'd0};
            21: return '{OP_MUL, Z3,  X1,   Z3,    7'd0};
            22: return '{OP_MUL, X2,  AA,   BB,    7'd0};    // x2 = AA * BB
            23: return '{OP_MUL, Z2,  K24,  RE,    7'd0};    // z2 = E * (AA + a24 * E)
            24: return '{OP_ADD, Z2,  AA,   Z2,    7'd0};
            25: return '{OP_MUL, Z2,  RE,   Z2,    7'd0};
            // 1 / z2 = z2^(p-2) (temporaries t0..t3 = 5..8), then out (register 9) = x2 / z2
            26: return '{OP_MUL, RA,  Z2,   Z2,    7'd0};    // t0 = z^2
            27: return '{OP_MUL, AA,  RA,   RA,    7'd1};    // t1 = z^8
            28: return '{OP_MUL, AA,  Z2,   AA,    7'd0};    // t1 = z^9
            29: return '{OP_MUL, RA,  RA,   AA,    7'd0};    // t0 = z^11
            30: return '{OP_MUL, RB,  RA,   RA,    7'd0};    // t2 = z^22
            31: return '{OP_MUL, AA,  AA,   RB,    7'd0};    // t1 = z^(2^5 - 1)
            32: return '{OP_MUL, RB,  AA,   AA,    7'd4};
            33: return '{OP_MUL, AA,  RB,   AA,    7'd0};    // t1 = z^(2^10 - 1)
            34: return '{OP_MUL, RB,  AA,   AA,    7'd9};
            35: return '{OP_MUL, RB,  RB,   AA,    7'd0};    // t2 = z^(2^20 - 1)
            36: return '{OP_MUL, BB,  RB,   RB,    7'd19};
            37: return '{OP_MUL, RB,  BB,   RB,    7'd0};    // t2 = z^(2^40 - 1)
            38: return '{OP_MUL, RB,  RB,   RB,    7'd9};
            39: return '{OP_MUL, AA,  RB,   AA,    7'd0};    // t1 = z^(2^50 - 1)
            40: return '{OP_MUL, RB,  AA,   AA,    7'd49};
            41: return '{OP_MUL, RB,  RB,   AA,    7'd0};    // t2 = z^(2^100 - 1)
            42: return '{OP_MUL, BB,  RB,   RB,    7'd99};
            43: return '{OP_MUL, RB,  BB,   RB,    7'd0};    // t2 = z^(2^200 - 1)
            44: return '{OP_MUL, RB,  RB,   RB,    7'd49};
            45: return '{OP_MUL, AA,  RB,   AA,    7'd0};    // t1 = z^(2^250 - 1)
            46: return '{OP_MUL, AA,  AA,   AA,    7'd4};
            47: return '{OP_MUL, AA,  AA,   RA,    7'd0};    // t1 = z^(2^255 - 21) = z^(p-2)
            48: return '{OP_MUL, RE,  X2,   AA,    7'd0};    // out = x2 / z2
            default: return '{OP_SET, ZR, 4'd0, C_0, 7'd0};
        endcase
    endfunction

    // ---- sequencer -------------------------------------------------------------------------
    // per micro-op: RDA (read a), RDB (read b, take a), LDB (take b), EXEC (1 clock for ADD,
    // SUB, SET; 35 for MUL), WR (write d, pick the next micro-op)
    typedef enum logic [2:0] {IDLE, RDA, RDB, LDB, EXEC, WR} st_t;
    typedef enum logic [1:0] {M_PRIME, M_ADD, M_FOLD, M_NORM} mst_t;
    st_t          st;
    mst_t         mst;
    logic [5:0]   pc;
    logic [7:0]   t;             // ladder bit, 254 down to 0
    logic [6:0]   rep;           // squarings left after this one
    logic [255:0] k, uin;
    uop_t         uo;
    logic         m;             // renaming: the step's scalar bit (0 outside the ladder)
    logic         sq;            // this execution is a repeat (d = d * d)
    logic         ex_done;

    assign uo = ucode(pc);
    assign m  = (pc >= 6'(PC_STEP) && pc < 6'(PC_INV)) ? k[t] : 1'b0;

    // logical register -> physical: x2/x3 and z2/z3 trade places when m = 1
    function automatic logic [3:0] phys(input logic [3:0] r, input logic mm);
        if (r >= X2 && r <= Z3) return 4'(((r - 4'd1) ^ {2'b00, mm, 1'b0}) + 4'd1);
        return r;
    endfunction
    logic [3:0] la, lb, ld;
    assign ld = phys(uo.d, m);
    assign la = sq ? ld : phys(uo.a, m);
    assign lb = sq ? ld : phys(uo.b, m);

    // register file: one synchronous read port, one write port (LUT RAM)
    logic [255:0] rf [16];
    logic [3:0]   ra;
    logic [255:0] rq;
    logic [255:0] res;
    assign ra = (st == RDB) ? lb : la;
    always_ff @(posedge clk) begin
        if (st == WR) rf[ld] <= res;
        rq <= rf[ra];
    end

    logic [255:0] opa, opb;

    // ---- multiplier: acc = (acc << 16) + a * b_i, digits MSB first ---------------------------
    logic [3:0]   dig;
    logic [271:0] prod;
    logic [272:0] s;
    logic [255:0] acc;
    logic [255:0] n1, n2;        // the final reduction of acc (< 2^256) to [0, p)
    assign n1 = {1'b0, acc[254:0]} + (acc[255] ? 256'd19 : 256'd0);   // < 2^255 + 19
    assign n2 = n1 + 256'd19;                                         // bit 255 set iff n1 >= p

    // ---- add / subtract ----------------------------------------------------------------------
    logic [256:0] sum, dif;
    logic [255:0] sum19, difp;
    assign sum   = {1'b0, opa} + {1'b0, opb};                         // < 2p < 2^256
    assign sum19 = sum[255:0] + 256'd19;                              // bit 255 set iff sum >= p
    assign dif   = {1'b0, opa} - {1'b0, opb};
    assign difp  = dif[255:0] + P;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= IDLE; pc <= '0; t <= '0; rep <= '0; done <= 1'b0; sq <= 1'b0;
        end else begin
            done <= 1'b0;
            case (st)
                IDLE: if (start) begin st <= RDA; pc <= '0; t <= 8'd254; sq <= 1'b0; end
                RDA:  st <= RDB;
                RDB:  st <= LDB;
                LDB:  st <= EXEC;
                EXEC: if (ex_done) st <= WR;
                WR: begin
                    st <= RDA;
                    if (uo.op == OP_MUL && (sq ? rep : uo.rep) != 7'd0) begin
                        rep <= (sq ? rep : uo.rep) - 7'd1;           // square d again
                        sq  <= 1'b1;
                    end else begin
                        sq <= 1'b0;
                        if (pc == 6'(PC_INV - 1) && t != 8'd0) begin  // next ladder step
                            pc <= 6'(PC_STEP);
                            t  <= t - 8'd1;
                        end else if (pc == 6'(PC_END - 1)) begin
                            st   <= IDLE;
                            done <= 1'b1;
                        end else begin
                            pc <= pc + 6'd1;
                        end
                    end
                end
                default: st <= IDLE;
            endcase
        end
    end

    assign ex_done = (st == EXEC) && (uo.op != OP_MUL || mst == M_NORM);

    always_ff @(posedge clk) begin
        if (st == IDLE && start) begin
            k   <= {1'b0, 1'b1, scalar[253:3], 3'b000};
            uin <= {1'b0, u[254:0]};
        end
        if (st == RDB) opa <= rq;
        if (st == LDB) begin opb <= rq; mst <= M_PRIME; end
        if (st == EXEC) begin
            case (uo.op)
                OP_ADD: res <= sum19[255] ? {1'b0, sum19[254:0]} : sum[255:0];
                OP_SUB: res <= dif[256] ? difp : dif[255:0];
                OP_SET: case (uo.b)
                    C_0:     res <= '0;
                    C_1:     res <= 256'd1;
                    C_A24:   res <= 256'd121665;
                    default: res <= uin;
                endcase
                default: case (mst)            // OP_MUL
                    M_PRIME: begin
                        prod <= 272'(opa) * 272'(opb[255:240]);
                        acc  <= '0;
                        dig  <= 4'd15;
                        mst  <= M_ADD;
                    end
                    M_ADD: begin
                        s <= {1'b0, acc, 16'd0} + {1'b0, prod};
                        if (dig != 4'd0) prod <= 272'(opa) * 272'(opb[16 * (dig - 4'd1) +: 16]);
                        mst <= M_FOLD;
                    end
                    M_FOLD: begin
                        acc <= {1'b0, s[254:0]} + 256'(s[272:255]) * 256'd19;
                        dig <= dig - 4'd1;
                        mst <= (dig == 4'd0) ? M_NORM : M_ADD;
                    end
                    default: res <= n2[255] ? {1'b0, n2[254:0]} : n1;   // M_NORM
                endcase
            endcase
        end
        if (st == WR && pc == 6'(PC_END - 1) && !(uo.op == OP_MUL && (sq ? rep : uo.rep) != 7'd0))
            out <= res;
    end

    assign busy = st != IDLE;
endmodule
