// SM83 CPU (the 8-bit CPU of the original handheld), one memory cycle per M-cycle.
//
// Written from public documentation: the gbdev opcode tables, Pan Docs ("CPU Instruction Set",
// "Interrupts", "halt") and Gekkio's "Game Boy: Complete Technical Reference" (cycle-by-cycle
// bus use of every instruction).
//
// Timing model
//   The whole console steps on T-cycles (4.194304 MHz); one M-cycle is 4 T-cycles. This CPU
//   only acts at the end of an M-cycle (mce): it presents addr/rd/wr for the whole M-cycle,
//   samples din (or commits the write) at mce, then moves to the next M-cycle.
//
//   Like the real chip, the opcode fetch of the next instruction overlaps the last M-cycle of
//   the current one. IR holds the instruction being executed and m counts its M-cycles from 0;
//   the instruction's last M-cycle is always "fetch": read [PC], IR <= opcode, PC++, m <= 0.
//   So NOP / LD r,r / ADD A,r take 1 M-cycle (just the fetch), CALL nn takes 6, and so on.
//
// Interrupts
//   Checked at every fetch: if IME and (IE & IF) != 0, the fetched opcode is dropped, PC is
//   not advanced, and a 5 M-cycle dispatch runs: 2 internal, push PCh, push PCl (the vector is
//   picked AFTER the PCh push, so a push that overwrites IE can cancel it and jump to 0000:
//   mooneye ie_push), then fetch at the vector. IME <= 0 and the IF bit is cleared (ack).
//   EI takes effect after the next instruction (the check during EI's own fetch still sees the
//   old IME); DI takes effect at once; RETI sets IME immediately.
//
// HALT: if an interrupt is already pending, HALT does not halt; with IME=0 that is the
//   "halt bug" (the next opcode is fetched without PC++, so its first byte is read twice).
//   Otherwise the CPU idles until (IE & IF) != 0 and then performs the fetch it skipped.
// STOP: treated as a 1-byte HALT that only a joypad line (stop_wake) ends; DIV reset is done
//   by the timer when it sees stop_now.
// Illegal opcodes (D3 DB DD E3 E4 EB EC ED F4 FC FD) lock the CPU, as on the real chip.
//
// st_* ports: load the full register state and read it back (CPU test bench, register dumps
// at the end of mooneye tests). Tie st_ld to 0 in hardware; synthesis removes the logic.
module gb_cpu (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        mce,            // end of an M-cycle
    output logic [15:0] addr,
    output logic        rd,
    output logic        wr,
    output logic [7:0]  dout,
    input  logic [7:0]  din,            // sampled at mce when rd
    input  logic [4:0]  ints,           // IE & IF (pending and enabled), live
    output logic [4:0]  int_ack,        // one-hot, pulse at mce: clear this IF bit
    input  logic        stop_wake,      // a joypad input line went low
    output logic        stop_now,       // pulse: STOP executed (timer resets DIV)
    output logic        halted,
    output logic        locked,
    output logic        fetching,       // this M-cycle is an opcode fetch (tb: trace)
    // test access
    input  logic        st_ld,
    input  logic [95:0] st_in,          // {3'b0, ime, pc, sp, a, f, b, c, d, e, h, l}
    output logic [95:0] st_out
);
    // ------------------------------------------------------------------------------------------
    // state
    // ------------------------------------------------------------------------------------------
    logic [7:0]  R [8];                 // 0 B, 1 C, 2 D, 3 E, 4 H, 5 L, 6 unused, 7 A
    logic [3:0]  f;                     // Z N H C
    logic [15:0] sp, pc;
    logic [7:0]  ir;
    logic        cb;                    // ir is a CB-prefixed opcode
    logic        intr;                  // running the interrupt dispatch sequence
    logic [2:0]  m;
    logic [7:0]  z, w;                  // temporaries (Z low, W high)
    logic        ime;
    logic        halt_q, stop_q, lock_q;

    logic [7:0]  nR [8];
    logic [3:0]  nf;
    logic [15:0] nsp, npc;
    logic [7:0]  nir, nz, nw;
    logic        ncb, nintr, nime, nhalt, nstop, nlock;
    logic [2:0]  nm;

    wire [15:0] BC = {R[0], R[1]};
    wire [15:0] DE = {R[2], R[3]};
    wire [15:0] HL = {R[4], R[5]};
    wire [15:0] WZ = {w, z};
    wire        FZ = f[3], FC = f[0];

    wire [1:0] x  = ir[7:6];
    wire [2:0] y  = ir[5:3];
    wire [2:0] zz = ir[2:0];
    wire [1:0] p  = ir[5:4];
    wire       q  = ir[3];

    // ------------------------------------------------------------------------------------------
    // ALU helpers
    // ------------------------------------------------------------------------------------------
    // 8-bit ALU: 0 ADD 1 ADC 2 SUB 3 SBC 4 AND 5 XOR 6 OR 7 CP. Returns {result, Z N H C}.
    function automatic logic [11:0] alu8(input logic [2:0] op, input logic [7:0] a,
                                         input logic [7:0] b, input logic cin);
        logic [8:0] r;
        logic [4:0] hn;
        logic       ci;
        logic [7:0] res;
        logic [3:0] fl;
        ci = (op == 3'd1 || op == 3'd3) ? cin : 1'b0;
        res = 8'h00; fl = 4'h0;
        case (op)
            3'd0, 3'd1: begin
                r  = {1'b0, a} + {1'b0, b} + 9'(ci);
                hn = {1'b0, a[3:0]} + {1'b0, b[3:0]} + 5'(ci);
                res = r[7:0]; fl = {r[7:0] == 8'h00, 1'b0, hn[4], r[8]};
            end
            3'd2, 3'd3, 3'd7: begin
                r  = {1'b0, a} - {1'b0, b} - 9'(ci);
                hn = {1'b0, a[3:0]} - {1'b0, b[3:0]} - 5'(ci);
                res = (op == 3'd7) ? a : r[7:0];
                fl = {r[7:0] == 8'h00, 1'b1, hn[4], r[8]};
            end
            3'd4: begin res = a & b; fl = {res == 8'h00, 1'b0, 1'b1, 1'b0}; end
            3'd5: begin res = a ^ b; fl = {res == 8'h00, 1'b0, 1'b0, 1'b0}; end
            default: begin res = a | b; fl = {res == 8'h00, 1'b0, 1'b0, 1'b0}; end
        endcase
        return {res, fl};
    endfunction

    // CB rotates/shifts: 0 RLC 1 RRC 2 RL 3 RR 4 SLA 5 SRA 6 SWAP 7 SRL. Returns {result, C}.
    function automatic logic [8:0] rot(input logic [2:0] op, input logic [7:0] v, input logic c);
        case (op)
            3'd0: return {v[6:0], v[7], v[7]};
            3'd1: return {v[0], v[7:1], v[0]};
            3'd2: return {v[6:0], c, v[7]};
            3'd3: return {c, v[7:1], v[0]};
            3'd4: return {v[6:0], 1'b0, v[7]};
            3'd5: return {v[7], v[7:1], v[0]};
            3'd6: return {v[3:0], v[7:4], 1'b0};
            default: return {1'b0, v[7:1], v[0]};
        endcase
    endfunction

    function automatic logic cond(input logic [1:0] cc, input logic [3:0] fl);
        case (cc)
            2'd0: return !fl[3];        // NZ
            2'd1: return  fl[3];        // Z
            2'd2: return !fl[0];        // NC
            default: return fl[0];      // C
        endcase
    endfunction

    // 16-bit register pairs for LD rr,nn / INC rr / DEC rr / ADD HL,rr (rp) and PUSH/POP (rp2)
    function automatic logic [15:0] rp_get(input logic [1:0] i);
        case (i)
            2'd0: return BC;
            2'd1: return DE;
            2'd2: return HL;
            default: return sp;
        endcase
    endfunction

    wire [7:0] f8 = {f, 4'h0};
    wire [7:0] src_r = (zz == 3'd6) ? 8'h00 : R[zz];   // r[z] (not (HL))
    wire [7:0] dst_r = (y == 3'd6) ? 8'h00 : R[y];     // r[y] (not (HL))

    // signed 8-bit offset added to SP (ADD SP,e / LD HL,SP+e): flags from the low byte
    wire [15:0] sp_e   = sp + {{8{z[7]}}, z};
    wire [4:0]  sp_eh  = {1'b0, sp[3:0]} + {1'b0, z[3:0]};
    wire [8:0]  sp_ec  = {1'b0, sp[7:0]} + {1'b0, z};

    // DAA
    logic [7:0] daa_v;
    logic       daa_c;
    always_comb begin
        logic [7:0] adj;
        adj   = 8'h00;
        daa_c = FC;
        if (!f[2]) begin                       // after an add
            if (FC || R[7] > 8'h99) begin adj = 8'h60; daa_c = 1'b1; end
            if (f[1] || R[7][3:0] > 4'h9) adj = adj | 8'h06;
            daa_v = R[7] + adj;
        end else begin                         // after a subtract
            if (FC)   adj = 8'h60;
            if (f[1]) adj = adj | 8'h06;
            daa_v = R[7] - adj;
        end
    end

    // ------------------------------------------------------------------------------------------
    // the M-cycle
    // ------------------------------------------------------------------------------------------
    logic        fetch;                 // this cycle is the fetch of the next opcode
    logic [15:0] faddr;                 // fetch address (PC, or HL for JP HL)
    logic        ime_chk;               // IME seen by this fetch's interrupt check
    logic [4:0]  ack;

    always_comb begin
        nR = R; nf = f; nsp = sp; npc = pc; nir = ir; nz = z; nw = w;
        ncb = cb; nintr = intr; nime = ime; nhalt = halt_q; nstop = stop_q; nlock = lock_q;
        nm = m + 3'd1;
        addr = pc; rd = 1'b0; wr = 1'b0; dout = 8'h00;
        fetch = 1'b0; faddr = pc; ime_chk = ime; ack = 5'd0;
        stop_now = 1'b0;

        if (lock_q) begin
            nm = m;
        end else if (halt_q || stop_q) begin
            // idle; leave on a pending interrupt (HALT) or a joypad line (STOP)
            nm = m;
            addr = pc;
            if (halt_q && ints != 5'd0) begin
                nhalt = 1'b0;
                fetch = 1'b1;
            end else if (stop_q && stop_wake) begin
                nstop = 1'b0;
                fetch = 1'b1;
            end
        end else if (intr) begin
            case (m)
                3'd0: ;                                  // PC was not advanced: nothing to undo
                3'd1: nsp = sp - 16'd1;
                3'd2: begin
                    addr = sp; wr = 1'b1; dout = pc[15:8]; nsp = sp - 16'd1;
                end
                3'd3: begin
                    // vector chosen now, after the PCh push (it may have changed IE)
                    addr = sp; wr = 1'b1; dout = pc[7:0];
                    nime = 1'b0;
                    if      (ints[0]) begin ack = 5'b00001; npc = 16'h0040; end
                    else if (ints[1]) begin ack = 5'b00010; npc = 16'h0048; end
                    else if (ints[2]) begin ack = 5'b00100; npc = 16'h0050; end
                    else if (ints[3]) begin ack = 5'b01000; npc = 16'h0058; end
                    else if (ints[4]) begin ack = 5'b10000; npc = 16'h0060; end
                    else                    npc = 16'h0000;
                end
                default: begin
                    nintr = 1'b0;
                    fetch = 1'b1;
                end
            endcase
        end else if (cb) begin
            // ---------------- CB-prefixed: ir = second byte ----------------
            if (zz != 3'd6) begin
                fetch = 1'b1;
                case (x)
                    2'd0: begin
                        logic [8:0] rr;
                        rr = rot(y, R[zz], FC);
                        nR[zz] = rr[8:1];
                        nf = {rr[8:1] == 8'h00, 1'b0, 1'b0, (y == 3'd6) ? 1'b0 : rr[0]};
                    end
                    2'd1: nf = {!R[zz][y], 1'b0, 1'b1, FC};
                    2'd2: nR[zz] = R[zz] & ~(8'h01 << y);
                    default: nR[zz] = R[zz] | (8'h01 << y);
                endcase
            end else begin
                case (m)
                    3'd0: begin
                        addr = HL; rd = 1'b1; nz = din;
                        if (x == 2'd1) nf = {!din[y], 1'b0, 1'b1, FC};
                    end
                    3'd1: begin
                        if (x == 2'd1) fetch = 1'b1;         // BIT n,(HL): 3 M-cycles
                        else begin
                            addr = HL; wr = 1'b1;
                            case (x)
                                2'd0: begin
                                    logic [8:0] rr;
                                    rr = rot(y, z, FC);
                                    dout = rr[8:1];
                                    nf = {rr[8:1] == 8'h00, 1'b0, 1'b0, (y == 3'd6) ? 1'b0 : rr[0]};
                                end
                                2'd2: dout = z & ~(8'h01 << y);
                                default: dout = z | (8'h01 << y);
                            endcase
                        end
                    end
                    default: fetch = 1'b1;
                endcase
            end
        end else begin
            // ---------------- unprefixed ----------------
            case (x)
            2'd0: case (zz)
                3'd0: case (y)
                    3'd0: fetch = 1'b1;                                 // NOP
                    3'd1: case (m)                                      // LD (nn),SP
                        3'd0: begin addr = pc; rd = 1'b1; nz = din; npc = pc + 16'd1; end
                        3'd1: begin addr = pc; rd = 1'b1; nw = din; npc = pc + 16'd1; end
                        3'd2: begin addr = WZ; wr = 1'b1; dout = sp[7:0]; {nw, nz} = WZ + 16'd1; end
                        3'd3: begin addr = WZ; wr = 1'b1; dout = sp[15:8]; end
                        default: fetch = 1'b1;
                    endcase
                    3'd2: begin                                         // STOP
                        fetch = 1'b0; stop_now = 1'b1; nstop = 1'b1; nm = 3'd0;
                    end
                    default: begin                                      // JR e / JR cc,e
                        case (m)
                            3'd0: begin
                                addr = pc; rd = 1'b1; nz = din; npc = pc + 16'd1;
                                if (y != 3'd3 && !cond(y[1:0], f)) nm = 3'd2;  // not taken
                            end
                            3'd1: npc = pc + {{8{z[7]}}, z};
                            default: fetch = 1'b1;
                        endcase
                    end
                endcase
                3'd1: if (!q) begin                                     // LD rr,nn
                    case (m)
                        3'd0: begin addr = pc; rd = 1'b1; nz = din; npc = pc + 16'd1; end
                        3'd1: begin addr = pc; rd = 1'b1; nw = din; npc = pc + 16'd1; end
                        default: begin
                            fetch = 1'b1;
                            case (p)
                                2'd0: begin nR[0] = w; nR[1] = z; end
                                2'd1: begin nR[2] = w; nR[3] = z; end
                                2'd2: begin nR[4] = w; nR[5] = z; end
                                default: nsp = WZ;
                            endcase
                        end
                    endcase
                end else begin                                          // ADD HL,rr
                    case (m)
                        3'd0: ;
                        default: begin
                            logic [16:0] s;
                            logic [12:0] hs;
                            logic [15:0] rv;
                            fetch = 1'b1;
                            rv = rp_get(p);
                            s  = {1'b0, HL} + {1'b0, rv};
                            hs = {1'b0, HL[11:0]} + {1'b0, rv[11:0]};
                            {nR[4], nR[5]} = s[15:0];
                            nf = {FZ, 1'b0, hs[12], s[16]};
                        end
                    endcase
                end
                3'd2: case (m)                                          // LD (rr),A / LD A,(rr)
                    3'd0: begin
                        case (p)
                            2'd0: addr = BC;
                            2'd1: addr = DE;
                            default: addr = HL;
                        endcase
                        if (!q) begin wr = 1'b1; dout = R[7]; end
                        else    begin rd = 1'b1; nR[7] = din; end
                        if (p == 2'd2) {nR[4], nR[5]} = HL + 16'd1;
                        if (p == 2'd3) {nR[4], nR[5]} = HL - 16'd1;
                    end
                    default: fetch = 1'b1;
                endcase
                3'd3: case (m)                                          // INC rr / DEC rr
                    3'd0: begin
                        logic [15:0] v;
                        v = q ? rp_get(p) - 16'd1 : rp_get(p) + 16'd1;
                        case (p)
                            2'd0: {nR[0], nR[1]} = v;
                            2'd1: {nR[2], nR[3]} = v;
                            2'd2: {nR[4], nR[5]} = v;
                            default: nsp = v;
                        endcase
                    end
                    default: fetch = 1'b1;
                endcase
                3'd4, 3'd5: begin                                       // INC r / DEC r
                    logic [7:0] v, o;
                    if (y != 3'd6) begin
                        fetch = 1'b1;
                        v = dst_r;
                        o = (zz == 3'd4) ? v + 8'd1 : v - 8'd1;
                        nR[y] = o;
                        nf = {o == 8'h00, zz == 3'd5,
                              (zz == 3'd4) ? (v[3:0] == 4'hF) : (v[3:0] == 4'h0), FC};
                    end else begin
                        case (m)
                            3'd0: begin addr = HL; rd = 1'b1; nz = din; end
                            3'd1: begin
                                v = z;
                                o = (zz == 3'd4) ? v + 8'd1 : v - 8'd1;
                                addr = HL; wr = 1'b1; dout = o;
                                nf = {o == 8'h00, zz == 3'd5,
                                      (zz == 3'd4) ? (v[3:0] == 4'hF) : (v[3:0] == 4'h0), FC};
                            end
                            default: fetch = 1'b1;
                        endcase
                    end
                end
                3'd6: case (m)                                          // LD r,n / LD (HL),n
                    3'd0: begin
                        addr = pc; rd = 1'b1; nz = din; npc = pc + 16'd1;
                        if (y != 3'd6) nR[y] = din;
                    end
                    3'd1: begin
                        if (y == 3'd6) begin addr = HL; wr = 1'b1; dout = z; end
                        else fetch = 1'b1;
                    end
                    default: fetch = 1'b1;
                endcase
                default: begin                                          // accumulator ops
                    fetch = 1'b1;
                    case (y)
                        3'd0: begin nR[7] = {R[7][6:0], R[7][7]}; nf = {3'b000, R[7][7]}; end  // RLCA
                        3'd1: begin nR[7] = {R[7][0], R[7][7:1]}; nf = {3'b000, R[7][0]}; end  // RRCA
                        3'd2: begin nR[7] = {R[7][6:0], FC};      nf = {3'b000, R[7][7]}; end  // RLA
                        3'd3: begin nR[7] = {FC, R[7][7:1]};      nf = {3'b000, R[7][0]}; end  // RRA
                        3'd4: begin nR[7] = daa_v; nf = {daa_v == 8'h00, f[2], 1'b0, daa_c}; end
                        3'd5: begin nR[7] = ~R[7]; nf = {FZ, 1'b1, 1'b1, FC}; end              // CPL
                        3'd6: nf = {FZ, 3'b001};                                               // SCF
                        default: nf = {FZ, 2'b00, !FC};                                        // CCF
                    endcase
                end
            endcase

            2'd1: begin
                if (zz == 3'd6 && y == 3'd6) begin                      // HALT
                    fetch = 1'b1;
                end else if (y == 3'd6) begin                           // LD (HL),r
                    case (m)
                        3'd0: begin addr = HL; wr = 1'b1; dout = src_r; end
                        default: fetch = 1'b1;
                    endcase
                end else if (zz == 3'd6) begin                          // LD r,(HL)
                    case (m)
                        3'd0: begin addr = HL; rd = 1'b1; nR[y] = din; end
                        default: fetch = 1'b1;
                    endcase
                end else begin                                          // LD r,r'
                    fetch = 1'b1;
                    nR[y] = R[zz];
                end
            end

            2'd2: begin                                                 // ALU A,r / A,(HL)
                logic [11:0] o;
                if (zz != 3'd6) begin
                    fetch = 1'b1;
                    o = alu8(y, R[7], R[zz], FC);
                    nR[7] = o[11:4]; nf = o[3:0];
                end else begin
                    case (m)
                        3'd0: begin
                            addr = HL; rd = 1'b1;
                            o = alu8(y, R[7], din, FC);
                            nR[7] = o[11:4]; nf = o[3:0];
                        end
                        default: fetch = 1'b1;
                    endcase
                end
            end

            default: case (zz)                                          // x = 3
                3'd0: begin
                    if (!y[2]) begin                                    // RET cc
                        case (m)
                            3'd0: if (!cond(y[1:0], f)) nm = 3'd4;
                            3'd1: begin addr = sp; rd = 1'b1; nz = din; nsp = sp + 16'd1; end
                            3'd2: begin addr = sp; rd = 1'b1; nw = din; nsp = sp + 16'd1; end
                            3'd3: npc = WZ;
                            default: fetch = 1'b1;
                        endcase
                    end else if (y == 3'd4 || y == 3'd6) begin          // LDH (n),A / LDH A,(n)
                        case (m)
                            3'd0: begin addr = pc; rd = 1'b1; nz = din; npc = pc + 16'd1; end
                            3'd1: begin
                                addr = {8'hFF, z};
                                if (y == 3'd4) begin wr = 1'b1; dout = R[7]; end
                                else           begin rd = 1'b1; nR[7] = din; end
                            end
                            default: fetch = 1'b1;
                        endcase
                    end else if (y == 3'd5) begin                       // ADD SP,e
                        case (m)
                            3'd0: begin addr = pc; rd = 1'b1; nz = din; npc = pc + 16'd1; end
                            3'd1: ;
                            3'd2: begin nsp = sp_e; nf = {2'b00, sp_eh[4], sp_ec[8]}; end
                            default: fetch = 1'b1;
                        endcase
                    end else begin                                      // LD HL,SP+e
                        case (m)
                            3'd0: begin addr = pc; rd = 1'b1; nz = din; npc = pc + 16'd1; end
                            3'd1: begin {nR[4], nR[5]} = sp_e; nf = {2'b00, sp_eh[4], sp_ec[8]}; end
                            default: fetch = 1'b1;
                        endcase
                    end
                end
                3'd1: begin
                    if (!q) begin                                       // POP rr
                        case (m)
                            3'd0: begin addr = sp; rd = 1'b1; nz = din; nsp = sp + 16'd1; end
                            3'd1: begin addr = sp; rd = 1'b1; nw = din; nsp = sp + 16'd1; end
                            default: begin
                                fetch = 1'b1;
                                case (p)
                                    2'd0: begin nR[0] = w; nR[1] = z; end
                                    2'd1: begin nR[2] = w; nR[3] = z; end
                                    2'd2: begin nR[4] = w; nR[5] = z; end
                                    default: begin nR[7] = w; nf = z[7:4]; end
                                endcase
                            end
                        endcase
                    end else begin
                        case (p)
                            2'd0, 2'd1: case (m)                        // RET / RETI
                                3'd0: begin addr = sp; rd = 1'b1; nz = din; nsp = sp + 16'd1; end
                                3'd1: begin addr = sp; rd = 1'b1; nw = din; nsp = sp + 16'd1; end
                                3'd2: begin npc = WZ; if (p == 2'd1) nime = 1'b1; end
                                default: fetch = 1'b1;
                            endcase
                            2'd2: begin fetch = 1'b1; faddr = HL; end   // JP HL
                            default: case (m)                           // LD SP,HL
                                3'd0: nsp = HL;
                                default: fetch = 1'b1;
                            endcase
                        endcase
                    end
                end
                3'd2: begin
                    if (!y[2]) begin                                    // JP cc,nn
                        case (m)
                            3'd0: begin addr = pc; rd = 1'b1; nz = din; npc = pc + 16'd1; end
                            3'd1: begin
                                addr = pc; rd = 1'b1; nw = din; npc = pc + 16'd1;
                                if (!cond(y[1:0], f)) nm = 3'd3;
                            end
                            3'd2: npc = WZ;
                            default: fetch = 1'b1;
                        endcase
                    end else if (y == 3'd4 || y == 3'd6) begin          // LD (C),A / LD A,(C)
                        case (m)
                            3'd0: begin
                                addr = {8'hFF, R[1]};
                                if (y == 3'd4) begin wr = 1'b1; dout = R[7]; end
                                else           begin rd = 1'b1; nR[7] = din; end
                            end
                            default: fetch = 1'b1;
                        endcase
                    end else begin                                      // LD (nn),A / LD A,(nn)
                        case (m)
                            3'd0: begin addr = pc; rd = 1'b1; nz = din; npc = pc + 16'd1; end
                            3'd1: begin addr = pc; rd = 1'b1; nw = din; npc = pc + 16'd1; end
                            3'd2: begin
                                addr = WZ;
                                if (y == 3'd5) begin wr = 1'b1; dout = R[7]; end
                                else           begin rd = 1'b1; nR[7] = din; end
                            end
                            default: fetch = 1'b1;
                        endcase
                    end
                end
                3'd3: case (y)
                    3'd0: case (m)                                      // JP nn
                        3'd0: begin addr = pc; rd = 1'b1; nz = din; npc = pc + 16'd1; end
                        3'd1: begin addr = pc; rd = 1'b1; nw = din; npc = pc + 16'd1; end
                        3'd2: npc = WZ;
                        default: fetch = 1'b1;
                    endcase
                    3'd1: begin                                         // CB prefix: read op
                        addr = pc; rd = 1'b1; nir = din; npc = pc + 16'd1; ncb = 1'b1; nm = 3'd0;
                    end
                    3'd6: begin fetch = 1'b1; nime = 1'b0; ime_chk = 1'b0; end   // DI
                    3'd7: begin fetch = 1'b1; nime = 1'b1; end                   // EI
                    default: begin nlock = 1'b1; nm = 3'd0; end                  // illegal
                endcase
                3'd4: begin
                    if (!y[2]) begin                                    // CALL cc,nn
                        case (m)
                            3'd0: begin addr = pc; rd = 1'b1; nz = din; npc = pc + 16'd1; end
                            3'd1: begin
                                addr = pc; rd = 1'b1; nw = din; npc = pc + 16'd1;
                                if (!cond(y[1:0], f)) nm = 3'd5;
                            end
                            3'd2: nsp = sp - 16'd1;
                            3'd3: begin addr = sp; wr = 1'b1; dout = pc[15:8]; nsp = sp - 16'd1; end
                            3'd4: begin addr = sp; wr = 1'b1; dout = pc[7:0]; npc = WZ; end
                            default: fetch = 1'b1;
                        endcase
                    end else begin nlock = 1'b1; nm = 3'd0; end         // illegal
                end
                3'd5: begin
                    if (!q) begin                                       // PUSH rr
                        logic [15:0] v;
                        case (p)
                            2'd0: v = BC;
                            2'd1: v = DE;
                            2'd2: v = HL;
                            default: v = {R[7], f8};
                        endcase
                        case (m)
                            3'd0: nsp = sp - 16'd1;
                            3'd1: begin addr = sp; wr = 1'b1; dout = v[15:8]; nsp = sp - 16'd1; end
                            3'd2: begin addr = sp; wr = 1'b1; dout = v[7:0]; end
                            default: fetch = 1'b1;
                        endcase
                    end else if (p == 2'd0) begin                       // CALL nn
                        case (m)
                            3'd0: begin addr = pc; rd = 1'b1; nz = din; npc = pc + 16'd1; end
                            3'd1: begin addr = pc; rd = 1'b1; nw = din; npc = pc + 16'd1; end
                            3'd2: nsp = sp - 16'd1;
                            3'd3: begin addr = sp; wr = 1'b1; dout = pc[15:8]; nsp = sp - 16'd1; end
                            3'd4: begin addr = sp; wr = 1'b1; dout = pc[7:0]; npc = WZ; end
                            default: fetch = 1'b1;
                        endcase
                    end else begin nlock = 1'b1; nm = 3'd0; end         // illegal
                end
                3'd6: case (m)                                          // ALU A,n
                    3'd0: begin
                        logic [11:0] o;
                        addr = pc; rd = 1'b1; npc = pc + 16'd1;
                        o = alu8(y, R[7], din, FC);
                        nR[7] = o[11:4]; nf = o[3:0];
                    end
                    default: fetch = 1'b1;
                endcase
                default: case (m)                                       // RST
                    3'd0: nsp = sp - 16'd1;
                    3'd1: begin addr = sp; wr = 1'b1; dout = pc[15:8]; nsp = sp - 16'd1; end
                    3'd2: begin addr = sp; wr = 1'b1; dout = pc[7:0]; npc = {10'd0, y, 3'd0}; end
                    default: fetch = 1'b1;
                endcase
            endcase
            endcase
        end

        // ---------------- the fetch of the next opcode ----------------
        if (fetch) begin
            addr = faddr; rd = 1'b1;
            nir = din; ncb = 1'b0; nm = 3'd0;
            npc = faddr + 16'd1;
            if (ime_chk && ints != 5'd0) begin
                // interrupt: drop the opcode, keep PC, run the dispatch
                npc = faddr; nintr = 1'b1; nhalt = 1'b0;
            end else if (!cb && !intr && ir == 8'h76 && !halt_q) begin
                // this was HALT's fetch
                if (ints != 5'd0) npc = faddr;           // halt bug: no PC++
                else begin
                    nhalt = 1'b1; nir = ir; npc = faddr;  // halt; redo this fetch on wake
                end
            end
        end
    end

    assign fetching = fetch;
    assign int_ack  = mce ? ack : 5'd0;
    assign halted   = halt_q || stop_q;
    assign locked   = lock_q;

    // On waking from HALT/STOP the redone fetch must not re-enter HALT: ir is restored to the
    // opcode fetched then. While halted, ir keeps 0x76, so the fetch block above would see
    // "HALT's fetch" again; halt_q guards it (the wake cycle runs with halt_q still 1).

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            // state after the boot ROM (DMG): A=01 F=B0 BC=0013 DE=00D8 HL=014D SP=FFFE PC=0100
            R[0] <= 8'h00; R[1] <= 8'h13; R[2] <= 8'h00; R[3] <= 8'hD8;
            R[4] <= 8'h01; R[5] <= 8'h4D; R[6] <= 8'h00; R[7] <= 8'h01;
            f <= 4'hB; sp <= 16'hFFFE; pc <= 16'h0100;
            ir <= 8'h00; cb <= 1'b0; intr <= 1'b0; m <= 3'd0; z <= 8'h00; w <= 8'h00;
            ime <= 1'b0; halt_q <= 1'b0; stop_q <= 1'b0; lock_q <= 1'b0;
        end else if (st_ld) begin
            {ime, pc, sp, R[7], f} <= st_in[92:48];
            {R[0], R[1], R[2], R[3], R[4], R[5]} <= st_in[47:0];
            ir <= 8'h00; cb <= 1'b0; intr <= 1'b0; m <= 3'd0;
            halt_q <= 1'b0; stop_q <= 1'b0; lock_q <= 1'b0;
        end else if (mce) begin
            R <= nR; f <= nf; sp <= nsp; pc <= npc; ir <= nir; cb <= ncb; intr <= nintr;
            m <= nm; z <= nz; w <= nw; ime <= nime; halt_q <= nhalt; stop_q <= nstop;
            lock_q <= nlock;
        end
    end

    assign st_out = {halt_q, stop_q, lock_q, ime, pc, sp, R[7], f, R[0], R[1], R[2], R[3], R[4], R[5]};
endmodule
