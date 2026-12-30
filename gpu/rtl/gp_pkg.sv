// Constants of the GPU (gpu/model/gp_isa.py is the source; keep the two the same).
package gp_pkg;
    localparam int NL    = 16;            // lanes = threads per warp
    localparam int NW    = 8;             // warp slots, one issue clock each (8-clock barrel)
    localparam int NREG  = 16;            // registers per thread (r0 reads 0)
    localparam int IMEM  = 2048;          // instruction words
    localparam int CMEM  = 1024;          // constant memory words (a copy in every lane)
    localparam int DEPTH = 16;            // divergence stack entries per warp
    localparam int PCW   = 11;
    localparam int RPCW  = 12;            // reconvergence pc: one more bit for "none"
    localparam logic [RPCW-1:0] RPC_NONE = 12'h800;

    // opcodes
    localparam logic [5:0] OP_ADD = 6'h00, OP_SUB = 6'h01, OP_AND = 6'h02, OP_OR = 6'h03, OP_XOR = 6'h04,
                           OP_SLL = 6'h05, OP_SRL = 6'h06, OP_SRA = 6'h07, OP_SLT = 6'h08, OP_SLTU = 6'h09,
                           OP_MIN = 6'h0A, OP_MAX = 6'h0B, OP_MUL = 6'h0C, OP_SEQ = 6'h0D,
                           OP_ADDI = 6'h10, OP_ANDI = 6'h11, OP_ORI = 6'h12, OP_XORI = 6'h13,
                           OP_SLLI = 6'h14, OP_SRLI = 6'h15, OP_SRAI = 6'h16, OP_SLTI = 6'h17,
                           OP_LUI = 6'h1C, OP_LD = 6'h1D, OP_SPR = 6'h1E, OP_PIX = 6'h1F,
                           OP_BZ = 6'h20, OP_BNZ = 6'h21, OP_EXIT = 6'h22;

    // lane ALU functions (the low 4 opcode bits of R and I ops, plus PASS for lui)
    localparam logic [3:0] F_ADD = 4'h0, F_SUB = 4'h1, F_AND = 4'h2, F_OR = 4'h3, F_XOR = 4'h4,
                           F_SLL = 4'h5, F_SRL = 4'h6, F_SRA = 4'h7, F_SLT = 4'h8, F_SLTU = 4'h9,
                           F_MIN = 4'hA, F_MAX = 4'hB, F_SEQ = 4'hD, F_PASS = 4'hF;
    // result select
    localparam logic [1:0] RS_ALU = 2'd0, RS_MUL = 2'd1, RS_LD = 2'd2, RS_SPR = 2'd3;

    // a divergence stack entry
    typedef struct packed {
        logic [PCW-1:0]  pc;
        logic [NL-1:0]   mask;
        logic [RPCW-1:0] rpc;
    } sent_t;
    // branch facts that don't depend on its outcome (gp_simt_pre -> gp_simt)
    typedef struct packed {
        logic [PCW-1:0] npc;
        logic           needx, nlive, tlive, fits;
        logic [4:0]     sp_push;
    } gp_simt_pre_t;
endpackage
