// ML-KEM engine constants and the microinstruction's fields (model/mk_isa.py is the source; gen.py
// writes the ROM in mk_prog.svh with the same layout, bit 0 = op's lowest bit).
package mk_pkg;
    localparam int Q = 3329;

    // opcodes (mk_isa.py)
    localparam logic [4:0] OP_END = 5'd0, OP_HASH = 5'd1, OP_CBD = 5'd2, OP_MACA = 5'd3, OP_MAC = 5'd4,
                           OP_NTT = 5'd5, OP_INTT = 5'd6, OP_ADD = 5'd7, OP_SUB = 5'd8, OP_UNPACK = 5'd9,
                           OP_PACK = 5'd10, OP_COPY = 5'd11, OP_CMP = 5'd12, OP_SEL = 5'd13, OP_JDET = 5'd14,
                           OP_JMP = 5'd15, OP_CHK = 5'd16;
    // HASH modes
    localparam logic [1:0] H_SHA3_256 = 2'd0, H_SHA3_512 = 2'd1, H_SHAKE128 = 2'd2, H_SHAKE256 = 2'd3;
    // UNPACK modes, PACK and CHK flag bits
    localparam logic [7:0] U_RAW = 8'd0, U_DEC = 8'd1, U_MSG = 8'd2;
    localparam int P_COMP = 0, P_DUAL = 1, P_CMP = 2;
    localparam int F_MOD = 0, F_DIFF = 1, F_TRNG = 2;
    // job status (the reply's status byte)
    localparam logic [3:0] ST_OK = 4'd0, ST_EK_BAD = 4'd1, ST_DK_BAD = 4'd2, ST_TESTMODE = 4'd3,
                           ST_BADREQ = 4'd4, ST_NOKEY = 4'd5, ST_TRNG = 4'd6, ST_BENCH = 4'd7,
                           ST_MISMATCH = 4'd8;
    // jobs (the programs of each parameter set)
    localparam logic [2:0] J_KEYGEN = 3'd0, J_ENC = 3'd1, J_ENC_KEY = 3'd2, J_DEC = 3'd3, J_DEC_OUT = 3'd4,
                           J_LOAD = 3'd5;

    typedef struct packed {
        logic        pad;
        logic [3:0]  d;      // bits a coefficient (UNPACK/PACK), eta (CBD)
        logic [1:0]  nl;     // literal bytes after the segments (HASH)
        logic [15:0] lit;    // first literal byte in [15:8] when there are two
        logic [7:0]  n2;     // HASH: output bytes (0: a stream for the next CBD/MACA)
        logic [14:0] a2;     // HASH output, SEL destination
        logic [11:0] n1;
        logic [14:0] a1;     // second segment / second address
        logic [11:0] n0;     // byte count (HASH segment, COPY, CMP, SEL; END: the output length)
        logic [14:0] a0;     // first segment / address; JDET, JMP: the target
        logic [4:0]  sd;     // destination slot
        logic [4:0]  sb;
        logic [4:0]  sa;
        logic [7:0]  md;     // mode / flags
        logic [4:0]  op;
    } ins_t;
endpackage
