// One lane of the GPU: the registers of its thread in each of the 8 warps, a copy of the
// constant memory, and the arithmetic. All 16 lanes get the same control from gp_core; only
// the data differ. Pipeline (clock numbers from the pass's issue clock P0):
//   P1  register file addresses in (block RAM, read on the clock edge)
//   P2  register values out -> a, b
//   P3  ALU, branch condition (a == 0), pixel colour, constant memory address a + imm,
//       multiply starts (64-bit signed product over P3..P5)
//   P6  pick the result: ALU / product >> sh / constant memory / special register
//   P7  write the register file (if this lane's thread is active)
// A warp issues every 8 clocks, so its next instruction reads the registers (P1 of the next
// pass = clock 9) after this one wrote them (clock 7): no forwarding.
module gp_lane
    import gp_pkg::*;
#(
    parameter int    LANE      = 0,
    parameter string CMEM_INIT = ""
)(
    input  logic        clk,
    // P1
    input  logic [6:0]  ra1, ra2,              // {warp, register}
    // P3 (registered by gp_core at the end of P2)
    input  logic [3:0]  fn,
    input  logic        use_imm,
    input  logic [31:0] imm,
    output logic        cond,                  // P4: a == 0
    output logic [11:0] color,                 // P4: a[11:0]
    // P6
    input  logic [1:0]  rsel,
    input  logic [4:0]  sh,
    input  logic [31:0] spr,                   // special register (x: block x, lane added here)
    input  logic        spr_lane,
    // P7
    input  logic        we,
    input  logic [6:0]  wa,
    // constant memory writes from the loader (all lanes at once)
    input  logic        cw,
    input  logic [9:0]  cwa,
    input  logic [31:0] cwd
);
    // ---- register file: two copies for two reads a clock -------------------------------
    logic [31:0] rf1 [128];
    logic [31:0] rf2 [128];
    logic [31:0] q1, q2, wd;
    initial for (int i = 0; i < 128; i++) begin rf1[i] = '0; rf2[i] = '0; end
    always_ff @(posedge clk) begin
        if (we) begin rf1[wa] <= wd; rf2[wa] <= wd; end
        q1 <= rf1[ra1];
        q2 <= rf2[ra2];
    end

    // ---- constant memory ---------------------------------------------------------------------
    logic [31:0] cm [CMEM];
    initial begin
        for (int i = 0; i < CMEM; i++) cm[i] = '0;
        if (CMEM_INIT != "") $readmemh(CMEM_INIT, cm);
    end

    // ---- P2 -> P3 ----------------------------------------------------------------------------
    logic [31:0] a, b;
    always_ff @(posedge clk) begin
        a <= q1;
        b <= q2;
    end

    // ---- P3 ----------------------------------------------------------------------------------
    logic [31:0] bo, alu;
    logic [4:0]  shamt;
    assign bo    = use_imm ? imm : b;
    assign shamt = bo[4:0];
    always_comb begin
        case (fn)
            F_ADD:   alu = a + bo;
            F_SUB:   alu = a - bo;
            F_AND:   alu = a & bo;
            F_OR:    alu = a | bo;
            F_XOR:   alu = a ^ bo;
            F_SLL:   alu = a << shamt;
            F_SRL:   alu = a >> shamt;
            F_SRA:   alu = $unsigned($signed(a) >>> shamt);
            F_SLT:   alu = {31'd0, $signed(a) < $signed(bo)};
            F_SLTU:  alu = {31'd0, a < bo};
            F_MIN:   alu = ($signed(a) < $signed(bo)) ? a : bo;
            F_MAX:   alu = ($signed(a) < $signed(bo)) ? bo : a;
            F_SEQ:   alu = {31'd0, a == bo};
            default: alu = bo;                  // F_PASS (lui)
        endcase
    end
    logic [9:0]  cra;
    logic [31:0] cq;
    assign cra = a[9:0] + imm[9:0];
    always_ff @(posedge clk) begin
        if (cw) cm[cwa] <= cwd;
        cq <= cm[cra];                          // P4
    end

    logic [31:0] r4, r5, r6, c5, c6;
    logic signed [63:0] m4, m5, m6;
    always_ff @(posedge clk) begin
        cond  <= a == '0;
        color <= a[11:0];
        r4 <= alu;  r5 <= r4;  r6 <= r5;
        c5 <= cq;   c6 <= c5;
        m4 <= $signed(a) * $signed(b);
        m5 <= m4;
        m6 <= m5;
    end

    // ---- P6: result, P7: write -------------------------------------------------------------
    logic [63:0] msh;
    assign msh = $unsigned(m6 >>> sh);
    always_ff @(posedge clk) begin
        case (rsel)
            RS_ALU:  wd <= r6;
            RS_MUL:  wd <= msh[31:0];
            RS_LD:   wd <= c6;
            default: wd <= spr + (spr_lane ? 32'(LANE) : 32'd0);
        endcase
    end
endmodule
