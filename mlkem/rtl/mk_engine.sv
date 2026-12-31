// The ML-KEM engine: the sequencer, the 16 KB byte memory, the hash unit and the polynomial unit.
//
// A job (start: parameter set 0..2 = ML-KEM-512/768/1024, job J_*, det = take the seeds from the
// IN buffer) runs its microprogram (mk_prog.svh, from model/mk_isa.py) to END or to a CHK that
// fires; done then pulses with the status and the output length. An instruction is fetched (a
// clock), started, and the sequencer waits for its unit; JDET/JMP/CHK take a clock.
//
// The byte memory's port A belongs to the running instruction's unit (the hash unit while it
// absorbs or writes, the polynomial unit's unpacker and packer, COPY/CMP/SEL); port B to the
// packer's second write or compare, COPY's write, CMP/SEL's second read, and to the network side
// (n_*) whenever no job runs. Hash reads at 0x4000 and up go to the TRNG's raw byte buffer.
module mk_engine import mk_pkg::*; (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        start,
    input  logic [1:0]  ps,
    input  logic [2:0]  job,
    input  logic        det,
    output logic        busy,
    output logic        done,
    output logic [3:0]  status,
    output logic [11:0] out_len,
    input  logic        trng_ok,
    output logic [7:0]  tr_addr,
    input  logic [7:0]  tr_data,         // a clock after tr_addr
    // the network side's port (only while !busy)
    input  logic        n_we,
    input  logic [13:0] n_addr,
    input  logic [7:0]  n_wdata,
    output logic [7:0]  n_rdata          // a clock after n_addr
);
`include "mk_prog.svh"
    typedef enum logic [2:0] {E_IDLE, E_FETCH, E_EXEC, E_WAIT_H, E_WAIT_P, E_BYTES} est_t;
    est_t       st;
    logic [9:0] pc;
    ins_t       ir;
    logic       rdet, f_mod, f_diff;

    // ---- units ------------------------------------------------------------------------------------
    logic        h_start, h_done, hm_re, hm_we, s_valid, s_take;
    logic [14:0] hm_raddr, hm_waddr;
    logic [7:0]  hm_wdata, a_rdata, b_rdata;
    logic [23:0] s_data;
    mk_hash u_hash (
        .clk, .rst_n, .start (h_start), .mode (ir.md[1:0]), .a0 (ir.a0), .n0 (ir.n0), .a1 (ir.a1), .n1 (ir.n1),
        .lit (ir.lit), .nl (ir.nl), .a2 (ir.a2), .n2 (ir.n2), .done (h_done),
        .m_re (hm_re), .m_raddr (hm_raddr), .m_rdata (a_rdata), .m_we (hm_we), .m_waddr (hm_waddr), .m_wdata (hm_wdata),
        .s_valid, .s_data, .s_take
    );
    logic        p_start, p_done, set_mod, set_diff, pa_re, pa_we, pb_re, pb_we;
    logic [14:0] pa_addr, pb_addr;
    logic [7:0]  pa_wdata, pb_wdata;
    mk_poly u_poly (
        .clk, .rst_n, .start (p_start), .op (ir.op), .md (ir.md), .sa (ir.sa), .sb (ir.sb), .sd (ir.sd), .d (ir.d),
        .a0 (ir.a0), .a1 (ir.a1), .done (p_done), .set_mod, .set_diff,
        .s_valid, .s_data, .s_take,
        .pa_re, .pa_we, .pa_addr, .pa_wdata, .pa_rdata (a_rdata),
        .pb_re, .pb_we, .pb_addr, .pb_wdata, .pb_rdata (b_rdata)
    );

    // ---- COPY / CMP / SEL ---------------------------------------------------------------------------
    logic [11:0] bi;                     // bytes issued
    logic        bph;                    // SEL: 0 read both, 1 write the chosen one
    logic        bv;                     // a read is out (its data comes this clock)
    logic [11:0] bvi;
    logic [7:0]  bsel;
    wire         b_last = bi == ir.n0;

    // ---- the byte memory ------------------------------------------------------------------------------
    logic        a_we, b_we;
    logic [14:0] a_addr, b_addr;
    logic [7:0]  a_wdata, b_wdata, ma_q;
    always_comb begin
        a_we = 1'b0; a_addr = '0; a_wdata = '0;
        b_we = 1'b0; b_addr = '0; b_wdata = '0;
        case (st)
            E_WAIT_H: begin
                a_we = hm_we; a_addr = hm_we ? hm_waddr : hm_raddr; a_wdata = hm_wdata;
            end
            E_WAIT_P: begin
                a_we = pa_we; a_addr = pa_addr; a_wdata = pa_wdata;
                b_we = pb_we; b_addr = pb_addr; b_wdata = pb_wdata;
            end
            E_BYTES: begin
                case (ir.op)
                    OP_COPY: begin
                        a_addr = ir.a0 + 15'(bi);
                        b_we = bv; b_addr = ir.a1 + 15'(bvi); b_wdata = a_rdata;
                    end
                    OP_CMP: begin
                        a_addr = ir.a0 + 15'(bi); b_addr = ir.a1 + 15'(bi);
                    end
                    default: begin       // SEL
                        a_we = bph; a_addr = bph ? ir.a2 + 15'(bvi) : ir.a0 + 15'(bi); a_wdata = bsel;
                        b_addr = ir.a1 + 15'(bi);
                    end
                endcase
            end
            E_IDLE: begin
                b_we = n_we; b_addr = {1'b0, n_addr}; b_wdata = n_wdata;
            end
            default: ;
        endcase
    end
    logic [7:0] mb_q;
    mk_sram #(.W (8), .D (16384)) u_mem (
        .clk, .we_a (a_we && !a_addr[14]), .addr_a (a_addr[13:0]), .din_a (a_wdata), .dout_a (ma_q),
        .we_b (b_we), .addr_b (b_addr[13:0]), .din_b (b_wdata), .dout_b (mb_q)
    );
    logic a_tr;
    always_ff @(posedge clk) a_tr <= a_addr[14];
    assign tr_addr = a_addr[7:0];
    assign a_rdata = a_tr ? tr_data : ma_q;
    assign b_rdata = mb_q;
    assign n_rdata = mb_q;

    // ---- the sequencer ---------------------------------------------------------------------------------
    assign busy = st != E_IDLE;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= E_IDLE; pc <= '0; ir <= '0; rdet <= 1'b0; f_mod <= 1'b0; f_diff <= 1'b0;
            done <= 1'b0; status <= '0; out_len <= '0; h_start <= 1'b0; p_start <= 1'b0;
            bi <= '0; bph <= 1'b0; bv <= 1'b0; bvi <= '0;
        end else begin
            done <= 1'b0; h_start <= 1'b0; p_start <= 1'b0;
            if (set_mod) f_mod <= 1'b1;
            if (set_diff) f_diff <= 1'b1;
            case (st)
                E_IDLE: if (start) begin
                    pc <= mk_entry(ps, job); rdet <= det; f_mod <= 1'b0; f_diff <= 1'b0;
                    st <= E_FETCH;
                end
                E_FETCH: begin
                    ir <= mk_prog(pc);
                    pc <= pc + 1'b1;
                    st <= E_EXEC;
                end
                E_EXEC: begin
                    st <= E_FETCH;
                    case (ir.op)
                        OP_END: begin st <= E_IDLE; done <= 1'b1; status <= ST_OK; out_len <= ir.n0; end
                        OP_HASH: begin h_start <= 1'b1; st <= E_WAIT_H; end
                        OP_COPY, OP_CMP, OP_SEL: begin
                            bi <= '0; bph <= 1'b0; bv <= 1'b0; st <= E_BYTES;
                            if (ir.op == OP_CMP) f_diff <= 1'b0;
                        end
                        OP_JDET: if (rdet) pc <= ir.a0[9:0];
                        OP_JMP:  pc <= ir.a0[9:0];
                        OP_CHK: if ((ir.md[F_MOD] && f_mod) || (ir.md[F_DIFF] && f_diff) || (ir.md[F_TRNG] && !trng_ok)) begin
                            st <= E_IDLE; done <= 1'b1; status <= ir.lit[3:0]; out_len <= '0;
                        end
                        default: begin p_start <= 1'b1; st <= E_WAIT_P; end
                    endcase
                end
                E_WAIT_H: if (h_done) st <= E_FETCH;
                E_WAIT_P: if (p_done) st <= E_FETCH;
                default: begin           // E_BYTES
                    case (ir.op)
                        OP_COPY: begin
                            bv <= !b_last; bvi <= bi;
                            if (!b_last) bi <= bi + 1'b1;
                            else if (!bv) st <= E_FETCH;
                        end
                        OP_CMP: begin
                            bv <= !b_last;
                            if (bv && a_rdata != b_rdata) f_diff <= 1'b1;
                            if (!b_last) bi <= bi + 1'b1;
                            else if (!bv) st <= E_FETCH;
                        end
                        default: begin   // SEL: both bytes read, then the chosen one written
                            if (!bph) begin
                                if (b_last) st <= E_FETCH;
                                else begin bph <= 1'b1; bvi <= bi; bi <= bi + 1'b1; end
                            end else begin
                                bph <= 1'b0;
                            end
                        end
                    endcase
                end
            endcase
        end
    end
    // SEL's choice: the data of the reads made in the read phase arrive in the write phase
    assign bsel = f_diff ? b_rdata : a_rdata;
endmodule
