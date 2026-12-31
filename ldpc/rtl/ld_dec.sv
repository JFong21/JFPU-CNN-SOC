// The LDPC decoder: layered offset min-sum over 81 lanes (one layer's 81 checks side by side),
// one block of the base matrix a clock. Bit exact with ldpc/model/ld_model.py decode().
//
// Memories (all distributed RAM, read without a clock):
//   APP   two banks x 24 block columns x 81 lanes x 9 bits. The loader (ld_in) fills one bank
//         while this decodes the other. Blocks are kept rotated (ld_tables.svh, gen.py): a
//         layer reads a block, rotates it by the table's relative shift with the one rotator,
//         and writes it back as it is.
//   RAW   two banks x 20 information blocks x 81 bits: the channel's hard decisions (for the
//         "damaged" picture and the error counts)
//   R     12 layers x 81 checks: each check's messages, compressed (m1', m2', idx, the 20 signs
//         of its Q values, their xor)
//   QF    20 x 81 lanes: one layer's Q values (and their APP's old sign) between the passes
//
// A layer is two passes over its d blocks:
//   A  read APP, rotate, Q = sat(APP - R_old), running min1/min2/idx/sign per lane, Q to QF.
//      At the end the offset is taken off and the new compressed messages go to R.
//   B  read QF, APP = Q + R_new, write APP back, note sign changes and each check's parity.
// pipeline A: issue k -> a1 (edge table) -> a2 (APP read + rotate) -> accumulate
// pipeline B: issue k -> b1 (edge table) -> b2 (QF read + new APP) -> write
// A layer takes 2 d + 7 clocks; pass B finishes its writes before the next layer reads.
//
// The decoder stops after an iteration with no hard decision changed and every check even
// (H x = 0, see ld_model.py), or after maxit iterations. Then it unloads the information
// blocks, rotated back to bit z in lane z, one a clock (uo_*), and pulses done.
module ld_dec import ld_pkg::*; (
    input  logic             clk,
    input  logic             rst_n,
    // a job: a full bank (start, held until taken)
    input  logic             start,
    input  logic             s_bank,
    input  logic [1:0]       s_rate,
    input  logic [6:0]       s_maxit,       // 1..64
    output logic             taken,         // (a pulse: the job started)
    // the loader's write port (the bank not being decoded)
    input  logic             lw_en,
    input  logic             lw_bank,
    input  logic [4:0]       lw_col,
    input  logic [Z*AB-1:0]  lw_app,
    input  logic [Z-1:0]     lw_raw,
    // unloading: the information blocks
    output logic             uo_we,
    output logic [4:0]       uo_col,
    output logic [Z-1:0]     uo_dec,
    output logic [Z-1:0]     uo_raw,
    // the end of a job
    output logic             done,          // (a pulse, after the last uo_we)
    output logic             d_bank,
    output logic [6:0]       d_iters,
    output logic             d_conv,
    output logic [19:0]      d_cycles,
    output logic             busy
);
`include "ld_tables.svh"

    localparam int SW = 2 * RB + 5 + DMAX + 1;          // compressed messages of one check
    localparam int QW = QB + 1;                          // a QF lane: Q and the old sign

    // ---- memories ------------------------------------------------------------------------------
    logic [Z*AB-1:0] app0 [NB];
    logic [Z*AB-1:0] app1 [NB];
    logic [Z-1:0]    raw0 [KBMAX];
    logic [Z-1:0]    raw1 [KBMAX];
    logic [Z*SW-1:0] rmem [12];
    logic [Z*QW-1:0] qf   [DMAX];

    // ---- state ---------------------------------------------------------------------------------
    typedef enum logic [2:0] {S_IDLE, S_LAY, S_PA, S_PAF, S_PB, S_UNL, S_FIN} st_t;
    st_t        st;
    logic       bank;
    logic [1:0] rate;
    logic [6:0] maxit, it;               // it: iterations finished
    logic [3:0] lay;
    logic [8:0] e0;                      // the layer's first edge
    logic [4:0] d;                       // its blocks
    logic [4:0] k;                       // issue index
    logic       issuing;
    logic       first_it, changed, odd;
    logic [19:0] cyc;

    // decoder APP write (pass B)
    logic             dw_en;
    logic [4:0]       dw_col;
    logic [Z*AB-1:0]  dw_data;

    // ---- APP and RAW banks: one write port each (the loader and the decoder never share a bank)
    wire dw0 = dw_en && !bank, dw1 = dw_en && bank;
    wire lw0 = lw_en && !lw_bank, lw1 = lw_en && lw_bank;
    always_ff @(posedge clk) begin
        if (dw0 || lw0) app0[dw0 ? dw_col : lw_col] <= dw0 ? dw_data : lw_app;
        if (dw1 || lw1) app1[dw1 ? dw_col : lw_col] <= dw1 ? dw_data : lw_app;
        if (lw0 && lw_col < 5'(KBMAX)) raw0[lw_col] <= lw_raw;
        if (lw1 && lw_col < 5'(KBMAX)) raw1[lw_col] <= lw_raw;
    end

    // ---- the read side: APP read + rotate (pass A stage a1, or unloading) ------------------------
    logic             a1_v, a1_last;
    logic [4:0]       a1_k, a1_col;
    logic [6:0]       a1_rel;
    logic             u1_v;
    logic [4:0]       u1_col;
    logic [6:0]       u1_rot;
    logic [4:0]       rd_col;
    logic [6:0]       rd_r;
    logic [Z*AB-1:0]  rd_data, rot_data;
    assign rd_col  = (st == S_UNL) ? u1_col : a1_col;
    assign rd_r    = (st == S_UNL) ? u1_rot : a1_rel;
    assign rd_data = bank ? app1[rd_col] : app0[rd_col];
    ld_rot #(.Z (Z), .W (AB)) u_rot (.in (rd_data), .r (rd_r), .out (rot_data));
    logic [Z-1:0] rot_signs;
    always_comb for (int z = 0; z < Z; z++) rot_signs[z] = rot_data[z*AB + AB - 1];

    // ---- the edge table at the issue index -----------------------------------------------------
    logic [18:0] edge_w;
    assign edge_w = ld_edge(e0 + 9'(k));
    wire [4:0] e_col  = edge_w[18:14];
    wire [6:0] e_relf = edge_w[13:7];
    wire [6:0] e_rel  = edge_w[6:0];

    // ---- per-lane registers ------------------------------------------------------------------------
    // old messages of the layer (from R), the running accumulation (pass A; with the offset taken
    // off they are the new messages pass B uses), the parity of pass B
    logic [Z*RB-1:0]   o_m1, o_m2, c_m1, c_m2;
    logic [Z*5-1:0]    o_idx, c_idx;
    logic [Z*DMAX-1:0] o_sg, c_sg;
    logic [Z-1:0]      o_prod, c_prod;
    logic [Z-1:0]      c_par;

    // pass A, stage a2 (rotated APP, registered)
    logic             a2_v, a2_last;
    logic [4:0]       a2_k;
    logic [Z*AB-1:0]  a2_app;
    // pass B
    logic             b1_v, b1_last;
    logic [4:0]       b1_k, b1_col;
    logic             b2_v, b2_last;
    logic [Z-1:0]     b2_new, b2_old;

    // the R memory word of this layer (read at S_LAY)
    logic [Z*SW-1:0] rword, wword;
    assign rword = rmem[lay];
    always_comb begin
        for (int z = 0; z < Z; z++)
            wword[z*SW +: SW] = {offs(c_m1[z*RB +: RB]), offs(c_m2[z*RB +: RB]), c_idx[z*5 +: 5],
                                 c_sg[z*DMAX +: DMAX], c_prod[z]};
    end

    // pass A arithmetic on stage a2
    // (and the accumulators' next values, the QF word, the R word loaded, the offset values)
    logic [Z*QW-1:0]   qwr;
    logic [Z*RB-1:0]   n_m1, n_m2, f_m1, f_m2;
    logic [Z*5-1:0]    n_idx;
    logic [Z*DMAX-1:0] n_sg;
    logic [Z-1:0]      n_prod;
    logic [Z*RB-1:0]   l_m1, l_m2;
    logic [Z*5-1:0]    l_idx;
    logic [Z*DMAX-1:0] l_sg;
    logic [Z-1:0]      l_prod;
    always_comb begin
        for (int z = 0; z < Z; z++) begin
            logic [RB-1:0] om, m1, m2, qm;
            logic signed [AB:0] diff, ro;
            logic signed [QB-1:0] qa;
            logic s;
            om   = (a2_k == o_idx[z*5 +: 5]) ? o_m2[z*RB +: RB] : o_m1[z*RB +: RB];
            ro   = (o_sg[z*DMAX + int'(a2_k)] ^ o_prod[z]) ? -(AB+1)'(om) : (AB+1)'(om);
            diff = (AB+1)'($signed(a2_app[z*AB +: AB])) - ro;
            qa   = sat_q(diff);
            qm   = magcap(qa);
            s    = qa[QB-1];
            qwr[z*QW +: QW] = {qa, a2_app[z*AB + AB - 1]};
            m1 = c_m1[z*RB +: RB]; m2 = c_m2[z*RB +: RB];
            n_sg[z*DMAX +: DMAX] = c_sg[z*DMAX +: DMAX];
            n_sg[z*DMAX + int'(a2_k)] = s;
            if (a2_k == '0) begin
                n_m1[z*RB +: RB] = qm; n_m2[z*RB +: RB] = RB'(RM); n_idx[z*5 +: 5] = '0; n_prod[z] = s;
            end else begin
                n_prod[z] = c_prod[z] ^ s;
                n_idx[z*5 +: 5] = c_idx[z*5 +: 5];
                n_m1[z*RB +: RB] = m1; n_m2[z*RB +: RB] = m2;
                if (qm < m1) begin
                    n_m2[z*RB +: RB] = m1; n_m1[z*RB +: RB] = qm; n_idx[z*5 +: 5] = a2_k;
                end else if (qm < m2) n_m2[z*RB +: RB] = qm;
            end
            f_m1[z*RB +: RB] = offs(m1);
            f_m2[z*RB +: RB] = offs(m2);
            {l_m1[z*RB +: RB], l_m2[z*RB +: RB], l_idx[z*5 +: 5], l_sg[z*DMAX +: DMAX], l_prod[z]} =
                first_it ? '0 : rword[z*SW +: SW];
        end
    end

    // pass B arithmetic on stage b1 (QF read)
    logic [Z*QW-1:0] qrd;
    logic [Z*AB-1:0] bnew;
    logic [Z-1:0]    bnew_s, bold_s;
    assign qrd = qf[b1_k];
    always_comb begin
        for (int z = 0; z < Z; z++) begin
            logic signed [QB-1:0] q;
            logic [RB-1:0] m;
            logic signed [QB:0] r, s;
            q = qrd[z*QW + 1 +: QB];
            m = (b1_k == c_idx[z*5 +: 5]) ? c_m2[z*RB +: RB] : c_m1[z*RB +: RB];
            r = (q[QB-1] ^ c_prod[z]) ? -(QB+1)'(m) : (QB+1)'(m);
            s = (QB+1)'(q) + r;
            bnew[z*AB +: AB] = sat_a(s);
            bnew_s[z] = s[QB];
            bold_s[z] = qrd[z*QW];
        end
    end

    // ---- the controller ------------------------------------------------------------------------
    wire [13:0] lw = ld_layer(rate, lay);
    wire last_lay  = lay == ld_mb(rate) - 4'd1;
    assign busy = st != S_IDLE;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; bank <= 1'b0; rate <= '0; maxit <= 7'd1; it <= '0; lay <= '0; e0 <= '0; d <= '0;
            k <= '0; issuing <= 1'b0; first_it <= 1'b0; changed <= 1'b0; odd <= 1'b0; cyc <= '0;
            taken <= 1'b0; done <= 1'b0; d_bank <= 1'b0; d_iters <= '0; d_conv <= 1'b0; d_cycles <= '0;
            a1_v <= 1'b0; a1_last <= 1'b0; a1_k <= '0; a1_col <= '0; a1_rel <= '0;
            a2_v <= 1'b0; a2_last <= 1'b0; a2_k <= '0; a2_app <= '0;
            b1_v <= 1'b0; b1_last <= 1'b0; b1_k <= '0; b1_col <= '0;
            b2_v <= 1'b0; b2_last <= 1'b0; b2_new <= '0; b2_old <= '0;
            dw_en <= 1'b0; dw_col <= '0; dw_data <= '0;
            u1_v <= 1'b0; u1_col <= '0; u1_rot <= '0;
            uo_we <= 1'b0; uo_col <= '0; uo_dec <= '0; uo_raw <= '0;
            c_par <= '0;
            o_m1 <= '0; o_m2 <= '0; o_idx <= '0; o_sg <= '0; o_prod <= '0;
            c_m1 <= '0; c_m2 <= '0; c_idx <= '0; c_sg <= '0; c_prod <= '0;
        end else begin
            taken <= 1'b0; done <= 1'b0; dw_en <= 1'b0; uo_we <= 1'b0;
            if (st != S_IDLE) cyc <= cyc + 1'b1;

            // pass A pipeline: a1 <- issue, a2 <- a1
            a1_v <= 1'b0; a2_v <= a1_v; a2_last <= a1_last; a2_k <= a1_k; a2_app <= rot_data;
            // pass B pipeline
            b1_v <= 1'b0; b2_v <= b1_v; b2_last <= b1_last;
            u1_v <= 1'b0;

            case (st)
                S_IDLE: if (start) begin
                    taken <= 1'b1; bank <= s_bank; rate <= s_rate; maxit <= s_maxit; it <= '0; lay <= '0;
                    first_it <= 1'b1; changed <= 1'b0; odd <= 1'b0; cyc <= '0; st <= S_LAY;
                end
                S_LAY: begin
                    // the layer's old messages (none in the first iteration)
                    o_m1 <= l_m1; o_m2 <= l_m2; o_idx <= l_idx; o_sg <= l_sg; o_prod <= l_prod;
                    e0 <= lw[13:5]; d <= lw[4:0]; k <= '0; issuing <= 1'b1; st <= S_PA;
                end
                S_PA: begin
                    if (issuing) begin
                        a1_v <= 1'b1; a1_k <= k; a1_col <= e_col; a1_rel <= first_it ? e_relf : e_rel;
                        a1_last <= k == d - 1'b1;
                        if (k == d - 1'b1) issuing <= 1'b0;
                        k <= k + 1'b1;
                    end
                    if (a2_v) begin
                        c_m1 <= n_m1; c_m2 <= n_m2; c_idx <= n_idx; c_sg <= n_sg; c_prod <= n_prod;
                        if (a2_last) st <= S_PAF;
                    end
                end
                S_PAF: begin
                    // the offset; the new messages to R
                    c_m1 <= f_m1; c_m2 <= f_m2;
                    k <= '0; issuing <= 1'b1; c_par <= '0; st <= S_PB;
                end
                S_PB: begin
                    if (issuing) begin
                        b1_v <= 1'b1; b1_k <= k; b1_col <= e_col; b1_last <= k == d - 1'b1;
                        if (k == d - 1'b1) issuing <= 1'b0;
                        k <= k + 1'b1;
                    end
                    if (b1_v) begin
                        dw_en <= 1'b1; dw_col <= b1_col; dw_data <= bnew;
                        b2_new <= bnew_s; b2_old <= bold_s;
                    end
                    if (b2_v) begin
                        if (b2_new != b2_old) changed <= 1'b1;
                        c_par <= c_par ^ b2_new;
                        if (b2_last) begin
                            if ((c_par ^ b2_new) != '0) odd <= 1'b1;
                            if (!last_lay) begin
                                lay <= lay + 1'b1; st <= S_LAY;
                            end else begin
                                // the end of an iteration
                                automatic logic ok = !changed && (b2_new == b2_old) && !odd &&
                                                     ((c_par ^ b2_new) == '0);
                                it <= it + 1'b1; lay <= '0; first_it <= 1'b0;
                                if (ok || it + 1'b1 == maxit) begin
                                    d_conv <= ok; k <= '0; issuing <= 1'b1; st <= S_UNL;
                                end else begin
                                    changed <= 1'b0; odd <= 1'b0; st <= S_LAY;
                                end
                            end
                        end
                    end
                end
                S_UNL: begin
                    if (issuing) begin
                        u1_v <= 1'b1; u1_col <= k; u1_rot <= ld_unload(rate, k);
                        if (k == ld_kb(rate) - 1'b1) issuing <= 1'b0;
                        k <= k + 1'b1;
                    end
                    if (u1_v) begin
                        uo_we <= 1'b1; uo_col <= u1_col; uo_raw <= bank ? raw1[u1_col] : raw0[u1_col];
                        uo_dec <= rot_signs;
                        if (u1_col == ld_kb(rate) - 1'b1) st <= S_FIN;
                    end
                end
                S_FIN: begin
                    done <= 1'b1; d_bank <= bank; d_iters <= it; d_cycles <= cyc; st <= S_IDLE;
                end
                default: st <= S_IDLE;
            endcase
        end
    end

    // the QF write (pass A stage a2): Q and the old sign of the APP it came from
    always_ff @(posedge clk) begin
        if (st == S_PAF) rmem[lay] <= wword;
        if (st == S_PA && a2_v)
            qf[a2_k] <= qwr;
    end
endmodule
