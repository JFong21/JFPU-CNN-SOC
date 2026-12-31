// The N-body engine: star memories, the j stream, P force pipelines and the update unit
// (gx_model.Sim.step; docs/learn/87).
//
// Memories (block RAM, two ports, data two clocks after the address):
//   jpos[2]  the 18-bit positions x >> 14 (54 bits), double-buffered: the pipelines read bank
//            `cur` for a whole step, the update writes the step's new positions into the other;
//            the banks swap at the step's end. Stars at or past n aren't stepped, so both banks
//            must hold their position: a load writes both, and setting n copies the current bank
//            into the other (NMAX + 2 clocks), since stars that were stepped are current only there
//   jms      mass and colour (18 bits)
//   state    the 14 fraction bits of each position and the 32-bit velocities (138 bits)
//
// A step: PRE streams stars 0 .. P-1 so each pipeline catches its first star (b.sh); then
// ceil(n / P) passes, each streaming every star (at least MINP clocks, padded with gaps): pass p's
// pipelines hold stars pP .. pP+P-1 and catch pass p+1's stars as they go by. A pipeline's sums are
// in 20 clocks after the pass's last star; the update unit then shifts them out of the chain, one
// a clock (P clocks, so a pass must be longer than that: MINP), reads the star's state and old
// position, kicks and drifts it (gx_model.Sim.step) and writes it back, its new position into the
// other bank. When every pass is updated the banks swap: the step is done.
// Between steps (idle) the stream keeps running whole passes for the renderer, and the network
// side's requests (load a star, read one back, set the star count) are served.
module gx_engine import gx_pkg::*; #(
    parameter int P = 32                   // pipelines (even, at most 32)
)(
    input  logic          clk,
    input  logic          rst_n,
    input  cfg_t          cfg,             // taken at each step's start
    input  logic          want_step,       // start another step (looked at between steps)
    output logic          step_done,       // a step has finished (two clocks before the next is chosen)
    output logic          stepping,        // a step is under way
    output logic [31:0]   steps,           // since the star count was set
    output logic [31:0]   step_clk,        // the last step's clocks
    output logic [NW-1:0] n,
    // requests (served between steps): level until svc_ack
    input  logic          svc_req,
    input  op_t           svc_op,          // OP_LOAD, OP_DUMP or OP_SETN
    input  logic [IW-1:0] svc_i,
    input  logic [NW-1:0] svc_n,
    input  rec_t          svc_rec,
    output logic          svc_ack,
    output rec_t          svc_q,           // OP_DUMP's star, with svc_ack
    // the stream for the renderer
    output jb_t           rs
);
    // ---- the sequencer -------------------------------------------------------------------------
    typedef enum logic [2:0] {E_IDLE, E_PRE, E_PASS, E_DRAIN, E_END, E_END2} est_t;
    est_t          st;
    logic [NW-1:0] j, base, len, pc;
    logic [15:0]   npass, nupd;
    logic          cur;
    cfg_t          cq;
    logic          e_go, e_v, e_r, e_first, e_last, e_sh;
    logic [4:0]    e_shk;
    logic          svc_busy, upd_busy;
    logic [31:0]   sclk;
    assign stepping = st != E_IDLE;

    always_comb begin
        e_go = 1'b0; e_v = 1'b0; e_r = 1'b0; e_first = 1'b0; e_last = 1'b0; e_sh = 1'b0; e_shk = '0;
        case (st)
            E_IDLE: if (n != '0) begin
                e_go = 1'b1; e_r = 1'b1; e_first = j == '0; e_last = j == n - 1'b1;
            end
            E_PRE: if (j < n) begin
                e_go = 1'b1; e_sh = 1'b1; e_shk = 5'(j);
            end
            E_PASS: if (j < n) begin
                e_go = 1'b1; e_v = 1'b1; e_r = 1'b1; e_first = j == '0; e_last = j == n - 1'b1;
                e_sh = j >= base + NW'(P) && j < base + NW'(2 * P);
                e_shk = 5'(j - base - NW'(P));
            end
            default: ;
        endcase
    end

    logic setn_now;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= E_IDLE; j <= '0; base <= '0; len <= '0; pc <= '0; npass <= '0; cur <= 1'b0; cq <= CFG_DEF;
            n <= '0; steps <= '0; step_clk <= '0; sclk <= '0; step_done <= 1'b0;
        end else begin
            step_done <= 1'b0;
            if (st != E_IDLE) sclk <= sclk + 1'b1;
            case (st)
                E_IDLE: begin
                    if (n != '0) j <= (j == n - 1'b1) ? '0 : j + 1'b1;
                    // a step starts at a view pass's end (or at once with no stars)
                    if ((n == '0 || j == n - 1'b1) && want_step && !svc_req && !svc_busy) begin
                        st <= E_PRE; j <= '0; cq <= cfg; sclk <= 32'd1;
                        len <= (n > NW'(MINP)) ? n : NW'(MINP);
                    end
                end
                E_PRE: begin
                    j <= j + 1'b1;
                    if (j + 1'b1 >= n || j == NW'(P - 1)) begin
                        j <= '0; base <= '0; pc <= '0; npass <= '0;
                        st <= (n == '0) ? E_DRAIN : E_PASS;
                    end
                end
                E_PASS: begin
                    if (j < n) j <= j + 1'b1;
                    pc <= pc + 1'b1;
                    if (pc == len - 1'b1) begin
                        j <= '0; pc <= '0; base <= base + NW'(P); npass <= npass + 1'b1;
                        if (base + NW'(P) >= n) st <= E_DRAIN;
                    end
                end
                E_DRAIN: if (nupd == npass && !upd_busy) begin
                    cur <= !cur; steps <= steps + 1'b1; step_clk <= sclk; step_done <= 1'b1;
                    st <= E_END;
                end
                E_END: st <= E_END2;       // the controller takes step_done at this clock's end
                default: begin             // E_END2: want_step has seen step_done
                    j <= '0;
                    if (want_step && !svc_req && !svc_busy) begin
                        st <= E_PRE; cq <= cfg; sclk <= 32'd1;
                        len <= (n > NW'(MINP)) ? n : NW'(MINP);
                    end else st <= E_IDLE;
                end
            endcase
            if (setn_now) begin
                n <= svc_n; steps <= '0; j <= '0;
            end
        end
    end

    // ---- memories --------------------------------------------------------------------------------
    logic [IW-1:0] upd_ra, upd_wa;
    logic          upd_we;
    logic [3*PB-1:0] upd_pos;
    logic [137:0]  upd_st;
    logic          svc_we;
    logic [3*PB-1:0] jp_q [2], jp_bq [2];
    logic [17:0]   ms_q, ms_bq;
    logic [137:0]  st_q, st_bq;
    wire [3*PB-1:0] svc_pos = {svc_rec.x[31:XF], svc_rec.y[31:XF], svc_rec.z[31:XF]};
    wire [137:0]    svc_st  = {svc_rec.x[XF-1:0], svc_rec.y[XF-1:0], svc_rec.z[XF-1:0],
                               svc_rec.vx, svc_rec.vy, svc_rec.vz};
    // bank port B: the current bank's for the update's reads (stepping) or a request / the copy's
    // reads (idle); the other bank's for the update's writes, a load (both banks) and the copy's writes
    logic          sync;                   // OP_SETN's copy of the current bank into the other
    logic [NW:0]   sc;
    wire  [IW-1:0] sync_wa = IW'(sc - 2'd2);
    wire           sync_we = sync && sc >= (NW+1)'(2);
    for (genvar bk = 0; bk < 2; bk++) begin : g_bank
        wire is_cur = cur == 1'(bk);
        gx_ram #(.W (3 * PB), .D (NMAX)) u_jpos (
            .clk, .a_addr (IW'(j)), .a_q (jp_q[bk]),
            .b_addr (is_cur ? (stepping ? upd_ra : sync ? IW'(sc) : svc_i)
                            : (stepping ? upd_wa : sync ? sync_wa : svc_i)),
            .b_we   (is_cur ? (!stepping && svc_we) : (stepping ? upd_we : sync ? sync_we : svc_we)),
            .b_d    (is_cur ? svc_pos : (stepping ? upd_pos : sync ? jp_bq[cur] : svc_pos)),
            .b_q    (jp_bq[bk])
        );
    end
    gx_ram #(.W (18), .D (NMAX)) u_jms (
        .clk, .a_addr (IW'(j)), .a_q (ms_q), .b_addr (svc_i), .b_we (svc_we && !stepping),
        .b_d ({svc_rec.c, svc_rec.m}), .b_q (ms_bq)
    );
    /* verilator lint_off PINCONNECTEMPTY */
    gx_ram #(.W (138), .D (NMAX)) u_state (
        .clk, .a_addr (stepping ? upd_ra : svc_i), .a_q (st_q),
        .b_addr (stepping ? upd_wa : svc_i), .b_we (stepping ? upd_we : svc_we),
        .b_d (stepping ? upd_st : svc_st), .b_q ()
    );
    /* verilator lint_on PINCONNECTEMPTY */
    assign st_bq = st_q;

    // ---- the stream: control two clocks behind the address (the RAMs' latency), then a fan-out
    //      tree: 4 copies, then one register per pipeline pair and one for the renderer ----------
    logic [10:0] ec [2];                   // {v, r, first, last, sh, shk}
    logic        cur_q [2];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ec[0] <= '0; ec[1] <= '0; cur_q[0] <= 1'b0; cur_q[1] <= 1'b0;
        end else begin
            ec[0] <= e_go ? {e_v, e_r, e_first, e_last, e_sh, e_shk, 1'b0} : '0;
            ec[1] <= ec[0];
            cur_q[0] <= cur;
            cur_q[1] <= cur_q[0];
        end
    end
    jb_t j0;
    always_comb begin
        automatic logic [3*PB-1:0] p;
        p = jp_q[cur_q[1]];
        j0 = '{v: ec[1][10], r: ec[1][9], first: ec[1][8], last: ec[1][7], sh: ec[1][6], shk: ec[1][5:1],
               x: p[3*PB-1 -: PB], y: p[2*PB-1 -: PB], z: p[PB-1:0], m: ms_q[15:0], c: ms_q[17:16]};
    end
    localparam int NP2 = P / 2;
    (* max_fanout = 16 *) jb_t t1 [4];
    jb_t t2 [NP2];
    initial begin                          // (power-up zero: no stray star in the pipelines)
        for (int c = 0; c < 4; c++) t1[c] = '0;
        for (int q = 0; q < NP2; q++) t2[q] = '0;
    end
    always_ff @(posedge clk) begin
        for (int c = 0; c < 4; c++) t1[c] <= j0;
        for (int q = 0; q < NP2; q++) t2[q] <= t1[q * 4 / NP2];
        rs <= t1[3];
    end

    // ---- the pipelines and the result chain -------------------------------------------------------
    logic [3*ACCW-1:0] ch [NP2+1];
    logic              ch_shift;
    logic              ld0;
    assign ch[NP2] = '0;
    for (genvar q = 0; q < NP2; q++) begin : g_pair
        /* verilator lint_off PINCONNECTEMPTY */
        if (q == 0) begin : g0
            gx_pair #(.K (0)) u_pair (.clk, .b (t2[q]), .eps2 (cq.eps2), .ch_shift, .ch_in (ch[q+1]),
                                      .ch_out (ch[q]), .ld (ld0));
        end else begin : gq
            gx_pair #(.K (2 * q)) u_pair (.clk, .b (t2[q]), .eps2 (cq.eps2), .ch_shift, .ch_in (ch[q+1]),
                                          .ch_out (ch[q]), .ld ());
        end
        /* verilator lint_on PINCONNECTEMPTY */
    end

    // ---- the update unit: a star a clock --------------------------------------------------------------
    logic [5:0]    ucnt;                   // results still in the chain
    logic [NW-1:0] ubase;
    wire  [NW-1:0] ui = ubase + NW'(P) - NW'(ucnt);
    assign ch_shift = ucnt != '0;
    assign upd_ra = IW'(ui);
    // stage registers: 1, 2 (RAM latency), 3 (kick shift), 4 (v), 5 (drift shift), 6 (x);
    // uv[s], ul[s], uix[s] belong to stage s + 1
    logic          uv [6], ul [6];
    logic [IW-1:0] uix [6];
    logic signed [ACCW-1:0] ua1 [3], ua2 [3];
    logic signed [ACCW:0]   dv3 [3];
    logic signed [31:0]     v3 [3], x3 [3], v4 [3], x4 [3], v5 [3], x5 [3], x6 [3], v6 [3];
    logic signed [32:0]     dx5 [3];
    logic                   dr3 [3], dr5 [3];         // the rounding bits, added as carries
    logic [5:0] kss, dss;                  // the shifts, registered from cq (steady for a whole step)
    always_ff @(posedge clk) begin
        kss <= (7'(cq.ks) + 7'(cq.k) > 7'd63) ? 6'd63 : cq.ks + 6'(cq.k);
        dss <= (7'(cq.ds) + 7'(cq.k) > 7'd63) ? 6'd63 : cq.ds + 6'(cq.k);
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ucnt <= '0; ubase <= '0; nupd <= '0;
            for (int s = 0; s < 6; s++) begin uv[s] <= 1'b0; ul[s] <= 1'b0; end
        end else begin
            if (st == E_PRE) begin ubase <= '0; nupd <= '0; end
            if (ld0) ucnt <= 6'(P);
            else if (ucnt != '0) begin
                ucnt <= ucnt - 1'b1;
                if (ucnt == 6'd1) ubase <= ubase + NW'(P);
            end
            uv[0] <= ucnt != '0 && ui < n;
            ul[0] <= ucnt == 6'd1;
            for (int s = 1; s < 6; s++) begin uv[s] <= uv[s-1]; ul[s] <= ul[s-1]; end
            if (ul[5]) nupd <= nupd + 1'b1;
        end
    end
    assign upd_busy = ucnt != '0 || ul[0] || ul[1] || ul[2] || ul[3] || ul[4] || ul[5];
    always_ff @(posedge clk) begin
        uix[0] <= IW'(ui);
        for (int s = 1; s < 6; s++) uix[s] <= uix[s-1];
        for (int a = 0; a < 3; a++) begin
            ua1[a] <= ch[0][ACCW*(2-a) +: ACCW];
            ua2[a] <= ua1[a];
            // 3: the kick's shift: acc >> s and the rounding bit acc[s - 1] (added at 4, as a carry in);
            //    position and velocity from the RAMs
            begin
                automatic logic signed [ACCW:0] t;
                t = signed'({ua2[a], 1'b0}) >>> kss;
                dv3[a] <= t >>> 1;
                dr3[a] <= t[0];
            end
            v3[a] <= st_q[32*(2-a) +: 32];
            x3[a] <= {jp_bq[cur][PB*(2-a) +: PB], st_q[96 + XF*(2-a) +: XF]};
            // 4: v += dv (saturating)
            begin
                automatic logic signed [ACCW+1:0] t;
                t = (ACCW+2)'(v3[a]) + (ACCW+2)'(dv3[a]) + (ACCW+2)'(dr3[a]);
                v4[a] <= (t > 50'sd2147483647) ? 32'sh7FFFFFFF : (t < -50'sd2147483648) ? 32'sh80000000 : 32'(t);
            end
            x4[a] <= x3[a];
            // 5: the drift's shift and rounding bit
            begin
                automatic logic signed [32:0] t;
                t = signed'({v4[a], 1'b0}) >>> dss;
                dx5[a] <= t >>> 1;
                dr5[a] <= t[0];
            end
            v5[a] <= v4[a];
            x5[a] <= x4[a];
            // 6: x += dx (saturating)
            begin
                automatic logic signed [33:0] t;
                t = 34'(x5[a]) + 34'(dx5[a]) + 34'(dr5[a]);
                x6[a] <= (t > 34'sd2147483647) ? 32'sh7FFFFFFF : (t < -34'sd2147483648) ? 32'sh80000000 : 32'(t);
            end
            v6[a] <= v5[a];
        end
    end
    assign upd_we  = uv[5];                // (x6, v6: stage 6, as uv[5])
    assign upd_wa  = uix[5];
    assign upd_pos = {x6[0][31:XF], x6[1][31:XF], x6[2][31:XF]};
    assign upd_st  = {x6[0][XF-1:0], x6[1][XF-1:0], x6[2][XF-1:0], v6[0], v6[1], v6[2]};

    // ---- requests -------------------------------------------------------------------------------------
    logic [1:0] sw_cnt;
    assign svc_we   = svc_req && !svc_ack && !svc_busy && st == E_IDLE && svc_op == OP_LOAD;
    assign setn_now = svc_req && !svc_ack && !svc_busy && st == E_IDLE && svc_op == OP_SETN;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            svc_ack <= 1'b0; svc_busy <= 1'b0; sw_cnt <= '0; svc_q <= '0; sync <= 1'b0; sc <= '0;
        end else begin
            svc_ack <= 1'b0;
            if (sync) begin
                sc <= sc + 1'b1;
                if (sc == (NW+1)'(NMAX + 1)) begin sync <= 1'b0; svc_busy <= 1'b0; svc_ack <= 1'b1; end
            end else if (svc_busy) begin
                sw_cnt <= sw_cnt + 1'b1;
                if (sw_cnt == 2'd2) begin  // the reads are back
                    svc_busy <= 1'b0; svc_ack <= 1'b1;
                    svc_q <= '{x: {jp_bq[cur][3*PB-1 -: PB], st_q[137 -: XF]},
                               y: {jp_bq[cur][2*PB-1 -: PB], st_q[123 -: XF]},
                               z: {jp_bq[cur][PB-1:0], st_q[109 -: XF]},
                               vx: st_q[95:64], vy: st_q[63:32], vz: st_q[31:0],
                               m: ms_bq[15:0], c: ms_bq[17:16]};
                end
            end else if (svc_req && !svc_ack && st == E_IDLE) begin
                if (svc_op == OP_DUMP) begin svc_busy <= 1'b1; sw_cnt <= '0; end
                else if (svc_op == OP_SETN) begin svc_busy <= 1'b1; sync <= 1'b1; sc <= '0; end
                else svc_ack <= 1'b1;      // OP_LOAD (written now), others
            end
        end
    end
endmodule
