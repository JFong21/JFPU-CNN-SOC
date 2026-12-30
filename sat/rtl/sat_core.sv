// sat_core: a CDCL SAT solver in RTL, no CPU. The specification is sat/model/sat_model.py: this
// engine makes the same decisions, conflicts, learnt clauses, restarts and reductions in the same
// order and writes the same DRAT proof. Read the model's header first; this file is about how the
// algorithm sits in memories and clocks.
//
// Memories (all one write port + one read port, read data one clock later):
//   VAL   [var]  {assigned, pol}     the assignment; pol stays as the saved phase when unassigned
//   VR    [var]  {level, reason}     REASON = clause id, all ones = decision / unit
//   SEEN  [var]  analysis mark       MARK [var] {neg, pos} the loader's duplicate check
//   TRAIL [i]    assigned literals   TLIM [level] trail index where the level starts
//   HEAD  [lit]  first clause watching lit (all ones = none)
//   W0 W1 N0 N1 HI [clause]          watched literals, next pointers, {start, len, lbd, learnt}
//   LITS  [a]    the other literals of every clause
//   PREV NEXT STAMP [var]            the VMTF queue (var 0 = none)
//   LB [i] {lit, level}  the learnt clause being built;  BB [i] the variables to bump, in order
//   LVST [level] 16-bit level stamps for the LBD
//
// Every register lives in one packed struct r; one always_comb computes the next struct n and
// every memory port from r and the memory outputs, and the flops copy n into r. Memory addresses
// are therefore combinational, so a read issued in a state is answered in the next one.
//
// Throughput (clocks): a clause whose other watch is true: 2; a watch move: 7 + the literals
// scanned; an implication: 4 + scanned; a decision: 2 + the walk.
module sat_core #(
    parameter int NV    = 4095,        // most variables (VW bits)
    parameter int CW    = 14,          // clause id bits: 2^CW - 1 clauses (all ones = none)
    parameter int AW    = 15,          // literal memory: 2^AW literals
    parameter int STW   = 24,          // VMTF stamp bits (renumbered when they run out)
    parameter int UNITL = 6,           // Luby unit = 2^UNITL conflicts
    parameter int PFD   = 16           // proof token FIFO depth
)(
    input  logic                 clk,
    input  logic                 rst_n,
    input  logic                 ce,           // 0 freezes the solver (slow mode)
    // load: ld_start (with the variable count), then tokens: literal codes, an end per clause
    input  logic                 ld_start,
    input  logic [$clog2(NV+1)-1:0] ld_nv,
    input  logic                 ld_bad,       // the variable count was out of range: load error
    input  logic                 tk_v,
    input  logic                 tk_end,
    input  logic [15:0]          tk_lit,
    output logic                 tk_rdy,
    // solve
    input  logic                 go,
    input  logic [31:0]          go_limit,     // conflicts, 0 = none
    input  logic [19:0]          go_maxl,      // first learnt clause limit
    input  logic                 go_proof,     // write the DRAT proof
    input  logic                 stop,         // stop at the next decision (UNKNOWN)
    output logic                 busy,
    output logic                 searching,    // solving (not loading): the slow mode applies
    output logic                 done,         // one-clock pulse
    output logic [2:0]           result,
    output logic [31:0]          st_conf, st_dec, st_prop, st_rest, st_red,
    output logic [39:0]          st_cyc,
    output logic [$clog2(NV+1)-1:0] st_nv,
    // the assignment (when not busy): var in, {assigned, value} a clock later
    input  logic [$clog2(NV+1)-1:0] mr_var,
    output logic [1:0]           mr_val,
    // proof tokens {kind: 0 literal, 1 'a', 2 'd', 3 end; literal}
    output logic                 pt_v,
    output logic [$clog2(NV+1)+2:0] pt_tok,
    input  logic                 pt_rdy,
    // every VAL write, for the display's copy
    output logic                 vm_we,
    output logic [$clog2(NV+1)-1:0] vm_var,
    output logic [1:0]           vm_val,
    // event trace (testbench): kinds D K L S G N R, and the learnt clause's literals
    output logic                 tr_v,
    output logic [7:0]           tr_kind,
    output logic [31:0]          tr_a, tr_b, tr_c,
    output logic                 tr_lv,
    output logic [$clog2(NV+1):0] tr_lit
);
    if (NV > (1 << STW) - 2) begin : g_bad_stw
        $error("sat_core: STW too small for NV (the VMTF queue needs NV <= 2^STW - 2)");
    end
    localparam int VW = $clog2(NV + 1);
    localparam int LW = VW + 1;
    localparam int NVD = 1 << VW;
    localparam int NLD = 1 << AW;
    localparam int NCD = 1 << CW;
    localparam logic [CW-1:0] NONE = '1;
    localparam logic [CW-1:0] NCMAX = '1;           // ids 0 .. 2^CW - 2
    localparam int HIW = AW + VW + 7;
    localparam logic [STW-1:0] SMAX = '1;
    localparam logic [2:0] R_SAT = 3'd1, R_UNSAT = 3'd2, R_LIMIT = 3'd3, R_MEM = 3'd4,
                           R_CHECK = 3'd5, R_LOAD = 3'd6;
    localparam logic [1:0] T_LIT = 2'd0, T_A = 2'd1, T_D = 2'd2, T_END = 2'd3;

    typedef enum logic [6:0] {
        IDLE, CLR, LWAIT, LMARK, LUNM0, LUNM1, LUNMR, LUNMW, LCOMMIT, LUNIT, LLINK0, LLINK1,
        GO,
        PNEXT, PTRL, PHEAD, PCL, POTH, PSCAN, PNOREP, PMOVE1, PMOVE2,
        AINIT, AHDR, AHDR2, ALITS, AWALK, ADONE, ALBD,
        CSTART, CLIM, CLOOP,
        BRD, BV, BWAIT,
        LN0, LN1, LN2, LNCP, LNH0, LNH1, LNH2, LNU, LNE, POST,
        RSTART, RCLR, RHDR, RHDR2, RDEL0, RDEL1, RDEL2, RDELL, RDELE, RCOPY,
        RLINK0, RLINK1, RLINK2, REND, REND2,
        DEC, DEC2, PICK, PWAIT,
        KHDR, KV0, KV1, KV2, KSC, KSC2, KSC3,
        FINP, FINP2, FIN
    } st_e;

    typedef struct packed {
        st_e            state, ret;
        logic [VW-1:0]  nv;
        logic [CW-1:0]  ncl, norig, nlearnt;
        logic [AW:0]    lfree, lorig;
        logic [19:0]    maxl;
        logic [2:0]     status, result;
        logic           loaded, proof;
        logic [VW-1:0]  dl, tsize, qhead;
        // loader
        logic [VW+1:0]  ln, ui;
        logic [LW-1:0]  l0, l1, tok;
        logic           taut;
        // propagation
        logic [LW-1:0]  f, other, lfound;
        logic [CW-1:0]  c, nxt, prevc;
        logic           k, prevk, prevnone, oth_a;
        logic [AW-1:0]  start;
        logic [VW-1:0]  len, si, ib, ic, ifound;
        logic           vb, vc;
        logic [LW-1:0]  lc;
        // analysis
        logic [CW-1:0]  confl;
        logic [VW:0]    path;
        logic           pnone;
        logic [LW-1:0]  p, w0, w1;
        logic [VW-1:0]  idx, ncoll, nbump, ai, ab_i;
        logic           ab_v, ac_v;
        logic [LW-1:0]  ac_lit;
        logic [VW-1:0]  wi, wb_i, wc_i;
        logic           wb_v, wc_v;
        logic [LW-1:0]  wc_lit;
        // LBD / backjump
        logic [5:0]     lbd;
        logic [VW-1:0]  bt, j, li, xb_i, xc_i, xc_lev, pw_lev;
        logic           xb_v, xc_v, pw_v;
        logic [15:0]    cur;
        logic [LW-1:0]  uip, w1lit;
        // cancel
        logic [VW-1:0]  lim;
        logic [VW:0]    ci;                    // signed walk index (also the clear counter)
        logic           cb_v, cc_v;
        logic [VW-1:0]  cc_var;
        // VMTF bumps
        logic [VW-1:0]  bj;
        // learn
        logic [VW-1:0]  wcnt;
        // reduce
        logic           tight;
        logic [UNITL:0] fgap;           // conflicts left before a refill counts as churn
        logic [7:0]     fq;             // quick refills in a row (the 256th answers MEMORY)
        logic [CW-1:0]  keep_from, rc, rnew, d;
        logic [AW:0]    rlw;
        logic [5:0]     rlbd;
        // restarts
        logic [15:0]    lu, lv;
        logic [31:0]    rs_conf, limit;
        // stats
        logic [31:0]    conf, dec, prop, rest, red;
        logic [39:0]    cyc;
    } regs_t;

    regs_t r, n;
    logic        go_p, g_proof;
    logic [31:0] g_limit;
    logic [19:0] g_maxl;
    logic        done_c, tr_v_c, tr_lv_c;

    function automatic logic [VW-1:0] vof(input logic [LW-1:0] l);
        return l[LW-1:1];
    endfunction
    function automatic logic is_t(input logic [1:0] v, input logic [LW-1:0] l);
        return v[1] && (v[0] != l[0]);
    endfunction
    function automatic logic is_f(input logic [1:0] v, input logic [LW-1:0] l);
        return v[1] && (v[0] == l[0]);
    endfunction

    // ---------------------------------------------------------------- memories
    logic          val_we;  logic [VW-1:0] val_wa, val_ra;  logic [1:0] val_wd, val_rd;
    logic          vr_we;   logic [VW-1:0] vr_wa, vr_ra;    logic [VW+CW-1:0] vr_wd, vr_rd;
    logic          seen_we; logic [VW-1:0] seen_wa, seen_ra; logic seen_wd, seen_rd;
    logic          mark_we; logic [VW-1:0] mark_wa, mark_ra; logic [1:0] mark_wd, mark_rd;
    logic          tr_we;   logic [VW-1:0] tr_wa, tr_ra;    logic [LW-1:0] tr_wd, tr_rd;
    logic          tl_we;   logic [VW-1:0] tl_wa, tl_ra;    logic [VW-1:0] tl_wd, tl_rd;
    logic          hd_we;   logic [LW-1:0] hd_wa, hd_ra;    logic [CW-1:0] hd_wd, hd_rd;
    logic          w0_we, w1_we, n0_we, n1_we, hi_we;
    logic [CW-1:0] w0_wa, w1_wa, n0_wa, n1_wa, hi_wa, h_ra;
    logic [LW-1:0] w0_wd, w1_wd, w0_rd, w1_rd;
    logic [CW-1:0] n0_wd, n1_wd, n0_rd, n1_rd;
    logic [HIW-1:0] hi_wd, hi_rd;
    logic          lt_we;   logic [AW-1:0] lt_wa, lt_ra;    logic [LW-1:0] lt_wd, lt_rd;
    logic          pr_we, nx_we, sm_we;
    logic [VW-1:0] pr_wa, nx_wa, sm_wa, q_ra, pr_wd, nx_wd, pr_rd, nx_rd;
    logic [STW-1:0] sm_wd, sm_rd;
    // the decision queue (sat_vmtf) and its VAL read port
    logic          q_init, q_ua, q_bump, q_pick, q_idle, q_done, q_pol, q_renum;
    logic [VW-1:0] q_ua_var, q_bump_var, q_var, q_val_ra;
    logic          lb_we;   logic [VW-1:0] lb_wa, lb_ra;    logic [LW+VW-1:0] lb_wd, lb_rd;
    logic          bb_we;   logic [VW-1:0] bb_wa, bb_ra;    logic [VW-1:0] bb_wd, bb_rd;
    logic          ls_we;   logic [VW-1:0] ls_wa, ls_ra;    logic [15:0] ls_wd, ls_rd;

    sat_ram #(2, NVD)       m_val  (clk, ce, val_we, val_wa, val_wd, val_ra, val_rd);
    sat_ram #(VW+CW, NVD)   m_vr   (clk, ce, vr_we, vr_wa, vr_wd, vr_ra, vr_rd);
    sat_ram #(1, NVD)       m_seen (clk, ce, seen_we, seen_wa, seen_wd, seen_ra, seen_rd);
    sat_ram #(2, NVD)       m_mark (clk, ce, mark_we, mark_wa, mark_wd, mark_ra, mark_rd);
    sat_ram #(LW, NVD)      m_tr   (clk, ce, tr_we, tr_wa, tr_wd, tr_ra, tr_rd);
    sat_ram #(VW, NVD)      m_tl   (clk, ce, tl_we, tl_wa, tl_wd, tl_ra, tl_rd);
    sat_ram #(CW, 2*NVD)    m_hd   (clk, ce, hd_we, hd_wa, hd_wd, hd_ra, hd_rd);
    sat_ram #(LW, NCD)      m_w0   (clk, ce, w0_we, w0_wa, w0_wd, h_ra, w0_rd);
    sat_ram #(LW, NCD)      m_w1   (clk, ce, w1_we, w1_wa, w1_wd, h_ra, w1_rd);
    sat_ram #(CW, NCD)      m_n0   (clk, ce, n0_we, n0_wa, n0_wd, h_ra, n0_rd);
    sat_ram #(CW, NCD)      m_n1   (clk, ce, n1_we, n1_wa, n1_wd, h_ra, n1_rd);
    sat_ram #(HIW, NCD)     m_hi   (clk, ce, hi_we, hi_wa, hi_wd, h_ra, hi_rd);
    sat_ram #(LW, NLD)      m_lt   (clk, ce, lt_we, lt_wa, lt_wd, lt_ra, lt_rd);
    sat_ram #(VW, NVD)      m_pr   (clk, ce, pr_we, pr_wa, pr_wd, q_ra, pr_rd);
    sat_ram #(VW, NVD)      m_nx   (clk, ce, nx_we, nx_wa, nx_wd, q_ra, nx_rd);
    sat_ram #(STW, NVD)     m_sm   (clk, ce, sm_we, sm_wa, sm_wd, q_ra, sm_rd);
    sat_ram #(LW+VW, NVD)   m_lb   (clk, ce, lb_we, lb_wa, lb_wd, lb_ra, lb_rd);
    sat_ram #(VW, NVD)      m_bb   (clk, ce, bb_we, bb_wa, bb_wd, bb_ra, bb_rd);
    sat_ram #(16, NVD)      m_ls   (clk, ce, ls_we, ls_wa, ls_wd, ls_ra, ls_rd);

    sat_vmtf #(.VW (VW), .STW (STW)) u_vmtf (
        .clk, .rst_n, .ce, .start (ld_start), .nv (ld_start ? ld_nv : r.nv), .init_we (q_init && ce),
        .init_i (r.ci[VW-1:0]), .ua_v (q_ua), .ua_var (q_ua_var), .bump_v (q_bump), .bump_var (q_bump_var),
        .pick_v (q_pick), .idle (q_idle), .done (q_done), .pick_var (q_var), .pick_pol (q_pol),
        .renum (q_renum), .pr_we, .nx_we, .sm_we, .pr_wa, .nx_wa, .sm_wa, .pr_wd, .nx_wd, .sm_wd, .q_ra,
        .pr_rd, .nx_rd, .sm_rd, .val_ra (q_val_ra), .val_rd);

    // header fields
    wire [AW-1:0] hi_start = hi_rd[HIW-1 -: AW];
    wire [VW-1:0] hi_len   = hi_rd[VW+6 -: VW];
    wire [5:0]    hi_lbd   = hi_rd[6:1];
    wire [VW-1:0]  vr_lev  = vr_rd[VW+CW-1 -: VW];
    wire [CW-1:0]  vr_rsn  = vr_rd[CW-1:0];
    wire [LW-1:0]  lb_lit  = lb_rd[LW+VW-1 -: LW];
    wire [VW-1:0]  lb_lev  = lb_rd[VW-1:0];

    // proof token FIFO
    logic                    pf_push;
    logic [LW+1:0]           pf_tok;
    logic [$clog2(PFD):0]    pf_cnt;
    wire pf_ok   = !r.proof || pf_cnt < PFD[$clog2(PFD):0];          // room for one now
    wire pf_room = !r.proof || pf_cnt < PFD[$clog2(PFD):0] - 3;      // room for a pipelined one
    sat_fifo #(LW + 2, PFD) m_pf (.clk, .rst_n, .clr(ld_start && busy), .push(pf_push && ce && r.proof), .din(pf_tok),
                                  .pop(pt_rdy), .dout(pt_tok), .cnt(pf_cnt));
    assign pt_v = pf_cnt != '0;

    wire room = (r.ncl != NCMAX) && ((NLD[AW+1:0] - {1'b0, r.lfree}) >= {{(AW+2-VW){1'b0}}, r.nv});

    // assignment request (one per clock)
    logic          as_en;
    logic [LW-1:0] as_lit;
    logic [CW-1:0] as_rsn;
    logic [VW-1:0] as_lev;

    // ---------------------------------------------------------------- next state
    logic [LW-1:0] bl;
    logic [15:0]   stv;
    always_comb begin
        n = r;
        bl = '0; stv = '0;
        val_we = 0; val_wa = '0; val_wd = '0; val_ra = mr_var;
        vr_we = 0;  vr_wa = '0;  vr_wd = '0;  vr_ra = '0;
        seen_we = 0; seen_wa = '0; seen_wd = 0; seen_ra = '0;
        mark_we = 0; mark_wa = '0; mark_wd = '0; mark_ra = '0;
        tr_we = 0; tr_wa = '0; tr_wd = '0; tr_ra = '0;
        tl_we = 0; tl_wa = '0; tl_wd = '0; tl_ra = '0;
        hd_we = 0; hd_wa = '0; hd_wd = '0; hd_ra = '0;
        w0_we = 0; w1_we = 0; n0_we = 0; n1_we = 0; hi_we = 0;
        w0_wa = '0; w1_wa = '0; n0_wa = '0; n1_wa = '0; hi_wa = '0; h_ra = '0;
        w0_wd = '0; w1_wd = '0; n0_wd = '0; n1_wd = '0; hi_wd = '0;
        lt_we = 0; lt_wa = '0; lt_wd = '0; lt_ra = '0;
        q_init = 0; q_ua = 0; q_ua_var = '0; q_bump = 0; q_bump_var = '0; q_pick = 0;
        lb_we = 0; lb_wa = '0; lb_wd = '0; lb_ra = '0;
        bb_we = 0; bb_wa = '0; bb_wd = '0; bb_ra = '0;
        ls_we = 0; ls_wa = '0; ls_wd = '0; ls_ra = '0;
        pf_push = 0; pf_tok = '0;
        as_en = 0; as_lit = '0; as_rsn = NONE; as_lev = r.dl;
        tr_v_c = 0; tr_kind = 8'd0; tr_a = '0; tr_b = '0; tr_c = '0; tr_lv_c = 0; tr_lit = '0;
        tk_rdy = 0;
        done_c = 0;

        if (searching) n.cyc = r.cyc + 1'b1;

        unique case (r.state)
        IDLE: if (go_p) n.state = GO;

        // ---------------------------------------------- load
        CLR: begin
            hd_we = 1; hd_wa = r.ci[LW-1:0]; hd_wd = NONE;
            if (r.ci <= {1'b0, r.nv}) begin
                val_we = 1; val_wa = r.ci[VW-1:0]; val_wd = 2'b00;
                mark_we = 1; mark_wa = r.ci[VW-1:0]; mark_wd = 2'b00;
                seen_we = 1; seen_wa = r.ci[VW-1:0]; seen_wd = 0;
                ls_we = 1; ls_wa = r.ci[VW-1:0]; ls_wd = '0;
                q_init = 1;
            end
            n.ci = r.ci + 1'b1;
            if (r.ci[LW-1:0] == {r.nv, 1'b1}) n.state = LWAIT;
        end

        LWAIT: begin
            tk_rdy = ce;
            if (go_p) n.state = GO;
            else if (tk_v) begin
                if (tk_end) n.state = LUNM0;
                else if (r.status == R_LOAD) ;
                else if (tk_lit < 16'd2 || tk_lit[15:1] > 15'(r.nv)) n.status = R_LOAD;
                else begin
                    n.tok = tk_lit[LW-1:0];
                    mark_ra = tk_lit[LW-1:1];
                    n.state = LMARK;
                end
            end
        end

        LMARK: begin
            n.state = LWAIT;
            if (!mark_rd[r.tok[0]]) begin
                if (mark_rd[!r.tok[0]]) n.taut = 1;
                mark_we = 1; mark_wa = vof(r.tok); mark_wd = mark_rd | (2'b01 << r.tok[0]);
                if (r.ln == '0) n.l0 = r.tok;
                else if (r.ln == 1) n.l1 = r.tok;
                else if ({1'b0, r.lfree} + (AW+2)'(r.ln) - 2 >= NLD[AW+1:0]) n.status = R_LOAD;
                else begin
                    lt_we = 1; lt_wa = AW'(r.lfree + AW'(r.ln) - 2); lt_wd = r.tok;
                end
                n.ln = r.ln + 1'b1;
            end
        end

        LUNM0: begin                               // clause end: clear the marks again
            if (r.status == R_LOAD) begin
                n.ln = '0; n.taut = 0; n.state = LWAIT;
            end else begin
                if (r.ln != '0) begin mark_we = 1; mark_wa = vof(r.l0); end
                n.state = LUNM1;
            end
        end
        LUNM1: begin
            if (r.ln >= 2) begin mark_we = 1; mark_wa = vof(r.l1); end
            n.ui = 2;
            n.state = LUNMR;
        end
        LUNMR: begin
            if (r.ui < r.ln) begin
                lt_ra = AW'(r.lfree + AW'(r.ui) - 2);
                n.state = LUNMW;
            end else n.state = LCOMMIT;
        end
        LUNMW: begin
            mark_we = 1; mark_wa = vof(lt_rd);
            n.ui = r.ui + 1'b1;
            n.state = LUNMR;
        end

        LCOMMIT: begin
            n.state = LWAIT; n.ln = '0; n.taut = 0;
            if (r.taut || r.status == R_UNSAT) ;
            else if (r.ln == '0) n.status = R_UNSAT;
            else if (r.ln == 1) begin
                val_ra = vof(r.l0);
                n.ln = r.ln; n.state = LUNIT;
            end else if (r.ncl == NCMAX) n.status = R_LOAD;
            else begin
                w0_we = 1; w0_wa = r.ncl; w0_wd = r.l0;
                w1_we = 1; w1_wa = r.ncl; w1_wd = r.l1;
                hi_we = 1; hi_wa = r.ncl; hi_wd = {r.lfree[AW-1:0], r.ln[VW-1:0], 6'd0, 1'b0};
                hd_ra = r.l0;
                n.ln = r.ln; n.state = LLINK0;
            end
        end
        LUNIT: begin
            n.ln = '0; n.state = LWAIT;
            if (val_rd[1]) begin
                if (is_f(val_rd, r.l0)) n.status = R_UNSAT;
            end else begin
                as_en = 1; as_lit = r.l0; as_rsn = NONE;
            end
        end
        LLINK0: begin
            n0_we = 1; n0_wa = r.ncl; n0_wd = hd_rd;
            hd_we = 1; hd_wa = r.l0; hd_wd = r.ncl;
            hd_ra = r.l1;
            n.state = LLINK1;
        end
        LLINK1: begin
            n1_we = 1; n1_wa = r.ncl; n1_wd = hd_rd;
            hd_we = 1; hd_wa = r.l1; hd_wd = r.ncl;
            n.ncl = r.ncl + 1'b1; n.norig = r.ncl + 1'b1;
            n.lfree = r.lfree + (AW+1)'(r.ln) - 2; n.lorig = r.lfree + (AW+1)'(r.ln) - 2;
            n.ln = '0; n.state = LWAIT;
        end

        // ---------------------------------------------- solve
        GO: begin
            n.conf = '0; n.dec = '0; n.prop = '0; n.rest = '0; n.red = '0; n.cyc = '0;
            n.lu = 16'd1; n.lv = 16'd1; n.rs_conf = '0; n.fgap = '0; n.fq = '0;
            n.limit = g_limit; n.maxl = g_maxl; n.proof = g_proof;
            if (!r.loaded) begin n.result = R_LOAD; n.state = FIN; end
            else if (r.status != '0) begin
                n.result = r.status;
                n.state = (r.status == R_UNSAT && g_proof) ? FINP : FIN;
            end else if (!room) begin n.result = R_MEM; n.state = FIN; end
            else n.state = PNEXT;
        end

        // ---------------------------------------------- propagation
        PNEXT: begin
            if (r.qhead == r.tsize) n.state = DEC;
            else begin
                tr_ra = r.qhead; n.qhead = r.qhead + 1'b1; n.state = PTRL;
            end
        end
        PTRL: begin
            n.f = tr_rd ^ 1'b1; hd_ra = tr_rd ^ 1'b1; n.prevnone = 1; n.state = PHEAD;
        end
        PHEAD: begin
            n.c = hd_rd;
            if (hd_rd == NONE) n.state = PNEXT;
            else begin h_ra = hd_rd; n.state = PCL; end
        end
        PCL: begin
            n.k     = (w0_rd != r.f);
            n.other = (w0_rd != r.f) ? w0_rd : w1_rd;
            n.nxt   = (w0_rd != r.f) ? n1_rd : n0_rd;
            n.start = hi_start; n.len = hi_len;
            val_ra  = vof((w0_rd != r.f) ? w0_rd : w1_rd);
            n.state = POTH;
        end
        POTH: begin
            n.oth_a = val_rd[1];
            if (is_t(val_rd, r.other)) begin
                n.prevc = r.c; n.prevk = r.k; n.prevnone = 0;
                n.c = r.nxt;
                if (r.nxt == NONE) n.state = PNEXT; else begin h_ra = r.nxt; n.state = PCL; end
            end else if (r.len == 2) n.state = PNOREP;
            else begin
                lt_ra = r.start; n.si = 1; n.vb = 1; n.ib = '0; n.vc = 0; n.state = PSCAN;
            end
        end
        PSCAN: begin
            if (r.vc && !is_f(val_rd, r.lc)) begin
                n.lfound = r.lc; n.ifound = r.ic; n.state = PMOVE1;
            end else begin
                n.vc = r.vb; n.lc = lt_rd; n.ic = r.ib;
                if (r.vb) val_ra = vof(lt_rd);
                if (r.si < r.len - 2) begin
                    lt_ra = r.start + AW'(r.si); n.vb = 1; n.ib = r.si; n.si = r.si + 1'b1;
                end else n.vb = 0;
                if (!r.vb && !(r.si < r.len - 2)) n.state = PNOREP;
            end
        end
        PNOREP: begin
            if (r.oth_a) begin n.confl = r.c; n.state = AINIT; end
            else begin
                as_en = 1; as_lit = r.other; as_rsn = r.c;
                n.prop = r.prop + 1'b1;
                n.prevc = r.c; n.prevk = r.k; n.prevnone = 0;
                n.c = r.nxt;
                if (r.nxt == NONE) n.state = PNEXT; else begin h_ra = r.nxt; n.state = PCL; end
            end
        end
        PMOVE1: begin
            lt_we = 1; lt_wa = r.start + AW'(r.ifound); lt_wd = r.f;
            if (r.prevnone) begin hd_we = 1; hd_wa = r.f; hd_wd = r.nxt; end
            else if (r.prevk) begin n1_we = 1; n1_wa = r.prevc; n1_wd = r.nxt; end
            else begin n0_we = 1; n0_wa = r.prevc; n0_wd = r.nxt; end
            if (r.k) begin w1_we = 1; w1_wa = r.c; w1_wd = r.lfound; end
            else begin w0_we = 1; w0_wa = r.c; w0_wd = r.lfound; end
            hd_ra = r.lfound;
            n.state = PMOVE2;
        end
        PMOVE2: begin
            if (r.k) begin n1_we = 1; n1_wa = r.c; n1_wd = hd_rd; end
            else begin n0_we = 1; n0_wa = r.c; n0_wd = hd_rd; end
            hd_we = 1; hd_wa = r.lfound; hd_wd = r.c;
            n.c = r.nxt;
            if (r.nxt == NONE) n.state = PNEXT; else begin h_ra = r.nxt; n.state = PCL; end
        end

        // ---------------------------------------------- conflict analysis (1-UIP)
        AINIT: begin
            n.conf = r.conf + 1'b1;
            if (r.fgap != '0) n.fgap = r.fgap - 1'b1;
            tr_v_c = 1; tr_kind = "K"; tr_a = 32'(r.confl); tr_b = 32'(r.dl);
            if (r.dl == '0) begin
                n.result = R_UNSAT; n.state = r.proof ? FINP : FIN;
            end else begin
                n.path = '0; n.pnone = 1; n.idx = r.tsize - 1'b1; n.ncoll = '0; n.nbump = '0;
                n.c = r.confl; n.state = AHDR;
            end
        end
        AHDR: begin h_ra = r.c; n.state = AHDR2; end
        AHDR2: begin
            n.w0 = w0_rd; n.w1 = w1_rd; n.start = hi_start; n.len = hi_len;
            n.ai = '0; n.ab_v = 0; n.ac_v = 0; n.state = ALITS;
        end
        ALITS: begin
            // stage C: decide on the literal whose SEEN / VR came back
            if (r.ac_v) begin
                if (!(!r.pnone && vof(r.ac_lit) == vof(r.p)) && !seen_rd && vr_lev != '0) begin
                    seen_we = 1; seen_wa = vof(r.ac_lit); seen_wd = 1;
                    bb_we = 1; bb_wa = r.nbump; bb_wd = vof(r.ac_lit); n.nbump = r.nbump + 1'b1;
                    if (vr_lev == r.dl) n.path = r.path + 1'b1;
                    else begin
                        lb_we = 1; lb_wa = r.ncoll; lb_wd = {r.ac_lit, vr_lev}; n.ncoll = r.ncoll + 1'b1;
                    end
                end
            end
            // stage B: the literal is here; read its SEEN and VR
            bl = (r.ab_i == '0) ? r.w0 : (r.ab_i == 1) ? r.w1 : lt_rd;
            n.ac_v = r.ab_v; n.ac_lit = bl;
            if (r.ab_v) begin seen_ra = vof(bl); vr_ra = vof(bl); end
            // stage A: next literal
            if (r.ai < r.len) begin
                if (r.ai >= 2) lt_ra = r.start + AW'(r.ai) - 2'd2;
                n.ab_v = 1; n.ab_i = r.ai; n.ai = r.ai + 1'b1;
            end else n.ab_v = 0;
            if (!r.ab_v && r.ai >= r.len) begin
                n.wi = r.idx; n.wb_v = 0; n.wc_v = 0; n.state = AWALK;
            end
        end
        AWALK: begin
            if (r.wc_v && seen_rd) begin
                n.p = r.wc_lit; n.pnone = 0; n.idx = r.wc_i - 1'b1;
                seen_we = 1; seen_wa = vof(r.wc_lit); seen_wd = 0;
                n.path = r.path - 1'b1;
                if (r.path == 1) begin
                    n.uip = r.wc_lit ^ 1'b1;
                    n.state = ADONE;
                end else begin
                    n.c = vr_rsn; n.state = AHDR;
                end
            end else begin
                n.wc_v = r.wb_v; n.wc_lit = tr_rd; n.wc_i = r.wb_i;
                if (r.wb_v) begin seen_ra = vof(tr_rd); vr_ra = vof(tr_rd); end
                tr_ra = r.wi; n.wb_v = 1; n.wb_i = r.wi; n.wi = r.wi - 1'b1;
            end
        end
        ADONE: begin
            n.cur = r.conf[15:0];
            ls_we = 1; ls_wa = r.dl; ls_wd = r.conf[15:0];
            n.lbd = 6'd1; n.bt = '0; n.j = '0; n.li = '0; n.xb_v = 0; n.xc_v = 0; n.pw_v = 0;
            n.state = ALBD;
        end
        ALBD: begin
            // stage C: level stamp back (bypass the write of the clock before)
            n.pw_v = 0;
            if (r.xc_v) begin
                stv = (r.pw_v && r.pw_lev == r.xc_lev) ? r.cur : ls_rd;
                if (stv != r.cur && r.lbd != 6'd63) n.lbd = r.lbd + 1'b1;
                ls_we = 1; ls_wa = r.xc_lev; ls_wd = r.cur;
                n.pw_v = 1; n.pw_lev = r.xc_lev;
                if (r.xc_lev > r.bt) begin n.bt = r.xc_lev; n.j = r.xc_i; end
            end
            // stage B: entry back; read its level stamp, clear its SEEN
            n.xc_v = r.xb_v; n.xc_lev = lb_lev; n.xc_i = r.xb_i;
            if (r.xb_v) begin
                ls_ra = lb_lev;
                seen_we = 1; seen_wa = vof(lb_lit); seen_wd = 0;
            end
            // stage A
            if (r.li < r.ncoll) begin
                lb_ra = r.li; n.xb_v = 1; n.xb_i = r.li; n.li = r.li + 1'b1;
            end else n.xb_v = 0;
            if (!r.xb_v && !r.xc_v && r.li >= r.ncoll) begin
                n.bj = '0; n.ret = BRD; n.state = CSTART;
            end
        end

        // ---------------------------------------------- backtrack to level bt (returns to ret)
        CSTART: begin
            if (r.dl <= r.bt) n.state = r.ret;
            else begin tl_ra = r.bt + 1'b1; n.state = CLIM; end
        end
        CLIM: begin
            n.lim = tl_rd; n.ci = {1'b0, r.tsize} - 1'b1; n.cb_v = 0; n.cc_v = 0; n.state = CLOOP;
        end
        CLOOP: begin
            // stage C is sat_vmtf's stamp compare (it reads the stamp in stage B)
            n.cc_v = r.cb_v; n.cc_var = vof(tr_rd);
            if (r.cb_v) begin
                val_we = 1; val_wa = vof(tr_rd); val_wd = {1'b0, !tr_rd[0]};
                q_ua = 1; q_ua_var = vof(tr_rd);
            end
            if (!r.ci[VW] && r.ci[VW-1:0] >= r.lim) begin
                tr_ra = r.ci[VW-1:0]; n.cb_v = 1; n.ci = r.ci - 1'b1;
            end else n.cb_v = 0;
            if (!r.cb_v && !r.cc_v && !(!r.ci[VW] && r.ci[VW-1:0] >= r.lim)) begin
                n.tsize = r.lim; n.qhead = r.lim; n.dl = r.bt; n.state = r.ret;
            end
        end

        // ---------------------------------------------- VMTF bumps, in the order analysis met them
        BRD: begin
            if (r.bj == r.nbump) n.state = LN0;
            else begin bb_ra = r.bj; n.state = BV; end
        end
        BV: begin
            q_bump = 1; q_bump_var = bb_rd; val_ra = q_val_ra; n.state = BWAIT;
        end
        BWAIT: begin                               // sat_vmtf moves the variable to the end
            val_ra = q_val_ra;
            if (q_renum) begin tr_v_c = 1; tr_kind = "N"; end
            if (q_done) begin n.bj = r.bj + 1'b1; n.state = BRD; end
        end

        // ---------------------------------------------- learn the clause, assert the UIP
        LN0: if (pf_ok) begin
            pf_push = 1; pf_tok = {T_A, {LW{1'b0}}};
            tr_v_c = 1; tr_kind = "L"; tr_a = 32'(r.bt); tr_b = 32'(r.lbd); tr_c = 32'(r.ncoll) + 1;
            n.state = (r.ncoll == '0) ? LNU : LN1;
        end
        LNU: if (pf_ok) begin
            pf_push = 1; pf_tok = {T_LIT, r.uip};
            tr_lv_c = 1; tr_lit = r.uip;
            n.state = LNE;
        end
        LNE: if (pf_ok) begin
            pf_push = 1; pf_tok = {T_END, {LW{1'b0}}};
            as_en = 1; as_lit = r.uip; as_rsn = NONE;
            n.state = POST;
        end
        LN1: if (pf_ok) begin
            pf_push = 1; pf_tok = {T_LIT, r.uip};
            tr_lv_c = 1; tr_lit = r.uip;
            w0_we = 1; w0_wa = r.ncl; w0_wd = r.uip;
            lb_ra = r.j;
            n.state = LN2;
        end
        LN2: begin
            lb_ra = r.j;
            if (pf_ok) begin
                pf_push = 1; pf_tok = {T_LIT, lb_lit};
                tr_lv_c = 1; tr_lit = lb_lit;
                w1_we = 1; w1_wa = r.ncl; w1_wd = lb_lit;
                hi_we = 1; hi_wa = r.ncl; hi_wd = {r.lfree[AW-1:0], r.ncoll + 1'b1, r.lbd, 1'b1};
                n.w1lit = lb_lit; n.li = '0; n.wcnt = '0; n.xb_v = 0;
                n.state = LNCP;
            end
        end
        LNCP: begin
            if (r.xb_v) begin
                lt_we = 1; lt_wa = AW'(r.lfree + AW'(r.wcnt)); lt_wd = lb_lit;
                n.wcnt = r.wcnt + 1'b1;
                pf_push = 1; pf_tok = {T_LIT, lb_lit};
                tr_lv_c = 1; tr_lit = lb_lit;
            end
            n.xb_v = 0;
            if (r.li < r.ncoll && pf_room) begin
                if (r.li != r.j) begin lb_ra = r.li; n.xb_v = 1; end
                n.li = r.li + 1'b1;
            end
            if (!r.xb_v && r.li >= r.ncoll) n.state = LNH0;
        end
        LNH0: begin
            hd_ra = r.uip;
            if (pf_ok) begin
                pf_push = 1; pf_tok = {T_END, {LW{1'b0}}};
                n.state = LNH1;
            end
        end
        LNH1: begin
            n0_we = 1; n0_wa = r.ncl; n0_wd = hd_rd;
            hd_we = 1; hd_wa = r.uip; hd_wd = r.ncl;
            hd_ra = r.w1lit;
            n.state = LNH2;
        end
        LNH2: begin
            n1_we = 1; n1_wa = r.ncl; n1_wd = hd_rd;
            hd_we = 1; hd_wa = r.w1lit; hd_wd = r.ncl;
            n.ncl = r.ncl + 1'b1; n.nlearnt = r.nlearnt + 1'b1;
            n.lfree = r.lfree + (AW+1)'(r.ncoll) - 1'b1;
            as_en = 1; as_lit = r.uip; as_rsn = r.ncl;
            n.state = POST;
        end
        POST: begin
            // the memories full again fewer than UNIT conflicts after the last time, 256 times
            // in a row: MEMORY (the solver would only churn, a reduction every few conflicts;
            // one quick refill alone is normal when the originals leave room for few clauses)
            if (!room && r.fgap != '0 && r.fq == 8'hFF) begin
                n.result = R_MEM; n.state = FIN;
            end else if (20'(r.nlearnt) >= r.maxl || !room) begin
                if (!room) begin
                    n.fgap = (UNITL+1)'(1) << UNITL;
                    n.fq = (r.fgap != '0) ? r.fq + 1'b1 : 8'd0;
                end
                n.bt = '0; n.ret = RSTART; n.state = CSTART;
            end else n.state = PNEXT;
        end

        // ---------------------------------------------- reduce the learnt clauses (at level 0)
        RSTART: begin
            n.tight = !room;
            n.rc = '0; n.rnew = r.norig; n.rlw = r.lorig; n.ci = '0;
            n.state = RCLR;
        end
        RCLR: begin
            // the learnt clauses kept: the newer half, rounded down when tight so that every
            // tight round drops at least one (nlearnt >> 1 kept a lone learnt clause, and the
            // reduction repeated forever, deaf to the limit and to stop). From the tight flop:
            // first used in RHDR2, after at least two clocks here
            n.keep_from = r.norig + CW'(({1'b0, r.nlearnt} + (CW+1)'(r.tight)) >> 1);
            hd_we = 1; hd_wa = r.ci[LW-1:0]; hd_wd = NONE;
            n.ci = r.ci + 1'b1;
            if (r.ci[LW-1:0] == {r.nv, 1'b1}) n.state = RHDR;
        end
        RHDR: begin
            if (r.rc == r.ncl) n.state = REND;
            else begin h_ra = r.rc; n.state = RHDR2; end
        end
        RHDR2: begin
            n.w0 = w0_rd; n.w1 = w1_rd; n.start = hi_start; n.len = hi_len; n.rlbd = hi_lbd;
            if (r.rc < r.norig) begin n.d = r.rc; n.state = RLINK0; end
            else if (!((hi_lbd <= 6'd2 && !r.tight) || r.rc >= r.keep_from)) begin
                if (r.proof) n.state = RDEL0;
                else begin n.rc = r.rc + 1'b1; n.state = RHDR; end
            end else begin
                n.d = r.rnew;
                w0_we = 1; w0_wa = r.rnew; w0_wd = w0_rd;
                w1_we = 1; w1_wa = r.rnew; w1_wd = w1_rd;
                hi_we = 1; hi_wa = r.rnew; hi_wd = {r.rlw[AW-1:0], hi_len, hi_lbd, 1'b1};
                n.si = '0; n.vb = 0;
                n.state = RCOPY;
            end
        end
        RCOPY: begin
            if (r.vb) begin lt_we = 1; lt_wa = AW'(r.rlw + AW'(r.ib)); lt_wd = lt_rd; end
            if (r.si < r.len - 2) begin
                lt_ra = r.start + AW'(r.si); n.vb = 1; n.ib = r.si; n.si = r.si + 1'b1;
            end else n.vb = 0;
            if (!r.vb && !(r.si < r.len - 2)) begin
                n.rlw = r.rlw + (AW+1)'(r.len) - 2'd2; n.rnew = r.rnew + 1'b1;
                n.state = RLINK0;
            end
        end
        RDEL0: if (pf_ok) begin pf_push = 1; pf_tok = {T_D, {LW{1'b0}}}; n.state = RDEL1; end
        RDEL1: if (pf_ok) begin pf_push = 1; pf_tok = {T_LIT, r.w0}; n.state = RDEL2; end
        RDEL2: if (pf_ok) begin
            pf_push = 1; pf_tok = {T_LIT, r.w1}; n.si = '0; n.vb = 0; n.state = RDELL;
        end
        RDELL: begin
            if (r.vb) begin pf_push = 1; pf_tok = {T_LIT, lt_rd}; end
            n.vb = 0;
            if (r.si < r.len - 2 && pf_room) begin
                lt_ra = r.start + AW'(r.si); n.vb = 1; n.si = r.si + 1'b1;
            end
            if (!r.vb && !(r.si < r.len - 2)) n.state = RDELE;
        end
        RDELE: if (pf_ok) begin
            pf_push = 1; pf_tok = {T_END, {LW{1'b0}}}; n.rc = r.rc + 1'b1; n.state = RHDR;
        end
        RLINK0: begin hd_ra = r.w0; n.state = RLINK1; end
        RLINK1: begin
            n0_we = 1; n0_wa = r.d; n0_wd = hd_rd;
            hd_we = 1; hd_wa = r.w0; hd_wd = r.d;
            hd_ra = r.w1;
            n.state = RLINK2;
        end
        RLINK2: begin
            n1_we = 1; n1_wa = r.d; n1_wd = hd_rd;
            hd_we = 1; hd_wa = r.w1; hd_wd = r.d;
            n.rc = r.rc + 1'b1;
            n.state = RHDR;
        end
        REND: begin
            n.nlearnt = r.rnew - r.norig; n.ncl = r.rnew; n.lfree = r.rlw;
            n.red = r.red + 1'b1;
            if (!r.tight) n.maxl = (r.maxl + (r.maxl >> 3) < r.maxl) ? 20'hFFFFF : r.maxl + (r.maxl >> 3);
            tr_v_c = 1; tr_kind = "G"; tr_a = 32'(r.rnew); tr_b = 32'(r.rlw);
            n.state = REND2;
        end
        REND2: begin
            if (room) n.state = PNEXT;
            else if (r.nlearnt == '0) begin n.result = R_MEM; n.state = FIN; end
            else n.state = RSTART;
        end

        // ---------------------------------------------- decisions
        DEC: begin
            if (stop || (r.limit != '0 && r.conf >= r.limit)) begin
                n.result = R_LIMIT; n.state = FIN;
            end else if (r.conf - r.rs_conf >= (32'(r.lv) << UNITL)) begin
                n.bt = '0; n.ret = DEC2; n.state = CSTART;
            end else n.state = PICK;
        end
        DEC2: begin
            n.rs_conf = r.conf;
            if ((r.lu & (~r.lu + 1'b1)) == r.lv) begin n.lu = r.lu + 1'b1; n.lv = 16'd1; end
            else n.lv = r.lv << 1;
            n.rest = r.rest + 1'b1;
            tr_v_c = 1; tr_kind = "S";
            n.state = PICK;
        end
        PICK: begin
            q_pick = 1; val_ra = q_val_ra; n.state = PWAIT;
        end
        PWAIT: begin                               // sat_vmtf walks back from search
            val_ra = q_val_ra;
            if (q_done) begin
                if (q_var == '0) begin n.rc = '0; n.state = KHDR; end
                else begin
                    n.dec = r.dec + 1'b1;
                    n.dl = r.dl + 1'b1;
                    tl_we = 1; tl_wa = r.dl + 1'b1; tl_wd = r.tsize;
                    as_en = 1; as_lit = {q_var, !q_pol}; as_rsn = NONE; as_lev = r.dl + 1'b1;
                    tr_v_c = 1; tr_kind = "D"; tr_a = 32'(q_var); tr_b = 32'(q_pol);
                    n.state = PNEXT;
                end
            end
        end

        // ---------------------------------------------- check the model against every clause
        KHDR: begin
            if (r.rc == r.norig) begin n.result = R_SAT; n.state = FIN; end
            else begin h_ra = r.rc; n.state = KV0; end
        end
        KV0: begin
            n.w0 = w0_rd; n.w1 = w1_rd; n.start = hi_start; n.len = hi_len;
            val_ra = vof(w0_rd); n.state = KV1;
        end
        KV1: begin
            if (is_t(val_rd, r.w0)) begin n.rc = r.rc + 1'b1; n.state = KHDR; end
            else begin val_ra = vof(r.w1); n.state = KV2; end
        end
        KV2: begin
            if (is_t(val_rd, r.w1)) begin n.rc = r.rc + 1'b1; n.state = KHDR; end
            else begin n.si = '0; n.state = KSC; end
        end
        KSC: begin
            if (r.si == r.len - 2) begin n.result = R_CHECK; n.state = FIN; end
            else begin lt_ra = r.start + AW'(r.si); n.state = KSC2; end
        end
        KSC2: begin val_ra = vof(lt_rd); n.lc = lt_rd; n.state = KSC3; end
        KSC3: begin
            if (is_t(val_rd, r.lc)) begin n.rc = r.rc + 1'b1; n.state = KHDR; end
            else begin n.si = r.si + 1'b1; n.state = KSC; end
        end

        // ---------------------------------------------- finish
        FINP: if (pf_ok) begin pf_push = 1; pf_tok = {T_A, {LW{1'b0}}}; n.state = FINP2; end
        FINP2: if (pf_ok) begin pf_push = 1; pf_tok = {T_END, {LW{1'b0}}}; n.state = FIN; end
        FIN: begin
            done_c = 1; n.loaded = 0; n.state = IDLE;
            tr_v_c = 1; tr_kind = "R"; tr_a = 32'(r.result);
        end
        default: n.state = IDLE;
        endcase

        if (as_en) begin
            val_we = 1; val_wa = vof(as_lit); val_wd = {1'b1, !as_lit[0]};
            vr_we = 1; vr_wa = vof(as_lit); vr_wd = {as_lev, as_rsn};
            tr_we = 1; tr_wa = r.tsize; tr_wd = as_lit;
            n.tsize = r.tsize + 1'b1;
        end

        if (ld_start) begin
            n.state = CLR; n.ci = '0; n.nv = ld_nv;
            n.ncl = '0; n.norig = '0; n.nlearnt = '0; n.lfree = '0; n.lorig = '0;
            n.status = ld_bad ? R_LOAD : 3'd0; n.loaded = 1; n.dl = '0; n.tsize = '0; n.qhead = '0;
            n.ln = '0; n.taut = 0; n.proof = 0;
        end
    end

    // a go pulse waits (with its settings) until the solver takes it
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            go_p <= 0; g_limit <= '0; g_maxl <= '0; g_proof <= 0;
        end else if (go) begin
            go_p <= 1; g_limit <= go_limit; g_maxl <= go_maxl; g_proof <= go_proof;
        end else if (ld_start || (ce && r.state == GO)) go_p <= 0;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            r <= '0;
            r.state <= IDLE;
        end else if (ce || ld_start) r <= n;
    end

    assign done  = done_c && ce;
    assign tr_v  = tr_v_c && ce;
    assign tr_lv = tr_lv_c && ce;
    assign searching = !(r.state == IDLE || r.state == LWAIT || r.state == CLR || r.state == LMARK ||
                         r.state == LUNM0 || r.state == LUNM1 || r.state == LUNMR || r.state == LUNMW ||
                         r.state == LCOMMIT || r.state == LUNIT || r.state == LLINK0 || r.state == LLINK1);
    assign busy   = !(r.state == IDLE || r.state == LWAIT);
    assign result = r.result;
    assign st_conf = r.conf; assign st_dec = r.dec; assign st_prop = r.prop;
    assign st_rest = r.rest; assign st_red = r.red; assign st_cyc = r.cyc; assign st_nv = r.nv;
    assign mr_val = val_rd;
    assign vm_we = val_we && ce; assign vm_var = val_wa; assign vm_val = val_wd;
endmodule
