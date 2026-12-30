// sat_vmtf: the decision queue of the solver (VMTF, "variable move-to-front", as in Kissat).
//
// All variables sit in one doubly-linked list, oldest (first) to newest (last), each with a
// stamp that grows along the list. The memories are outside (the core instantiates them):
//   PREV, NEXT [var]  the links (0 = none)          STAMP [var]  the stamp
// and the registers first, last, enq (the newest stamp), search and sstamp (= STAMP[search]).
//
//   start       a new problem: the list is 1, 2, .., nv (stamps 1..nv); the memories are written
//               one index at a time by init_we / init_i (the core's clear loop)
//   ua_v        variable ua_var was unassigned (backtracking): if its stamp is newer than
//               search's, search moves to it (two clocks: STAMP read, compare)
//   bump_v      move bump_var to the end with stamp enq + 1 (and make it search if unassigned);
//               when enq has reached all ones first renumber the list 1, 2, ... (renum pulse)
//   pick_v      walk back from search to the first unassigned variable: pick_var (0 = all are
//               assigned) with its saved phase pick_pol; search moves there
// Invariant (formal/sat_vmtf proves it by induction): every variable newer than search is
// assigned, so the walk finds the newest unassigned variable. Commands only when idle; done is
// high for one clock (with ce) at the end of a bump or a pick.
// Needs nv <= 2^STW - 2: after a renumbering (1..nv) the bump takes stamp nv + 1.
module sat_vmtf #(
    parameter int VW  = 12,
    parameter int STW = 24
)(
    input  logic           clk,
    input  logic           rst_n,
    input  logic           ce,
    input  logic           start,
    input  logic [VW-1:0]  nv,
    input  logic           init_we,
    input  logic [VW-1:0]  init_i,
    input  logic           ua_v,
    input  logic [VW-1:0]  ua_var,
    input  logic           bump_v,
    input  logic [VW-1:0]  bump_var,
    input  logic           pick_v,
    output logic           idle,
    output logic           done,
    output logic [VW-1:0]  pick_var,
    output logic           pick_pol,
    output logic           renum,
    // memories (read data one clock after the address)
    output logic           pr_we, nx_we, sm_we,
    output logic [VW-1:0]  pr_wa, nx_wa, sm_wa, pr_wd, nx_wd,
    output logic [STW-1:0] sm_wd,
    output logic [VW-1:0]  q_ra,
    input  logic [VW-1:0]  pr_rd, nx_rd,
    input  logic [STW-1:0] sm_rd,
    output logic [VW-1:0]  val_ra,                // the solver's VAL memory, read during commands
    input  logic [1:0]     val_rd
);
    localparam logic [STW-1:0] SMAX = '1;
    typedef enum logic [3:0] {S_IDLE, S_BX, S_BX2, S_BW2, S_BW3, S_RN1, S_RN2, S_PK, S_FIN} st_e;
    st_e            st;
    logic [VW-1:0]  first, last, search, v, pv, nx, rn_u, ps;
    logic           va;
    logic [STW-1:0] sstamp, enq, rn_k;
    logic           ua_q;
    logic [VW-1:0]  ua_var_q;

    assign idle = st == S_IDLE;
    assign done = st == S_FIN && ce;
    assign renum = st == S_RN2 && nx_rd == '0 && ce;

    always_comb begin
        pr_we = 0; nx_we = 0; sm_we = 0; pr_wa = '0; nx_wa = '0; sm_wa = '0;
        pr_wd = '0; nx_wd = '0; sm_wd = '0; q_ra = '0; val_ra = '0;
        if (init_we) begin
            pr_we = 1; pr_wa = init_i; pr_wd = (init_i == '0) ? '0 : init_i - 1'b1;
            nx_we = 1; nx_wa = init_i; nx_wd = (init_i < nv) ? init_i + 1'b1 : '0;
            sm_we = 1; sm_wa = init_i; sm_wd = STW'(init_i);
        end
        unique case (st)
            S_IDLE: begin
                if (ua_v) q_ra = ua_var;
                else if (bump_v) begin q_ra = bump_var; val_ra = bump_var; end
                else if (pick_v) begin q_ra = search; val_ra = search; end
            end
            S_BX2: begin
                if (pv != '0) begin nx_we = 1; nx_wa = pv; nx_wd = nx; end
                pr_we = 1; pr_wa = nx; pr_wd = pv;
                sm_we = 1; sm_wa = v; sm_wd = enq + 1'b1;
            end
            S_BW2: begin
                nx_we = 1; nx_wa = last; nx_wd = v;
                pr_we = 1; pr_wa = v; pr_wd = last;
            end
            S_BW3: begin nx_we = 1; nx_wa = v; nx_wd = '0; end
            S_RN1: begin
                q_ra = rn_u;
                sm_we = 1; sm_wa = rn_u; sm_wd = rn_k + 1'b1;
            end
            S_PK: if (val_rd[1] && pr_rd != '0) begin q_ra = pr_rd; val_ra = pr_rd; end
            default: ;
        endcase
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; first <= '0; last <= '0; search <= '0; v <= '0; pv <= '0; nx <= '0;
            rn_u <= '0; ps <= '0; va <= 0; sstamp <= '0; enq <= '0; rn_k <= '0; ua_q <= 0; ua_var_q <= '0;
            pick_var <= '0; pick_pol <= 0;
        end else if (start) begin
            st <= S_IDLE; first <= 1; last <= nv; search <= nv; sstamp <= STW'(nv); enq <= STW'(nv);
            ua_q <= 0;
        end else if (ce) begin
            // unassign: compare the stamp read last clock
            ua_q <= st == S_IDLE && ua_v;
            ua_var_q <= ua_var;
            if (ua_q && sm_rd > sstamp) begin search <= ua_var_q; sstamp <= sm_rd; end
            unique case (st)
            S_IDLE: begin
                if (ua_v) ;
                else if (bump_v) begin v <= bump_var; st <= S_BX; end
                else if (pick_v) begin
                    if (search == '0) begin pick_var <= '0; st <= S_FIN; end
                    else begin ps <= search; st <= S_PK; end
                end
            end
            S_BX: begin
                pv <= pr_rd; nx <= nx_rd; va <= val_rd[1];
                if (v == last) st <= S_FIN;
                else if (enq == SMAX) begin rn_u <= first; rn_k <= '0; st <= S_RN1; end
                else st <= S_BX2;
            end
            S_BX2: begin
                if (pv == '0) first <= nx;
                enq <= enq + 1'b1;
                st <= S_BW2;
            end
            S_BW2: st <= S_BW3;
            S_BW3: begin
                last <= v;
                // search follows v if v is unassigned; if v is search itself its stamp just
                // changed, so the copy in sstamp must follow too (formal a_search found this)
                if (!va || v == search) begin search <= v; sstamp <= enq; end
                st <= S_FIN;
            end
            S_RN1: begin                          // stamps ran out: renumber the list 1, 2, ...
                if (rn_u == search) sstamp <= rn_k + 1'b1;
                rn_k <= rn_k + 1'b1;
                st <= S_RN2;
            end
            S_RN2: begin
                if (nx_rd == '0) begin enq <= rn_k; st <= S_BX2; end
                else begin rn_u <= nx_rd; st <= S_RN1; end
            end
            S_PK: begin
                if (!val_rd[1]) begin
                    search <= ps; sstamp <= sm_rd; pick_var <= ps; pick_pol <= val_rd[0]; st <= S_FIN;
                end else if (pr_rd == '0) begin
                    pick_var <= '0; st <= S_FIN;
                end else ps <= pr_rd;
            end
            S_FIN: st <= S_IDLE;
            default: st <= S_IDLE;
            endcase
        end
    end
endmodule
