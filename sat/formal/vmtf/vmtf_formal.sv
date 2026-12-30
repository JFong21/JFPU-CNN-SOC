// Formal harness for sat/rtl/sat_vmtf.sv (the solver's VMTF decision queue): up to 2^VW-1
// variables, STW-bit stamps (3 bits: the list is renumbered every few bumps), the clock enable
// free. vmtf.sby proves it for VW=2 and VW=3 (abc pdr) and covers renumbering and picks.
//
// The harness plays the solver: after a start with any nv and the clear loop, it assigns any
// variable at any time, unassigns assigned ones through ua (back to back if it likes, as
// backtracking does), and bumps any variable or picks whenever the queue is idle. It holds the
// queue's memories (PREV, NEXT, STAMP with the solver's one-clock reads) and the VAL memory.
// Proven for every such run (unbounded), whenever the queue is idle:
//   a_list    PREV/NEXT are one doubly-linked list over 1..nv from first to last, stamps grow
//             strictly along it, the newest is enq, and stamps are 1..enq
//   a_search  search is a variable, sstamp is its stamp, and every variable with a newer stamp
//             is assigned (the invariant that makes the walk find the newest unassigned one)
// and at the end of each command:
//   a_pick    a pick gives 0 only if every variable is assigned, else an unassigned variable with
//             its saved phase, and every variable newer than it is assigned
//   a_bump    a bump leaves the variable last (and search if it is unassigned)
module sat_vmtf_formal #(
    parameter int VW = 3, STW = 4
)(
    input logic          clk,
    input logic          ce,
    input logic [VW-1:0] nv_in,
    input logic          do_assign, do_ua, do_bump, do_pick,
    input logic [VW-1:0] var_in,
    input logic          pol_in
);
    localparam int N = 1 << VW;
    // the queue needs nv + 1 <= the largest stamp (a bump after a renumbering gives nv + 1)
    localparam int NVMAX = ((1 << STW) - 2 < N - 1) ? (1 << STW) - 2 : N - 1;
    logic rst_n = 0;
    always_ff @(posedge clk) rst_n <= 1;

    // phases: 0 reset, 1 start, 2 clear loop, 3 running
    logic [1:0] ph = 0;
    logic [VW-1:0] nv, ci;
    logic start, init_we;
    assign start   = ph == 1;
    assign init_we = ph == 2 && ce;

    logic idle, done, pol, renum, ua_v, bump_v, pick_v;
    logic [VW-1:0] pick_var, ua_var, bump_var, val_ra, q_ra, pr_wa, nx_wa, sm_wa, pr_wd, nx_wd;
    logic [STW-1:0] sm_wd;
    logic pr_we, nx_we, sm_we;
    logic [VW-1:0] pr_rd, nx_rd;
    logic [STW-1:0] sm_rd;
    logic [1:0] val_rd;

    // memories (sat_ram behaviour: write and registered read, both only with ce)
    logic [VW-1:0]  prev [N];
    logic [VW-1:0]  next [N];
    logic [STW-1:0] stamp [N];
    logic [N-1:0]   asg, phs;               // VAL as flops: assigned, saved phase (packed, no loop)
    always_ff @(posedge clk) if (ce) begin
        if (pr_we) prev[pr_wa] <= pr_wd;
        if (nx_we) next[nx_wa] <= nx_wd;
        if (sm_we) stamp[sm_wa] <= sm_wd;
        pr_rd <= prev[q_ra]; nx_rd <= next[q_ra]; sm_rd <= stamp[q_ra];
        val_rd <= {asg[val_ra], phs[val_ra]};
    end

    // the solver's side
    logic busy = 0, ua_last = 0;            // a command is running; an ua was issued last clock
    logic [VW-1:0] bv;                          // the variable being bumped
    logic       picking;
    wire  free  = ph == 3 && idle && !busy;
    wire  vok   = var_in != '0 && var_in <= nv;
    assign ua_v     = free && do_ua && vok && asg[var_in] && ce;
    assign ua_var   = var_in;
    assign bump_v   = free && !ua_last && do_bump && !do_ua && vok;
    assign bump_var = var_in;
    assign pick_v   = free && !ua_last && do_pick && !do_ua && !do_bump;

    always_ff @(posedge clk) begin
        if (rst_n) begin
            if (ph == 0) begin ph <= 1; nv <= (nv_in == '0) ? VW'(1) : (32'(nv_in) > NVMAX) ? VW'(NVMAX) : nv_in; end
            else if (ph == 1) begin ph <= 2; ci <= '0; asg <= '0; phs <= '0; end
            else if (ph == 2) begin if (ce) begin ci <= ci + 1'b1; if (ci == nv) ph <= 3; end end
            else if (ce) begin
                ua_last <= ua_v;
                if (ua_v) asg[var_in] <= 1'b0;
                else if (free && do_assign && vok && !asg[var_in] && !do_bump && !do_pick)
                    begin asg[var_in] <= 1'b1; phs[var_in] <= pol_in; end
                if (bump_v) begin busy <= 1; bv <= var_in; picking <= 0; end
                if (pick_v) begin busy <= 1; picking <= 1; end
                if (done) busy <= 0;
            end
        end
    end

    sat_vmtf #(.VW (VW), .STW (STW)) dut (
        .clk, .rst_n, .ce, .start, .nv, .init_we, .init_i (ci), .ua_v, .ua_var, .bump_v, .bump_var,
        .pick_v, .idle, .done, .pick_var, .pick_pol (pol), .renum, .pr_we, .nx_we, .sm_we, .pr_wa,
        .nx_wa, .sm_wa, .pr_wd, .nx_wd, .sm_wd, .q_ra, .pr_rd, .nx_rd, .sm_rd, .val_ra, .val_rd);

    // ------------------------------------------------------------ properties
    function automatic logic in_range(input logic [VW-1:0] v);
        return v != '0 && v <= nv;
    endfunction
    logic list_ok, search_ok;
    always_comb begin
        list_ok = in_range(dut.first) && in_range(dut.last) && stamp[dut.last] == dut.enq &&
                  prev[dut.first] == '0 && next[dut.last] == '0;
        search_ok = in_range(dut.search) && dut.sstamp == stamp[dut.search];
        for (int v = 1; v < N; v++) if (VW'(v) <= nv) begin
            if ((prev[v] == '0) != (VW'(v) == dut.first)) list_ok = 0;
            if ((next[v] == '0) != (VW'(v) == dut.last)) list_ok = 0;
            if (next[v] != '0 && !(in_range(next[v]) && prev[next[v]] == VW'(v) && stamp[next[v]] > stamp[v])) list_ok = 0;
            if (prev[v] != '0 && !(in_range(prev[v]) && next[prev[v]] == VW'(v))) list_ok = 0;
            if (stamp[v] == '0 || stamp[v] > dut.enq) list_ok = 0;
            if (stamp[v] > dut.sstamp && !asg[v]) search_ok = 0;
        end
    end
    logic pick_ok;
    always_comb begin
        pick_ok = 1;
        if (pick_var == '0) begin
            for (int v = 1; v < N; v++) if (VW'(v) <= nv && !asg[v]) pick_ok = 0;
        end else begin
            if (!in_range(pick_var) || asg[pick_var] || pol != phs[pick_var]) pick_ok = 0;
            for (int v = 1; v < N; v++)
                if (VW'(v) <= nv && stamp[v] > stamp[pick_var] && !asg[v]) pick_ok = 0;
        end
    end

    always_ff @(posedge clk) begin
        if (rst_n && ph == 3 && idle && !busy && !ua_last) begin
            a_list:   assert (list_ok);
            a_search: assert (search_ok);
        end
        if (rst_n && ph == 3 && done && picking) a_pick: assert (pick_ok);
        if (rst_n && ph == 3 && done && !picking) a_bump: assert (dut.last == bv && (asg[bv] || dut.search == bv));
    end
    always_ff @(posedge clk) if (rst_n) begin
        c_renum: cover (ph == 3 && renum && nv == VW'(N - 3));
        c_pick:  cover (ph == 3 && done && picking && pick_var != '0 && pick_var != nv);
    end
endmodule
