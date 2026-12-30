// gp_simt (gpu/rtl/gp_simt.sv, guide 74): the GPU's divergence stack, driven the way gp_core
// drives it, one warp of N = 4 threads, a stack of D entries.
// Each clock is one pass of the warp (gp_core's rule): finished (no active thread, stack
// empty) -> launch again; no active thread or pc == rpc -> pop; otherwise execute the
// instruction at pc. Branch conditions are any value for every thread on every pass
// (top-level input cond, so the solver picks them).
//
// Programs (PROG):
//   0  any program: every instruction's kind, target and join are free (chosen once)
//   1  if / else, an if-without-else inside, and an if whose join is the outer join (the
//      "both paths already at the join" case)
//   2  a loop whose threads leave at different trips, with an if / else inside whose else
//      path ends the thread (exit inside divergent code)
//   3  a loop inside a loop, both with per-thread trip counts
// Checked:
//   always (any program, k-induction):
//     a  the active threads are live:              mask & ~alive == 0
//     b  stack empty => every live thread is active and the warp is not diverged
//        (mask == alive, rpc == none): when the warp is back at the outer level no thread
//        is left behind
//     c  the stack never holds more than D entries; the bottom entry is the outer join
//        (rpc none, holds every live thread), the others have a real join pc
//     d  rpc == none exactly when the stack is empty
//   for the structured programs 1-3 (a shadow pc per thread: where that thread would be if it
//   ran alone, one instruction after another, branching on its own condition):
//     e  every thread the warp runs an instruction for is at that instruction, and has not
//        ended: no thread ever runs an instruction out of its own order, skips one or runs
//        one twice
//     f  a thread dies exactly when it executes exit; so when the warp finishes (all
//        threads dead, stack empty) every thread has run to its exit
//   covers: each structured program finishes with its threads split on every branch.
module gp_simt_formal (
    input logic       clk,
    input logic [3:0] cond               // this pass's branch condition, per thread
);
    import gp_pkg::*;
    localparam int N = 4;
`ifndef DEPTH
    localparam int D = 6;
`else
    localparam int D = `DEPTH;
`endif
`ifndef PROG
    localparam int PROG = 0;
`else
    localparam int PROG = `PROG;
`endif
    localparam int P = 16;                // instruction slots (pc 0..15; above: exit)
    localparam logic [1:0] K_STEP = 0, K_BR = 1, K_JMP = 2, K_EXIT = 3;

    logic init = 1'b1;
    always_ff @(posedge clk) init <= 1'b0;

    // ---------------- the program
    logic [1:0]     kind  [P];
    logic [PCW-1:0] tgt   [P];
    logic [PCW-1:0] join_ [P];
    // PROG 0: free, constant (no-init flops that keep their value)
    logic [1:0]     any_kind [P];
    logic [3:0]     any_tgt  [P];
    logic [3:0]     any_join [P];
    always_ff @(posedge clk)
        for (int i = 0; i < P; i++) begin
            any_kind[i] <= any_kind[i]; any_tgt[i] <= any_tgt[i]; any_join[i] <= any_join[i];
        end
    always_comb begin
        for (int i = 0; i < P; i++) begin kind[i] = K_EXIT; tgt[i] = '0; join_[i] = '0; end
        case (PROG)
            1: begin
                // 0: if (c) {           br -> 5 (else), join 9
                // 1:   step
                // 2:   if (c) {         br -> 4, join 4 (no else)
                // 3:     step }
                // 4:   jump 9
                //    } else {
                // 5:   step
                // 6:   if (c) { }       br -> 8, join 8 (empty body: fall-through is 7)
                // 7:   step
                // 8:   if (c) { }       br -> 9, join 9: both paths are at the join already
                //    }
                // 9: step
                // 10: exit
                kind[0] = K_BR;   tgt[0] = 5; join_[0] = 9;
                kind[1] = K_STEP;
                kind[2] = K_BR;   tgt[2] = 4; join_[2] = 4;
                kind[3] = K_STEP;
                kind[4] = K_JMP;  tgt[4] = 9;
                kind[5] = K_STEP;
                kind[6] = K_BR;   tgt[6] = 8; join_[6] = 8;
                kind[7] = K_STEP;
                kind[8] = K_BR;   tgt[8] = 9; join_[8] = 9;
                kind[9] = K_STEP;
                kind[10] = K_EXIT;
            end
            2: begin
                // 0: step
                // 1: while (!c) {       br -> 8 (out), join 8
                // 2:   if (c) {         br -> 5 (else), join 6
                // 3:     step
                // 4:     jump 6
                //      } else
                // 5:     exit
                // 6:   step
                // 7:   jump 1 }
                // 8: step
                // 9: exit
                kind[0] = K_STEP;
                kind[1] = K_BR;   tgt[1] = 8; join_[1] = 8;
                kind[2] = K_BR;   tgt[2] = 5; join_[2] = 6;
                kind[3] = K_STEP;
                kind[4] = K_JMP;  tgt[4] = 6;
                kind[5] = K_EXIT;
                kind[6] = K_STEP;
                kind[7] = K_JMP;  tgt[7] = 1;
                kind[8] = K_STEP;
                kind[9] = K_EXIT;
            end
            3: begin
                // 0: while (!c) {       br -> 7, join 7
                // 1:   step
                // 2:   while (!c) {     br -> 5, join 5
                // 3:     step
                // 4:     jump 2 }
                // 5:   step
                // 6:   jump 0 }
                // 7: exit
                kind[0] = K_BR;   tgt[0] = 7; join_[0] = 7;
                kind[1] = K_STEP;
                kind[2] = K_BR;   tgt[2] = 5; join_[2] = 5;
                kind[3] = K_STEP;
                kind[4] = K_JMP;  tgt[4] = 2;
                kind[5] = K_STEP;
                kind[6] = K_JMP;  tgt[6] = 0;
                kind[7] = K_EXIT;
            end
            default:
                for (int i = 0; i < P; i++) begin
                    kind[i] = any_kind[i]; tgt[i] = PCW'(any_tgt[i]); join_[i] = PCW'(any_join[i]);
                end
        endcase
    end

    // ---------------- the warp
    logic [PCW-1:0]  pc;
    logic [N-1:0]    mask, alive;
    logic [RPCW-1:0] rpc;
    logic [4:0]      sp;
    logic [PCW-1:0]  st_pc   [D];
    logic [N-1:0]    st_mask [D];
    logic [RPCW-1:0] st_rpc  [D];
    logic            st_x    [D];         // ghost: entry is a join entry (else a waiting path)

    logic fin, do_pop, do_exec;
    assign fin     = mask == '0 && sp == '0;
    assign do_pop  = !fin && (mask == '0 || {1'b0, pc} == rpc);
    assign do_exec = !fin && !do_pop;

    logic [1:0]     k;
    logic           in_rom;
    assign in_rom = pc < PCW'(P);
    assign k = in_rom ? kind[pc[3:0]] : K_EXIT;

    logic [4:0]      spm, sp1;
    assign spm = sp - 5'd1;
    assign sp1 = sp + 5'd1;
    logic [PCW-1:0]  pc_n, e0_pc, e1_pc;
    logic [N-1:0]    mask_n, alive_n, e0_mask, e1_mask;
    logic [RPCW-1:0] rpc_n, e0_rpc, e1_rpc;
    logic [4:0]      sp_n;
    logic            we0, we1, ovf;
    gp_simt_pre_t pre;
    gp_simt_pre #(.D (D)) dut_pre (.pc, .rpc, .sp, .target (in_rom ? tgt[pc[3:0]] : '0),
                                  .reconv (in_rom ? join_[pc[3:0]] : '0), .pre);
    gp_simt #(.N (N), .D (D)) dut (
        .pc, .mask, .alive, .rpc, .sp,
        .launch (fin), .pop (do_pop), .branch (do_exec && (k == K_BR || k == K_JMP)), .ex (do_exec && k == K_EXIT),
        .step (do_exec && k == K_STEP),
        .taken (k == K_JMP ? '1 : cond),
        .target (in_rom ? tgt[pc[3:0]] : '0), .reconv (in_rom ? join_[pc[3:0]] : '0),
        .top_pc (st_pc[spm[$clog2(D)-1:0]]), .top_mask (st_mask[spm[$clog2(D)-1:0]]),
        .top_rpc (st_rpc[spm[$clog2(D)-1:0]]), .pre,
        .pc_n, .mask_n, .alive_n, .rpc_n, .sp_n, .we0, .we1,
        .e0_pc, .e1_pc, .e0_mask, .e1_mask, .e0_rpc, .e1_rpc, .ovf);

    always_ff @(posedge clk) begin
        if (init) begin
            pc <= '0; mask <= '1; alive <= '1; rpc <= RPC_NONE; sp <= '0;
        end else begin
            pc <= pc_n; mask <= mask_n; alive <= alive_n; rpc <= rpc_n; sp <= sp_n;
            if (we0) begin
                st_pc[sp[$clog2(D)-1:0]] <= e0_pc; st_mask[sp[$clog2(D)-1:0]] <= e0_mask; st_rpc[sp[$clog2(D)-1:0]] <= e0_rpc;
                st_x[sp[$clog2(D)-1:0]] <= {1'b0, join_[pc[3:0]]} != rpc;
            end
            if (we1) begin
                st_x[sp1[$clog2(D)-1:0]] <= 1'b0;
                st_pc[sp1[$clog2(D)-1:0]] <= e1_pc; st_mask[sp1[$clog2(D)-1:0]] <= e1_mask;
                st_rpc[sp1[$clog2(D)-1:0]] <= e1_rpc;
            end
        end
    end

    // ---------------- shadow pcs: each thread on its own
    logic [PCW-1:0] sh   [N];
    logic [N-1:0]   ended;
    always_ff @(posedge clk) begin
        if (init || fin) begin
            for (int l = 0; l < N; l++) sh[l] <= '0;
            ended <= '0;
        end else if (do_exec) begin
            for (int l = 0; l < N; l++)
                if (mask[l]) begin
                    case (k)
                        K_BR:    sh[l] <= cond[l] ? tgt[pc[3:0]] : pc + 1'b1;
                        K_JMP:   sh[l] <= tgt[pc[3:0]];
                        K_EXIT:  ended[l] <= 1'b1;
                        default: sh[l] <= pc + 1'b1;
                    endcase
                end
        end
    end

    logic killed;                          // the warp overflowed its stack since its launch
    always_ff @(posedge clk)
        if (init || fin) killed <= 1'b0;
        else if (ovf) killed <= 1'b1;

    // ---------------- invariants that make the thread-order check inductive
    // well-formed stack: walking up from the bottom, a join entry opens a region that joins
    // at its pc (and remembers the outer join in its rpc); a waiting path belongs to the
    // region it was pushed in (its rpc is that region's join); the warp's rpc is the join
    // of the innermost region.
    // owner: a live thread belongs to the topmost of (entries 0..sp-1, the warp itself) whose
    // mask holds it, and its shadow pc is that owner's pc: active threads are at pc, waiting
    // paths at their pc, threads that reached a join at the join.
    logic [RPCW-1:0] ctx [D+1];
    logic            wf;
    logic [N-1:0]    own_ok;
    always_comb begin
        wf = 1'b1;
        ctx[0] = RPC_NONE;
        for (int i = 0; i < D; i++) begin
            ctx[i+1] = ctx[i];
            if (5'(i) < sp) begin
                if (st_rpc[i] != ctx[i]) wf = 1'b0;
                // regions nest: a join entry's join comes strictly before the enclosing join
                if (st_x[i] && {1'b0, st_pc[i]} >= ctx[i]) wf = 1'b0;
                if (st_x[i]) ctx[i+1] = {1'b0, st_pc[i]};
                else if (ctx[i] == RPC_NONE) wf = 1'b0;
            end
        end
        if (rpc != ctx[sp]) wf = 1'b0;
        for (int l = 0; l < N; l++) begin
            logic [PCW-1:0] opc;
            logic           has;
            opc = '0; has = 1'b0;
            for (int i = 0; i < D; i++)
                if (5'(i) < sp && st_mask[i][l]) begin opc = st_pc[i]; has = 1'b1; end
            if (mask[l]) begin opc = pc; has = 1'b1; end
            own_ok[l] = !alive[l] || (has && sh[l] == opc);
        end
    end
    // every pc in the state is one the program can produce: the warp's pc is in the program,
    // a join entry's pc and the warp's rpc are some branch's join, a waiting path's pc is
    // some branch's target
    // a region: the code from a branch at b to its join j (b itself for a loop's test)
    function automatic logic in_region(input logic [RPCW-1:0] j, input logic [PCW-1:0] p);
        for (int b = 0; b < P; b++)
            if (kind[b] == K_BR && j == {1'b0, join_[b]} && PCW'(b) <= p && p <= join_[b]) return 1'b1;
        return 1'b0;
    endfunction
    // a waiting path is the taken side of some branch: its pc that branch's target, its rpc that branch's join
    function automatic logic is_wait(input logic [PCW-1:0] p, input logic [RPCW-1:0] j);
        for (int b = 0; b < P; b++)
            if (kind[b] == K_BR && p == tgt[b] && j == {1'b0, join_[b]} && tgt[b] != join_[b]) return 1'b1;
        return 1'b0;
    endfunction
    logic pcs_ok;
    always_comb begin
        pcs_ok = pc < PCW'(P) && (rpc == RPC_NONE || in_region(rpc, pc));
        for (int i = 0; i < D; i++)
            if (5'(i) < sp) begin
                if (st_x[i] && !in_region({1'b0, st_pc[i]}, pc)) pcs_ok = 1'b0;
                if (!st_x[i] && !is_wait(st_pc[i], st_rpc[i])) pcs_ok = 1'b0;
            end
        for (int l = 0; l < N; l++) if (sh[l] >= PCW'(P)) pcs_ok = 1'b0;
    end
    // a waiting path's threads are in no entry above it and not active; a join entry holds
    // every live thread of the entries above it and of the warp (they all meet at its join)
    logic disj;
    always_comb begin
        disj = 1'b1;
        for (int i = 0; i < D; i++)
            if (5'(i) < sp && st_x[i]) begin
                if ((mask & alive & ~st_mask[i]) != '0) disj = 1'b0;
                for (int j = i + 1; j < D; j++)
                    if (5'(j) < sp && (st_mask[j] & alive & ~st_mask[i]) != '0) disj = 1'b0;
            end
        for (int i = 0; i < D; i++)
            if (5'(i) < sp && !st_x[i]) begin
                if ((st_mask[i] & mask & alive) != '0) disj = 1'b0;
                for (int j = i + 1; j < D; j++)
                    if (5'(j) < sp && (st_mask[i] & st_mask[j] & alive) != '0) disj = 1'b0;
            end
    end

    // ---------------- properties
    always_comb if (!init) begin
        // a
        assert ((mask & ~alive) == '0);
        // b, d
        if (sp == '0) begin
            assert (mask == alive);
            assert (rpc == RPC_NONE);
        end else
            assert (rpc != RPC_NONE);
        // c
        assert (sp <= 5'(D));
        if (sp != '0) begin
            assert (st_rpc[0] == RPC_NONE);
            assert ((alive & ~st_mask[0]) == '0);
        end
        for (int i = 1; i < D; i++)
            if (5'(i) < sp) assert (st_rpc[i] != RPC_NONE);
        if (PROG != 0) begin
            // e
            if (do_exec)
                for (int l = 0; l < N; l++)
                    if (mask[l]) begin
                        assert (sh[l] == pc);
                        assert (!ended[l]);
                    end
            // f
            if (!killed) assert (ended == ~alive);
            // the strengthening invariants (a killed warp has nothing left: it relaunches next)
            if (killed) assert (fin && alive == '0);
            if (!killed) begin
                assert (wf);
                assert (own_ok == '1);
                assert (disj);
                assert (pcs_ok);
            end
        end
    end

    // ---------------- covers
    logic split_seen;                     // a pass whose threads went both ways
    always_ff @(posedge clk)
        if (init || fin) split_seen <= 1'b0;
        else if (do_exec && k == K_BR && (cond & mask) != '0 && (~cond & mask) != '0) split_seen <= 1'b1;
    logic [3:0] depth_seen;
    always_ff @(posedge clk)
        if (init || fin) depth_seen <= '0;
        else if (4'(sp) > depth_seen) depth_seen <= 4'(sp);
    always_comb if (!init) begin
        cover (fin && split_seen && depth_seen >= 4'd2);
        // program 3 nests two loops: its stack never holds more than 2 entries
        cover (fin && depth_seen >= (PROG == 3 ? 4'd2 : 4'd3));
    end
endmodule
