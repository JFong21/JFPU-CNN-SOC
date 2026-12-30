// A warp's control state for its next pass: program counter, active threads, live threads,
// reconvergence pc and the divergence stack (no clock: gp_core registers the outputs, the
// formal harness formal/gp_simt/gp_simt_formal.sv drives it directly). Rules: gpu/model/gp_model.py.
//
//   launch  pc 0, all threads active and live, not diverged, stack empty
//   pop     take the top entry {pc, mask, rpc}; threads that died since stay off
//   exit    the active threads die; no thread is active until the next pop
//   branch  t = taken & mask, n = mask & ~t
//           all one way: just a jump (or not)
//           split: push the join entry {reconv, mask, rpc} unless reconv == rpc (the threads
//           already meet there), then run the paths not already at reconv: fall-through first,
//           the taken path waits on the stack. Too many entries: the warp is killed (ovf).
//   step    any other instruction: pc + 1
// Pushes write entry sp (e0) and sp + 1 (e1).
// gp_simt_pre does the part that doesn't depend on the branch outcome (pc + 1, which paths are
// live, how many pushes, does it fit); gp_core computes it a clock early and registers it.
module gp_simt
    import gp_pkg::*;
#(
    parameter int N = NL,
    parameter int D = DEPTH
)(
    input  logic [PCW-1:0]  pc,
    input  logic [N-1:0]    mask,
    input  logic [N-1:0]    alive,
    input  logic [RPCW-1:0] rpc,
    input  logic [4:0]      sp,
    input  logic            launch,
    input  logic            pop,
    input  logic            branch,
    input  logic            ex,
    input  logic            step,
    input  logic [N-1:0]    taken,            // threads whose branch condition holds
    input  logic [PCW-1:0]  target,
    input  logic [PCW-1:0]  reconv,
    input  logic [PCW-1:0]  top_pc,           // the stack's top entry
    input  logic [N-1:0]    top_mask,
    input  logic [RPCW-1:0] top_rpc,
    input  gp_simt_pre_t    pre,              // gp_simt_pre of the same pc, rpc, sp, target, reconv
    output logic [PCW-1:0]  pc_n,
    output logic [N-1:0]    mask_n,
    output logic [N-1:0]    alive_n,
    output logic [RPCW-1:0] rpc_n,
    output logic [4:0]      sp_n,
    output logic            we0,
    output logic            we1,
    output logic [PCW-1:0]  e0_pc, e1_pc,
    output logic [N-1:0]    e0_mask, e1_mask,
    output logic [RPCW-1:0] e0_rpc, e1_rpc,
    output logic            ovf
);
    logic [PCW-1:0] npc;
    logic [N-1:0]   t, n;
    logic           needx, nlive, tlive, two;
    assign npc   = pre.npc;
    assign needx = pre.needx;
    assign nlive = pre.nlive;
    assign tlive = pre.tlive;
    assign two   = nlive && tlive;
    assign t     = taken & mask;
    assign n     = mask & ~t;

    always_comb begin
        pc_n = pc; mask_n = mask; alive_n = alive; rpc_n = rpc; sp_n = sp;
        we0 = 1'b0; we1 = 1'b0; ovf = 1'b0;
        e0_pc = needx ? reconv : target;  e0_mask = needx ? mask : t;  e0_rpc = needx ? rpc : {1'b0, reconv};
        e1_pc = target;                   e1_mask = t;                 e1_rpc = {1'b0, reconv};
        if (launch) begin
            pc_n = '0; mask_n = '1; alive_n = '1; rpc_n = RPC_NONE; sp_n = '0;
        end else if (pop) begin
            pc_n = top_pc; mask_n = top_mask & alive; rpc_n = top_rpc; sp_n = sp - 5'd1;
        end else if (ex) begin
            alive_n = alive & ~mask; mask_n = '0; pc_n = npc;
        end else if (branch) begin
            if (n == '0)      pc_n = target;
            else if (t == '0) pc_n = npc;
            else if (!pre.fits) begin
                ovf = 1'b1; alive_n = '0; mask_n = '0; sp_n = '0; rpc_n = RPC_NONE;
            end else begin
                we0   = needx || two;
                we1   = needx && two;
                sp_n  = pre.sp_push;
                rpc_n = {1'b0, reconv};
                if (nlive)      begin pc_n = npc;    mask_n = n; end
                else if (tlive) begin pc_n = target; mask_n = t; end
                else            begin pc_n = reconv; end
            end
        end else if (step) begin
            pc_n = npc;
        end
    end
endmodule

module gp_simt_pre
    import gp_pkg::*;
#(
    parameter int D = DEPTH
)(
    input  logic [PCW-1:0]  pc,
    input  logic [RPCW-1:0] rpc,
    input  logic [4:0]      sp,
    input  logic [PCW-1:0]  target,
    input  logic [PCW-1:0]  reconv,
    output gp_simt_pre_t    pre
);
    logic [1:0] npush;
    always_comb begin
        pre.npc   = pc + 1'b1;
        pre.needx = {1'b0, reconv} != rpc;       // the join entry: unless the threads already meet there
        pre.nlive = pre.npc != reconv;            // fall-through path not already at the join
        pre.tlive = target != reconv;             // taken path not already at the join
        npush     = 2'(pre.needx) + 2'(pre.nlive && pre.tlive);
        pre.fits  = 6'(sp) + 6'(npush) <= 6'(D);
        pre.sp_push = sp + 5'(npush);
    end
endmodule
