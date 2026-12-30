// The GPU's shader core: 8 warp slots of 16 threads on 16 lanes, issuing round robin (an
// 8-clock barrel: clock c of a frame belongs to slot c mod 8). It draws one frame per `go`:
// every block of 16 pixels of the W x H picture runs the program once, in raster order, and
// each finished block's 16 staged pixels go to the framebuffer in one write.
// Behaviour (bit and clock exact) is gpu/model/gp_model.py's; the divergence rules are in
// gp_simt.sv.
//
// Pipeline of a pass (clock P0 = issue):
//   P0  slot w = clock mod 8: decide launch / finish / pop / execute from w's state;
//       instruction memory read at pc; a launch takes the next block now
//   P1  decode; register file addresses to the lanes; divergence stack top read
//   P2  operands out of the register files; immediate, function, special register
//   P3  lanes compute (ALU, branch condition, pixel colour, constant memory address)
//   P4  warp state update for w (gp_simt), stack pushes, pixel staging, block finish
//       (framebuffer write), counters
//   P5..P7  result picked and written to the register file (lanes)
module gp_core
    import gp_pkg::*;
#(
    parameter int    W         = 320,
    parameter int    H         = 240,
    parameter string IMEM_INIT = "",
    parameter string CMEM_INIT = ""
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        go,                    // start a frame (ignored while busy)
    input  logic        stop,                 // stop now: every warp dropped
    input  logic [31:0] t,                     // frame number, sampled with go
    input  logic [15:0] sw,
    input  logic [3:0]  btn,
    output logic        busy,
    output logic        done,                  // one clock: the frame is in the framebuffer
    // framebuffer writes: one block (16 pixels of a row) at a time
    output logic                  fb_we,
    output logic [(W*H/NL > 1 ? $clog2(W*H/NL) : 1)-1:0] fb_addr,
    output logic [NL*12-1:0]      fb_d,        // lane i's pixel in bits 12i+11..12i
    // program loading
    input  logic        iw,
    input  logic [10:0] iwa,
    input  logic [31:0] iwd,
    input  logic        cw,
    input  logic [9:0]  cwa,
    input  logic [31:0] cwd,
    // statistics of the last whole frame (updated with done)
    output logic [31:0] st_cycles,
    output logic [31:0] st_instrs,
    output logic [31:0] st_laneops,
    output logic [31:0] st_pops,
    output logic [1:0]  err                    // held until the next frame start: [0] undefined opcode,
                                               // [1] stack overflow (gp_gpu holds them until 'G')
);
    localparam int NBLK = W * H / NL;
    localparam int BPR  = W / NL;
    localparam int BW   = $clog2(NBLK + 1);   // block counter (reaches NBLK)
    localparam int AW   = NBLK > 1 ? $clog2(NBLK) : 1;
    localparam int XW   = BPR > 1 ? $clog2(BPR) : 1;
    localparam int YW   = H > 1 ? $clog2(H) : 1;
    localparam logic [NL-1:0] FULL = '1;

    // ---------------- instruction memory
    logic [31:0] imem [IMEM];
    initial begin
        for (int i = 0; i < IMEM; i++) imem[i] = '0;
        if (IMEM_INIT != "") $readmemh(IMEM_INIT, imem);
    end

    // ---------------- frame state
    logic          run;
    logic [31:0]   cnt;
    logic [2:0]    slot;
    logic [BW-1:0] nxt;
    logic [XW-1:0] nbx;
    logic [YW-1:0] nby;
    logic [31:0]   t_q;
    logic [15:0]   sw_q;
    logic [3:0]    btn_q;
    assign slot = cnt[2:0];

    // ---------------- warp state
    logic           act   [NW];
    logic [AW-1:0]  blk   [NW];
    logic [XW-1:0]  bx    [NW];
    logic [YW-1:0]  by    [NW];
    logic [PCW-1:0] pc    [NW];
    logic [NL-1:0]  mask  [NW];
    logic [NL-1:0]  alive [NW];
    logic [RPCW-1:0] rpc  [NW];
    logic [4:0]     sp    [NW];
    logic [11:0]    stage [NW][NL];

    // ---------------- P0: what does slot w do on this pass
    logic [2:0] w0;
    logic       more, k_launch, k_finish, k_pop, k_exec;
    assign w0    = slot;
    assign more  = nxt != BW'(NBLK);
    always_comb begin
        k_launch = 1'b0; k_finish = 1'b0; k_pop = 1'b0; k_exec = 1'b0;
        if (run) begin
            if (!act[w0])                                   k_launch = more;
            else if (mask[w0] == '0 && sp[w0] == '0)       begin k_finish = 1'b1; k_launch = more; end
            else if (mask[w0] == '0 || {1'b0, pc[w0]} == rpc[w0]) k_pop = 1'b1;
            else                                            k_exec = 1'b1;
        end
    end
    logic [31:0] imem_q;
    always_ff @(posedge clk) imem_q <= imem[pc[w0]];
    always_ff @(posedge clk) if (iw) imem[iwa] <= iwd;

    // pass record carried down the pipeline
    typedef struct packed {
        logic          v;            // the pass does something
        logic [2:0]    w;
        logic          launch, finish, pop, exec;
        logic [AW-1:0] nb;           // launched block
        logic [XW-1:0] nbx;
        logic [YW-1:0] nby;
        logic [NL-1:0] m;            // active threads at issue
    } pass_t;
    pass_t p1, p2, p3, p4;

    // popcount for the lane-op counter
    function automatic logic [4:0] popc(input logic [NL-1:0] v);
        logic [4:0] s;
        s = '0;
        for (int i = 0; i < NL; i++) s = s + 5'(v[i]);
        return s;
    endfunction

    logic [4:0] done_sr;
    logic [31:0] c_instrs, c_laneops, c_pops;      // running counts, copied to st_* at the end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            run <= 1'b0; cnt <= '0; nxt <= '0; nbx <= '0; nby <= '0; t_q <= '0; sw_q <= '0; btn_q <= '0;
            p1 <= '0;
            for (int i = 0; i < NW; i++) act[i] <= 1'b0;
            st_instrs <= '0; st_laneops <= '0; st_pops <= '0; st_cycles <= '0;
            c_instrs <= '0; c_laneops <= '0; c_pops <= '0;
        end else begin
            p1 <= '0;
            if (stop) begin
                run <= 1'b0;
                for (int i = 0; i < NW; i++) act[i] <= 1'b0;
            end else if (go && !busy) begin
                run <= 1'b1; cnt <= '0; nxt <= '0; nbx <= '0; nby <= '0;
                t_q <= t; sw_q <= sw; btn_q <= btn;
                c_instrs <= '0; c_laneops <= '0; c_pops <= '0;
            end else if (run) begin
                cnt <= cnt + 1'b1;
                p1.v <= k_launch | k_finish | k_pop | k_exec;
                p1.w <= w0;
                p1.launch <= k_launch; p1.finish <= k_finish; p1.pop <= k_pop; p1.exec <= k_exec;
                p1.nb <= AW'(nxt); p1.nbx <= nbx; p1.nby <= nby;
                p1.m <= mask[w0];
                if (k_launch) begin
                    act[w0] <= 1'b1;
                    nxt <= nxt + 1'b1;
                    if (nbx == XW'(BPR - 1)) begin nbx <= '0; nby <= nby + 1'b1; end
                    else nbx <= nbx + 1'b1;
                end
                if (k_exec) begin
                    c_instrs  <= c_instrs + 1'b1;
                    c_laneops <= c_laneops + 32'(popc(mask[w0]));
                end
                if (k_pop) c_pops <= c_pops + 1'b1;
                if (p4.v && p4.finish && !p4.launch) act[p4.w] <= 1'b0;
                // the frame is over once every block was launched and every slot is free
                if (!more && act_none) begin
                    run <= 1'b0;
                    st_cycles <= cnt;
                    st_instrs <= c_instrs; st_laneops <= c_laneops; st_pops <= c_pops;
                end
            end
        end
    end
    logic act_none;
    always_comb begin
        act_none = 1'b1;
        for (int i = 0; i < NW; i++) if (act[i]) act_none = 1'b0;
    end
    assign busy = run;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) done_sr <= '0; else done_sr <= {done_sr[3:0], run && !stop && !more && act_none};
    assign done = done_sr[0];

    // ---------------- P1: decode, register addresses, stack read
    logic [5:0]  op1;
    logic [3:0]  rd1, rs11, rs21, brs1;
    assign op1  = imem_q[31:26];
    assign rd1  = imem_q[25:22];
    assign rs11 = imem_q[21:18];
    assign rs21 = imem_q[17:14];
    assign brs1 = imem_q[25:22];
    logic is_r1, is_i1, is_br1;
    assign is_r1  = op1[5:4] == 2'b00 && op1 <= OP_SEQ;
    assign is_i1  = op1[5:3] == 3'b010;
    assign is_br1 = op1 == OP_BZ || op1 == OP_BNZ;
    logic [6:0] ra1, ra2;
    assign ra1 = {p1.w, is_br1 ? brs1 : rs11};
    assign ra2 = {p1.w, rs21};

    // divergence stack: two banks (even / odd entries) so a split can push two entries at once
    localparam int SROWS = NW * DEPTH / 2;
    sent_t sbank0 [SROWS];
    sent_t sbank1 [SROWS];
    logic [4:0] sp1m;
    sent_t top2;
    assign sp1m = sp[p1.w] - 5'd1;
    always_ff @(posedge clk) begin
        logic [$clog2(SROWS)-1:0] row;
        row  = {p1.w, sp1m[3:1]};
        top2 <= sp1m[0] ? sbank1[row] : sbank0[row];
    end

    typedef struct packed {
        logic [5:0]  op;
        logic [3:0]  rd;
        logic        legal;
        logic        wr;          // writes rd
        logic        br, bnz, ex, pix;
        logic [3:0]  fn;
        logic        use_imm;
        logic [31:0] imm;
        logic [1:0]  rsel;
        logic [4:0]  sh;
        logic [3:0]  spr;
        logic [PCW-1:0] target, reconv;
    } dec_t;
    dec_t d1, d2, d3, d4, d5, d6;
    always_comb begin
        d1 = '0;
        d1.op = op1; d1.rd = rd1; d1.sh = imem_q[13:9];
        d1.target = imem_q[21:11]; d1.reconv = imem_q[10:0];
        d1.spr = imem_q[3:0];
        d1.fn = op1[3:0];
        d1.imm = {{14{imem_q[17]}}, imem_q[17:0]};
        d1.legal = 1'b1;
        if (is_r1) begin
            d1.wr = 1'b1;
            d1.rsel = (op1 == OP_MUL) ? RS_MUL : RS_ALU;
        end else if (is_i1) begin
            d1.wr = 1'b1; d1.use_imm = 1'b1;
            case (op1[2:0])                     // addi andi ori xori slli srli srai slti
                3'd0: d1.fn = F_ADD;  3'd1: d1.fn = F_AND;  3'd2: d1.fn = F_OR;   3'd3: d1.fn = F_XOR;
                3'd4: d1.fn = F_SLL;  3'd5: d1.fn = F_SRL;  3'd6: d1.fn = F_SRA;  default: d1.fn = F_SLT;
            endcase
        end else begin
            case (op1)
                OP_LUI:  begin d1.wr = 1'b1; d1.use_imm = 1'b1; d1.fn = F_PASS; d1.imm = {imem_q[21:0], 10'd0}; end
                OP_LD:   begin d1.wr = 1'b1; d1.rsel = RS_LD; end
                OP_SPR:  begin d1.wr = 1'b1; d1.rsel = RS_SPR; end
                OP_PIX:  d1.pix = 1'b1;
                OP_BZ:   d1.br = 1'b1;
                OP_BNZ:  begin d1.br = 1'b1; d1.bnz = 1'b1; end
                OP_EXIT: d1.ex = 1'b1;
                default: d1.legal = 1'b0;
            endcase
        end
        if (op1 == 6'h0E || op1 == 6'h0F) begin d1.legal = 1'b0; d1.wr = 1'b0; end
        if (!p1.exec) d1 = '0;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            p2 <= '0; p3 <= '0; p4 <= '0;
        end else begin
            p2 <= stop ? '0 : p1;
            p3 <= stop ? '0 : p2;
            p4 <= stop ? '0 : p3;
        end
    end
    always_ff @(posedge clk) begin
        d2 <= d1; d3 <= d2; d4 <= d3; d5 <= d4; d6 <= d5;
    end

    // ---------------- P2: special register value (uniform part)
    logic [31:0] spr3;
    logic        sprl3;
    always_ff @(posedge clk) begin
        case (d2.spr)
            4'd0:    spr3 <= 32'({bx[p2.w], 4'd0});
            4'd1:    spr3 <= 32'(by[p2.w]);
            4'd2:    spr3 <= t_q;
            4'd3:    spr3 <= 32'(sw_q);
            4'd4:    spr3 <= 32'(btn_q);
            4'd6:    spr3 <= 32'(p2.w);
            4'd7:    spr3 <= 32'(W);
            4'd8:    spr3 <= 32'(H);
            default: spr3 <= '0;
        endcase
        sprl3 <= d2.spr == 4'd0 || d2.spr == 4'd5;
    end
    logic [31:0] spr4, spr5, spr6;
    logic        sprl4, sprl5, sprl6;
    always_ff @(posedge clk) begin
        spr4 <= spr3; spr5 <= spr4; spr6 <= spr5;
        sprl4 <= sprl3; sprl5 <= sprl4; sprl6 <= sprl5;
    end

    // P7 write enable / address (active threads of the pass)
    logic [NL-1:0] m5, m6, m7;
    logic          we7;
    logic [6:0]    wa7;
    logic [2:0]    w5, w6;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            m5 <= '0; m6 <= '0; m7 <= '0; we7 <= 1'b0; wa7 <= '0; w5 <= '0; w6 <= '0;
        end else begin
            m5 <= p4.m; m6 <= m5; m7 <= m6;
            w5 <= p4.w; w6 <= w5;
            we7 <= d6.wr && d6.rd != 4'd0 && !stop && wr6v;
            wa7 <= {w6, d6.rd};
        end
    end
    logic wr5v, wr6v;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin wr5v <= 1'b0; wr6v <= 1'b0; end
        else begin wr5v <= p4.v && !stop; wr6v <= wr5v && !stop; end

    // ---------------- lanes
    logic [NL-1:0] cond4;
    logic [11:0]   color4 [NL];
    for (genvar i = 0; i < NL; i++) begin : g_lane
        gp_lane #(.LANE (i), .CMEM_INIT (CMEM_INIT)) u_lane (
            .clk, .ra1, .ra2,
            .fn (d3.fn), .use_imm (d3.use_imm), .imm (d3.imm),
            .cond (cond4[i]), .color (color4[i]),
            .rsel (d6.rsel), .sh (d6.sh), .spr (spr6), .spr_lane (sprl6),
            .we (we7 && m7[i]), .wa (wa7),
            .cw, .cwa, .cwd);
    end

    // ---------------- P4: warp state update
    logic [2:0]     w4;
    assign w4 = p4.w;
    logic [PCW-1:0]  pc_n;
    logic [NL-1:0]   mask_n, alive_n;
    logic [RPCW-1:0] rpc_n;
    logic [4:0]      sp_n;
    logic            we0, we1, ovf;
    logic [PCW-1:0]  e0_pc, e1_pc;
    logic [NL-1:0]   e0_mask, e1_mask;
    logic [RPCW-1:0] e0_rpc, e1_rpc;
    // the warp's state, read one clock early (P3): its last update was 8 clocks ago, at its
    // previous P4, so nothing changes it in between; this takes the 8:1 slot select (and the
    // sp + 1 of the second push) off the update path
    logic [PCW-1:0]  pc4;
    logic [NL-1:0]   mask4, alive4;
    logic [RPCW-1:0] rpc4;
    logic [4:0]      sp4, sp4p1;
    gp_simt_pre_t pre3, pre4;
    gp_simt_pre u_pre (.pc (pc[p3.w]), .rpc (rpc[p3.w]), .sp (sp[p3.w]), .target (d3.target),
                       .reconv (d3.reconv), .pre (pre3));
    always_ff @(posedge clk) begin
        pc4 <= pc[p3.w]; mask4 <= mask[p3.w]; alive4 <= alive[p3.w]; rpc4 <= rpc[p3.w];
        sp4 <= sp[p3.w]; sp4p1 <= sp[p3.w] + 5'd1; pre4 <= pre3;
    end
    gp_simt u_simt (
        .pc (pc4), .mask (mask4), .alive (alive4), .rpc (rpc4), .sp (sp4),
        .launch (p4.launch), .pop (p4.pop), .branch (d4.br), .ex (d4.ex), .step (p4.exec && !d4.br && !d4.ex),
        .taken (d4.bnz ? ~cond4 : cond4), .target (d4.target), .reconv (d4.reconv),
        .top_pc (top4.pc), .top_mask (top4.mask), .top_rpc (top4.rpc), .pre (pre4),
        .pc_n, .mask_n, .alive_n, .rpc_n, .sp_n, .we0, .we1,
        .e0_pc, .e1_pc, .e0_mask, .e1_mask, .e0_rpc, .e1_rpc, .ovf);
    sent_t top3, top4;
    always_ff @(posedge clk) begin top3 <= top2; top4 <= top3; end

    logic upd;
    assign upd = p4.v && (p4.launch || p4.pop || p4.exec);
    always_ff @(posedge clk) begin
        if (p4.v && p4.launch) begin
            blk[w4] <= p4.nb; bx[w4] <= p4.nbx; by[w4] <= p4.nby;
            for (int i = 0; i < NL; i++) stage[w4][i] <= '0;
        end
        if (p4.v && p4.exec && d4.pix)
            for (int i = 0; i < NL; i++) if (p4.m[i]) stage[w4][i] <= color4[i];
    end

    // P5: the new warp state and the pushes are written one clock after gp_simt (so its logic
    // ends at a plain register, not at the 8-slot write select). The warp next reads its
    // state at its next P0, three clocks later, and its stack at P1.
    // the two pushes of a split always go to different banks (entries sp and sp + 1), so each
    // bank has one write port: bank b takes whichever of the two entries has its parity
    logic            upd5, bw0, bw1;
    logic [2:0]      w5s;
    logic [PCW-1:0]  pc5;
    logic [NL-1:0]   mask5, alive5;
    logic [RPCW-1:0] rpc5;
    logic [4:0]      sp5;
    logic [5:0]      brow0, brow1;
    sent_t           bd0, bd1;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) upd5 <= 1'b0;
        else        upd5 <= upd && !stop;
    always_ff @(posedge clk) begin
        w5s <= w4; pc5 <= pc_n; mask5 <= mask_n; alive5 <= alive_n; rpc5 <= rpc_n; sp5 <= sp_n;
        // entry sp4 is e0 (if we0), entry sp4 + 1 is e1 (if we1)
        bw0   <= upd && !stop && (sp4[0] ? we1 : we0);
        bw1   <= upd && !stop && (sp4[0] ? we0 : we1);
        brow0 <= {w4, sp4[0] ? sp4p1[3:1] : sp4[3:1]};
        brow1 <= {w4, sp4[0] ? sp4[3:1] : sp4p1[3:1]};
        bd0   <= sp4[0] ? {e1_pc, e1_mask, e1_rpc} : {e0_pc, e0_mask, e0_rpc};
        bd1   <= sp4[0] ? {e0_pc, e0_mask, e0_rpc} : {e1_pc, e1_mask, e1_rpc};
    end
    always_ff @(posedge clk) begin
        if (upd5) begin
            pc[w5s] <= pc5; mask[w5s] <= mask5; alive[w5s] <= alive5; rpc[w5s] <= rpc5; sp[w5s] <= sp5;
        end
    end
    always_ff @(posedge clk) if (bw0) sbank0[brow0] <= bd0;
    always_ff @(posedge clk) if (bw1) sbank1[brow1] <= bd1;

    // finished block -> framebuffer
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fb_we <= 1'b0; fb_addr <= '0; err <= '0;
        end else begin
            fb_we <= p4.v && p4.finish && !stop;
            fb_addr <= blk[w4];
            if (upd && ovf) err[1] <= 1'b1;
            if (p4.v && p4.exec && !d4.legal) err[0] <= 1'b1;
            if (go && !busy) err <= '0;
        end
    end
    always_ff @(posedge clk)
        for (int i = 0; i < NL; i++) fb_d[12*i +: 12] <= stage[w4][i];
endmodule
