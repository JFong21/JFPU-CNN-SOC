// odl (learn/rtl/odl.sv, guide 50): the engine's bus contract and sequencing, for any run. The CPU
// writes and reads anything whenever it likes and starts commands at will; 2 sample slots.
// Proved:
//   - every request is acked the next cycle and nothing else is (soc_bus's slow_rd relies on it)
//   - while BUSY the CPU changes nothing: no RAM write enable, no register, label or bias write
//     takes; CTRL is ignored
//   - the state machine walks FWD -> drain -> MAX -> EXP -> DIV -> PROB [-> UPD -> drain] -> NEXT
//     with fixed lengths: CYCLES is always exactly (2 NIN + 79) x (steps done) + the clocks into
//     this step (so a TRAIN of COUNT x EPOCHS samples takes 879 x COUNT x EPOCHS clocks at
//     NIN = 400, a FWD 476). Proved here with NIN = 4 (every length is NIN-independent but the two
//     passes), so covers can reach the end of a command
//   - the step bookkeeping (against reference counters in this file, with no multiply: two
//     multiplied variables stall the solver): steps done = epochs done x COUNT + (COUNT - slots left),
//     the slot is SLOT + (COUNT - slots left), its label is LABEL[slot]; DONE comes with
//     STEPS = COUNT x EPOCHS (TRAIN) or 1 (FWD), an empty TRAIN finishes with 0 steps
//   - weights are written back only in the update pass, two features behind the one being read
//     (never the same address); the forward pass never writes them; biases change only in the
//     softmax phase of a TRAIN (its last pipeline stage runs into the update pass's first clock)
// Covers: a 1-slot TRAIN to DONE; a FWD to DONE; a register write dropped while busy.
module odl_formal (
    input logic        clk,
    input logic        stb, we,
    input logic [15:0] a16,
    input logic [31:0] dat_w,
    input logic [3:0]  sel
);
    localparam int NSLOT = 2, NIN = 4, STEP = 2 * NIN + 79;
    // odl's state encoding (st_t)
    localparam logic [3:0] IDLE = 0, FWD = 1, FWD_DRAIN = 2, MAXS = 3, EXPS = 4, DIVS = 5,
                           PROBS = 6, UPD = 7, UPD_DRAIN = 8, NEXT = 9;
    logic init = 1'b1;
    always_ff @(posedge clk) init <= 1'b0;
    logic rst_n;
    assign rst_n = !init;

    logic ack, busy;
    logic [31:0] dat_r, adr;
    assign adr = {16'h1800, a16};

    odl #(.NSLOT(NSLOT), .NIN(NIN)) dut (.clk, .rst_n, .stb, .we, .adr, .dat_w, .sel, .ack, .dat_r, .busy);

    logic [3:0] st;
    assign st = 4'(dut.st);
    // run: the engine is working. BUSY is that or a command waiting its clock to start (go_q:
    // a CTRL write is caught in a flop and the engine starts from it, guide 58)
    logic run;
    assign run = st != IDLE;

    // the clocks into the current step, from the state alone
    logic [9:0] into;
    always_comb begin
        case (st)
            FWD:       into = 10'(dut.i);
            FWD_DRAIN: into = 10'(NIN) + (dut.v1 ? 10'd0 : dut.v2 ? 10'd1 : 10'd2);
            MAXS:      into = 10'(NIN + 3) + 10'(dut.n);
            EXPS:      into = 10'(NIN + 13) + 10'(dut.n);
            DIVS:      into = 10'(NIN + 27) + 10'(dut.n);
            PROBS:     into = 10'(NIN + 62) + 10'(dut.n);
            UPD:       into = 10'(NIN + 75) + 10'(dut.i);
            UPD_DRAIN: into = 10'(2 * NIN + 75) + (dut.v1 ? 10'd0 : dut.v2 ? 10'd1 : 10'd2);
            NEXT:      into = dut.train ? 10'(2 * NIN + 78) : 10'(NIN + 75);
            default:   into = 10'd0;
        endcase
    end
    // steps finished before this one (steps counts up at the end of PROBS)
    logic [31:0] done_steps;
    assign done_steps = (st == UPD || st == UPD_DRAIN || st == NEXT) ? dut.steps - 1 : dut.steps;
    logic [6:0] pos;              // this sample's place in the epoch
    assign pos = dut.r_count - dut.left;
    logic empty_cmd;              // a TRAIN with COUNT or EPOCHS 0
    assign empty_cmd = dut.train && dut.left == 0;

    // a reference count of the steps, with no multiply in it (a multiply of two variables in an
    // assertion stalls the solver): COUNT is added once for each epoch that finishes
    logic [31:0] h_base;          // steps of the epochs before this one
    logic [15:0] h_eps;           // epochs finished
    logic [31:0] h_cyc;           // clocks of the steps before this one: STEP added at each step's end
    logic        h_more;          // NEXT starts another step
    assign h_more = st == NEXT && dut.train && (dut.left > 7'd1 || dut.ep_left > 16'd1);
    always_ff @(posedge clk)
        if (!rst_n || !run) begin
            h_base <= '0;
            h_eps  <= '0;
            h_cyc  <= '0;
        end else begin
            if (st == NEXT && dut.train && dut.left <= 7'd1 && dut.ep_left > 16'd1) begin
                h_base <= h_base + 32'(dut.r_count);
                h_eps  <= h_eps + 16'd1;
            end
            if (h_more) h_cyc <= h_cyc + 32'(STEP);
        end

    logic past_ok = 1'b0;
    always_ff @(posedge clk) past_ok <= rst_n;

    always_comb if (rst_n) begin
        assert (busy == (run || dut.go_q));
        if (dut.go_q) assert (!run);
        assert (st <= NEXT);
        // nothing the CPU writes takes while busy
        if (busy) assert (!dut.x_we);
        // write-back only in the update pass, behind the read
        if (dut.wb_we) begin
            assert (st == UPD || st == UPD_DRAIN);
            if (st == UPD) assert (dut.i2 + 9'd2 == dut.i);
        end
        if (st == FWD || st == FWD_DRAIN || st == MAXS || st == EXPS || st == DIVS || st == PROBS)
            assert (!dut.upd_pass);
        if (st == UPD || st == UPD_DRAIN) assert (dut.upd_pass && dut.train);
        // the lane pipeline: v1 one clock behind the issue, v2 two
        if (st == FWD || st == UPD) begin
            assert (dut.i <= 9'(NIN - 1));
            assert (dut.v1 == (dut.i != 0));
            assert (dut.v2 == (dut.i > 1));
            if (dut.v1) assert (dut.i1 + 9'd1 == dut.i);
            if (dut.v2) assert (dut.i2 + 9'd2 == dut.i);
        end
        if (st == FWD_DRAIN || st == UPD_DRAIN) begin
            assert (dut.i == 9'(NIN - 1));
            assert (!dut.v1 || dut.v2);
            if (dut.v1) assert (dut.i1 == 9'(NIN - 1) && dut.i2 == 9'(NIN - 2));
            if (!dut.v1 && dut.v2) assert (dut.i2 == 9'(NIN - 1));
        end
        if (st == MAXS || st == EXPS || st == DIVS || st == PROBS || st == NEXT || st == IDLE) assert (!dut.v2);
        if (st != FWD && st != UPD && st != FWD_DRAIN && st != UPD_DRAIN) assert (!dut.v1);
        if (st == MAXS) assert (dut.n <= 6'd9);
        if (st == EXPS) assert (dut.n <= 6'd13);
        if (st == DIVS) assert (dut.n <= 6'd34);
        if (st == PROBS) assert (dut.n <= 6'd12);
        // CYCLES: STEP clocks a step, exactly
        if (run && !empty_cmd) assert (dut.cycles == h_cyc + 32'(into));
        if (run && empty_cmd) assert (st == NEXT && dut.cycles == 0 && dut.steps == 0 && dut.ep_left == 0);
        // the bookkeeping
        if (run && !dut.train) assert (dut.cur == dut.r_slot && done_steps == 0 && dut.left == dut.r_count && dut.ep_left == dut.r_epochs);
        if (run && dut.train && !empty_cmd) begin
            assert (dut.left >= 1 && dut.left <= dut.r_count);
            assert (dut.ep_left >= 1 && dut.ep_left <= dut.r_epochs);
            assert (h_eps == dut.r_epochs - dut.ep_left);
            assert (done_steps == h_base + 32'(pos));
            assert (dut.cur == 1'(dut.r_slot + pos));
            assert (dut.y == dut.label[dut.cur]);
        end
    end

    logic ctrl_go, past2_ok = 1'b0;
    assign ctrl_go = !busy && stb && we && a16 == 16'h7000 &&
                     (dat_w[1:0] == 2'b01 || dat_w[1:0] == 2'b10 || dat_w[1:0] == 2'b11);
    always_ff @(posedge clk) past2_ok <= past_ok;
    always_ff @(posedge clk) if (rst_n && past_ok) begin
        assert (ack == $past(stb));
        // DONE: every step taken
        if ($past(run) && !run)
            assert (dut.done && dut.steps == (!dut.train ? 32'd1 :
                    (dut.r_count == 0 || dut.r_epochs == 0) ? 32'd0 : $past(h_base) + 32'(dut.r_count)));
        // CYCLES: STEP clocks for each step (476 = NIN + 76 for a FWD at NIN = 400)
        if ($past(run) && !run && !$past(empty_cmd))
            assert (dut.cycles == $past(h_cyc) + (dut.train ? 32'(STEP) : 32'(NIN + 76)));
        // h_cyc moves exactly when a step finishes (done_steps counts up by one)
        if ($past(run) && run)
            assert ((h_cyc == $past(h_cyc) + 32'(STEP)) == (done_steps == $past(done_steps) + 32'd1)
                    && (done_steps == $past(done_steps) || done_steps == $past(done_steps) + 32'd1));
        // ... and that was every epoch: STEPS = COUNT x EPOCHS
        if ($past(run) && !run && dut.train && dut.r_count != 0 && dut.r_epochs != 0)
            assert ($past(h_eps) + 16'd1 == dut.r_epochs);
        // registers the CPU writes while busy don't change
        if ($past(busy)) begin
            assert (dut.r_slot == $past(dut.r_slot) && dut.r_count == $past(dut.r_count) && dut.r_epochs == $past(dut.r_epochs));
            assert (dut.r_km == $past(dut.r_km) && dut.r_ks == $past(dut.r_ks) && dut.r_lrm == $past(dut.r_lrm));
            assert (dut.r_lrs == $past(dut.r_lrs) && dut.r_blrm == $past(dut.r_blrm) && dut.r_blrs == $past(dut.r_blrs));
            for (int s = 0; s < NSLOT; s++) assert (dut.label[s] == $past(dut.label[s]));
        end
        // biases change only in a TRAIN's softmax phase, whose last stage (pv4) runs one clock
        // past it into UPD, or by the CPU while idle
        if (dut.pv4) assert ($past(st) == PROBS && (st == UPD || st == NEXT || st == PROBS));
        if (dut.pv4 && dut.train) assert (st == UPD || st == PROBS);
        for (int k = 0; k < 10; k++)
            if (dut.bias[k] != $past(dut.bias[k]))
                assert (($past(dut.pv4) && $past(dut.train) && ($past(st) == PROBS || $past(st) == UPD))
                        || ($past(st) == IDLE && $past(stb && we)));
        // a CTRL write shows BUSY (and clears DONE) the cycle after it, and the engine starts
        // the cycle after that
        if ($past(ctrl_go))
            assert (busy && dut.go_q && !run && !dut.done);
        if (past2_ok && $past(ctrl_go, 2))
            assert (run && !dut.done && dut.cycles == 0 && dut.steps == 0);
    end

    // the CPU's weight writes are dropped while busy
    for (genvar k = 0; k < 10; k++) begin : g_w
        always_comb if (rst_n && busy) assert (!dut.g_wram[k].a_we);
    end

    // ---- covers
    logic saw_drop = 1'b0;
    always_ff @(posedge clk) if (busy && stb && we && a16 == 16'h7004) saw_drop <= 1'b1;
    always_ff @(posedge clk) if (rst_n && past_ok) begin
        cover ($past(run) && !run && dut.train && dut.steps == 1);
        cover ($past(run) && !run && !dut.train);
        cover (saw_drop && !busy && dut.done);
    end
endmodule
