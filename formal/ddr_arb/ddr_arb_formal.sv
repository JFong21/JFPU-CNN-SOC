// ddr_arb (rtl/ddr/ddr_arb.sv): every read answer goes to the port that asked for it, in order,
// and a CPU reset drops the answers to the CPU's reads still in flight - so the CPU never takes
// the answer to a read it made before the reset for one it made after (guide 37).
//
// The bridge is free: it takes commands when it likes and answers reads in order, any number of
// cycles later. Both ports ask when they like; the CPU's port (B) resets whenever the solver
// wants, for as long as it wants, with reads in flight (it asks nothing while in reset, as
// rv32i_core's flops are reset). A shadow queue records each read the bridge took: whose it is,
// and whether B has reset since (stale). Then
//   - an answer goes to A exactly when the oldest read is A's
//   - it goes to B exactly when the oldest read is B's and not stale, and B isn't in reset
// With the counters' invariants (b_out, b_orphans against the shadow queue) this proves for any
// length of run (k-induction), not just a bounded one.
module ddr_arb_formal #(
    parameter int DEPTH = 4
)(
    input logic          clk,
    input logic          b_rst_n,
    input logic          a_valid, a_we,
    input logic [3:0]    a_addr,
    input logic          b_valid, b_we,
    input logic [3:0]    b_addr,
    input logic          c_ready,
    input logic          r_valid
);
    localparam int PW = $clog2(DEPTH);

    // the link resets once, at the start
    logic init = 1'b1;
    always_ff @(posedge clk) init <= 1'b0;
    logic rst_n;
    assign rst_n = !init;

    logic a_ready, a_rvalid, b_ready, b_rvalid, c_valid, c_we;
    logic [3:0] c_addr;
    logic [127:0] c_wdata;
    logic [15:0] c_wbe;

    ddr_arb #(.AW(4), .DEPTH(DEPTH)) dut (
        .clk, .rst_n, .b_rst_n,
        .a_valid, .a_ready, .a_we, .a_addr, .a_wdata(128'd1), .a_wbe(16'hFFFF), .a_rvalid,
        .b_valid, .b_ready, .b_we, .b_addr, .b_wdata(128'd2), .b_wbe(16'h00FF), .b_rvalid,
        .c_valid, .c_ready, .c_we, .c_addr, .c_wdata, .c_wbe, .r_valid
    );

    // ---- the shadow queue, in the arbiter's own slots
    logic [DEPTH-1:0] sh_own;           // 1: B's read
    logic [DEPTH-1:0] sh_stale;         // B has reset since this read went out
    logic [DEPTH-1:0] live;             // the slot holds a read in flight
    logic [PW:0]   n;                   // reads in flight
    logic [PW-1:0] wp, rp;
    logic          push;
    assign push = c_valid && c_ready && !c_we;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            n  <= '0;
            wp <= '0;
            rp <= '0;
        end else begin
            n <= n + (PW+1)'(push) - (PW+1)'(r_valid);
            if (push)    wp <= wp + 1'b1;
            if (r_valid) rp <= rp + 1'b1;
        end
        for (int i = 0; i < DEPTH; i++) begin
            if (rst_n && push && PW'(i) == wp) begin
                sh_own[i]   <= dut.pick_b;
                sh_stale[i] <= 1'b0;
            end else if (!b_rst_n)
                sh_stale[i] <= 1'b1;
        end
    end

    // which slots are in flight, and the counts the arbiter should be keeping
    logic [PW:0] n_b, n_stale;
    always_comb begin
        n_b = '0;
        n_stale = '0;
        for (int i = 0; i < DEPTH; i++) begin
            logic [PW-1:0] slot, age;
            slot = PW'(i);
            age  = slot - rp;
            live[i] = {1'b0, age} < n;
        end
        for (int i = 0; i < DEPTH; i++)
            if (live[i] && sh_own[i]) begin
                n_b = n_b + 1'b1;
                if (sh_stale[i]) n_stale = n_stale + 1'b1;
            end
    end

    // ---- the environment
    always_comb begin
        assume (b_rst_n || !b_valid);                   // the CPU asks nothing in reset
        assume (!r_valid || n != '0);                   // the bridge answers only reads it took
        assume (!push || n < (PW+1)'(DEPTH - 1));       // the ports keep fewer than DEPTH in flight
    end

    // ---- the checks
    always_comb if (rst_n) begin
        // commands: B first, nothing lost or invented
        assert (c_valid == (a_valid || b_valid));
        if (b_valid) assert (c_we == b_we && c_addr == b_addr && c_wdata == 128'd2 && c_wbe == 16'h00FF);
        else if (a_valid) assert (c_we == a_we && c_addr == a_addr && c_wdata == 128'd1 && c_wbe == 16'hFFFF);
        assert (b_ready == (c_ready && b_valid));
        assert (!a_valid || a_ready == (c_ready && !b_valid));
        // answers
        if (r_valid) begin
            assert (a_rvalid == !sh_own[rp]);
            assert (b_rvalid == (sh_own[rp] && !sh_stale[rp] && b_rst_n));
        end else begin
            assert (!a_rvalid && !b_rvalid);
        end
        // the arbiter's state against the shadow (what makes the induction go through)
        assert (dut.wp == wp && dut.rp == rp);
        assert (dut.b_out == n_b);
        assert (dut.b_orphans == n_stale);
        assert (n < (PW+1)'(DEPTH));
        assert (wp == rp + PW'(n));
        if (dut.b_rst_q) assert (n_stale == n_b);       // a reset makes every B read stale
        for (int i = 0; i < DEPTH; i++)
            if (live[i]) assert (dut.own[i] == sh_own[i]);
        // stale reads are all older than fresh ones: a B read older than a stale one is stale
        for (int i = 0; i < DEPTH; i++)
            for (int j = 0; j < DEPTH; j++)
                if (live[i] && live[j] && PW'(PW'(i) - rp) < PW'(PW'(j) - rp) &&
                    sh_own[i] && sh_own[j] && sh_stale[j])
                    assert (sh_stale[i]);
    end

    // ---- covers: a stale answer dropped, then a fresh one for B after the reset
    logic dropped;
    always_ff @(posedge clk)
        if (!rst_n) dropped <= 1'b0;
        else if (r_valid && sh_own[rp] && sh_stale[rp] && b_rst_n) dropped <= 1'b1;
    always_comb if (rst_n) begin
        cover (dropped && b_rvalid);
        cover (r_valid && sh_own[rp] && sh_stale[rp] && b_rst_n && n == 3'd3);
    end
endmodule
