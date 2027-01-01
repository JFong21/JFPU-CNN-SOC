// rl_core on its own, learning from a seed with no speed limit: every decision's action, reward and
// done, every curve point, and the network's weights at the end, for dv/test_core.py to check
// against rl_model.Agent(fixed=True).
//   +seed=N  +decisions=N  +demo=N (ask for a demo forward pass every N clocks, 0 = never)
//   +restart_at=N (start again from seed+1 after N decisions; the log then starts over)
`timescale 1ns/1ps
module rl_core_tb;
    import rl_pkg::*;
    logic clk = 1'b0, rst_n = 1'b0;
    always #5 clk = !clk;
    logic        restart = 1'b0, run_ok = 1'b0, demo_req = 1'b0;
    logic [15:0] seed_in = 16'd1;
    logic        dec_pulse, demo_ack, pt_v, ready, busy;
    logic [1:0]  demo_a;
    logic signed [15:0] demo_q [3];
    st_t         train_st, demo_st;
    logic [6:0]  pt_exam, pt_train;
    logic [31:0] t;
    logic [15:0] seed, eps;
    logic [2:0]  lr;
    rl_core dut (.*);

    logic ready_seen = 1'b0;               // (registers hold random values until the first reset clock)
    always @(posedge clk) if (rst_n && ready) ready_seen <= 1'b1;
    int  fd, n_dec = 0, decisions, demo_every, restart_at, ndemo = 0;
    longint cyc = 0, c0 = 0;
    initial begin
        if (!$value$plusargs("seed=%d", seed_in)) seed_in = 16'd1;
        if (!$value$plusargs("decisions=%d", decisions)) decisions = 3000;
        if (!$value$plusargs("demo=%d", demo_every)) demo_every = 0;
        if (!$value$plusargs("restart_at=%d", restart_at)) restart_at = 0;
        fd = $fopen("core.log", "w");
        demo_st = '0;
        repeat (3) @(posedge clk);
        rst_n = 1'b1;
        // the core comes out of reset learning from seed 1: restart with ours
        @(posedge clk); wait (ready);
        @(posedge clk); restart = 1'b1;
        @(posedge clk); wait (!ready); restart = 1'b0;
        $fwrite(fd, "R %0d\n", seed_in);
        wait (ready);
        c0 = cyc;
        run_ok = 1'b1;
    end
    always @(posedge clk) cyc <= cyc + 1;
    // demo requests: a made-up state each time
    int dcnt = 0;
    always @(posedge clk) if (rst_n && ready && demo_every != 0) begin
        dcnt <= dcnt + 1;
        if (!demo_req && dcnt % demo_every == demo_every - 1) begin
            demo_req <= 1'b1;
            demo_st <= {8'(8 + $urandom_range(144)), 1'($urandom_range(1)), 4'($urandom_range(12) - 6), 7'(4 * $urandom_range(28)), 8'(8 + $urandom_range(144))};
        end
        if (demo_ack) begin
            demo_req <= 1'b0;
            ndemo <= ndemo + 1;
            $fwrite(fd, "Q %0d %0d %0d %0d %0d %0d\n", t, demo_st, demo_a, demo_q[0], demo_q[1], demo_q[2]);
        end
    end
    always @(posedge clk) if (rst_n && ready_seen) begin
        if (dec_pulse) begin
            $fwrite(fd, "D %0d %0d %0d %0d\n", t, dut.act_a, dut.act_r, dut.act_d);
            n_dec = n_dec + 1;
            if (n_dec == decisions) run_ok <= 1'b0;
            if (restart_at != 0 && n_dec == restart_at) begin
                seed_in <= seed_in + 16'd1;
                restart <= 1'b1;
            end
        end
        if (restart && !ready && n_dec != 0) begin
            restart <= 1'b0;
            $fwrite(fd, "R %0d\n", seed_in);
        end
        if (dut.tsv && $test$plusargs("trace")) $fwrite(fd, "T %0d %0d %0d h0=%0d z0=%0d\n", dut.ph, dut.ttag, dut.tsum, dut.g_lane[0].u_lane.hb[32], dut.g_lane[0].u_lane.z);
        if ($test$plusargs("states") && dut.s != dut.s_q_dbg) $display("%0d s=%0d", cyc, dut.s);
        if (pt_v) $fwrite(fd, "P %0d %0d\n", pt_exam, pt_train);
        if (n_dec >= decisions && !run_ok && !busy && dut.s == dut.S_IDLE && !demo_req) begin
            $fwrite(fd, "C %0d %0d\n", cyc - c0, n_dec);
            for (int a = 0; a < 3; a++) $fwrite(fd, "B %0d %0d\n", a, dut.b2[a]);
            dump_w();
            $fclose(fd);
            $finish;
        end
    end
    task automatic dump_w();
        `define LANE_W(J) for (int i = 0; i < NP; i++) $fwrite(fd, "W %0d %0d %0d\n", J, i, dut.g_lane[J].u_lane.w[i]);
        `include "rl_core_tb_dump.svh"
    endtask
endmodule
