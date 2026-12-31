// gx_engine alone: loads stars, sets the count and the settings, runs steps and reads every star
// back, from a stimulus file (gx/dv/test_core.py writes it):
//   C eps2 ks ds k          settings (taken at the next step's start)
//   L i x y z vx vy vz m c  load star i (decimal, signed 32-bit values)
//   N n                     star count
//   S n                     run n steps (want_step held until n step_done pulses)
//   D i cnt                 read stars i .. i+cnt-1 back -> "R i x y z vx vy vz m c"
// Output also: "T steps step_clk" after each S, "RS" lines: each full render pass's stars
// (+rs: the first full pass after each S, as "J j x y z c").
`timescale 1ns/1ps
module gx_engine_tb;
    import gx_pkg::*;
    logic clk = 1'b0, rst_n = 1'b0;
    always #5 clk = !clk;
    cfg_t cfg = CFG_DEF;
    logic want = 1'b0, step_done, stepping;
    logic [31:0] steps, step_clk;
    logic [NW-1:0] n;
    logic svc_req = 1'b0, svc_ack;
    op_t  svc_op = OP_NONE;
    logic [IW-1:0] svc_i = '0;
    logic [NW-1:0] svc_n = '0;
    rec_t svc_rec = '0, svc_q;
    jb_t  rs;
    gx_engine #(.P (`P)) dut (.clk, .rst_n, .cfg, .want_step (want), .step_done, .stepping, .steps, .step_clk, .n,
                     .svc_req, .svc_op, .svc_i, .svc_n, .svc_rec, .svc_ack, .svc_q, .rs);

    task automatic svc(input op_t op, input int i, input int nn, input rec_t r);
        @(negedge clk);
        svc_op = op; svc_i = IW'(i); svc_n = NW'(nn); svc_rec = r; svc_req = 1'b1;
        do @(posedge clk); while (!svc_ack);
        #1 svc_req = 1'b0;
    endtask

    int fo, fi;
    bit grab = 1'b0, grabbing = 1'b0;
    always @(posedge clk) if (rst_n && rs.r) begin
        if (grab && rs.first) begin grabbing = 1'b1; grab = 1'b0; end
        if (grabbing) begin
            $fwrite(fo, "J %0d %0d %0d %0d\n", $signed(rs.x), $signed(rs.y), $signed(rs.z), rs.c);
            if (rs.last) grabbing = 1'b0;
        end
    end
    // a step must never take a request; the chain must never be loaded while it shifts
    always @(posedge clk) if (rst_n) begin
        assert (!(dut.ld0 && dut.ucnt != 0)) else $fatal(1, "chain loaded while shifting");
    end

    initial begin
        string cmd, fin, fout;
        int a, b, c, d, e, f, g, h, i2, k, cnt;
        rec_t r;
        bit rsgrab;
        rsgrab = $test$plusargs("rs");
        if (!$value$plusargs("in=%s", fin)) fin = "stim.txt";
        if (!$value$plusargs("out=%s", fout)) fout = "out.txt";
        fi = $fopen(fin, "r");
        fo = $fopen(fout, "w");
        repeat (3) @(posedge clk);
        rst_n = 1'b1;
        repeat (3) @(posedge clk);
        while ($fscanf(fi, "%s", cmd) == 1) begin
            case (cmd)
                "C": begin void'($fscanf(fi, "%d %d %d %d", a, b, c, d));
                     cfg.eps2 = a; cfg.ks = b; cfg.ds = c; cfg.k = d; end
                "L": begin void'($fscanf(fi, "%d %d %d %d %d %d %d %d %d", k, a, b, c, d, e, f, g, h));
                     r = '{x: a, y: b, z: c, vx: d, vy: e, vz: f, m: g, c: h};
                     svc(OP_LOAD, k, 0, r); end
                "N": begin void'($fscanf(fi, "%d", a)); svc(OP_SETN, 0, a, '0); end
                "S": begin
                    void'($fscanf(fi, "%d", a));
                    @(negedge clk) want = 1'b1;
                    for (int s = 0; s < a; s++) begin
                        do @(negedge clk); while (!step_done);
                        if (s == a - 1) want = 1'b0;
                    end
                    $fwrite(fo, "T %0d %0d\n", steps, step_clk);
                    if (rsgrab) grab = 1'b1;
                    repeat (3) @(posedge clk);
                    while (stepping) @(posedge clk);
                    if (rsgrab) begin
                        while (grab || grabbing) @(posedge clk);
                    end
                end
                "D": begin
                    void'($fscanf(fi, "%d %d", a, cnt));
                    for (int q = 0; q < cnt; q++) begin
                        svc(OP_DUMP, a + q, 0, '0);
                        $fwrite(fo, "R %0d %0d %0d %0d %0d %0d %0d %0d %0d\n", a + q, $signed(svc_q.x), $signed(svc_q.y),
                                $signed(svc_q.z), $signed(svc_q.vx), $signed(svc_q.vy), $signed(svc_q.vz), svc_q.m, svc_q.c);
                    end
                end
                default: $fatal(1, "bad command %s", cmd);
            endcase
        end
        $fclose(fo);
        $finish;
    end
endmodule
