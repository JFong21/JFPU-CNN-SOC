// sr_conv (sr/rtl/sr_conv.sv, guide 78): one streaming 3x3 convolution layer of the upscaler's
// network, with any input (any data, offered on any clock), any output back-pressure, and a new
// frame (start) on any clock. The layer's pipeline has no stall: its design argument is that a
// pixel may start only while at most one older pixel is still waiting to leave, and that the
// requant of the older one is done before the new one's sums finish (COUT / RQ + 3 <= S - 1).
// The data values are the simulation's job (sr/dv/test_conv.py); this checks the rules that the
// argument rests on, for every input and output timing:
//   p_ob      a finished pixel's sums never overwrite sums still waiting for the requant
//   p_hold    an offered output stays, unchanged, until it is taken
//   p_avail   the loader reads a row-buffer word only once the input has written it ...
//   p_ring    ... and before the input has gone round the 4-row ring and overwritten it
//   p_count   pixels started = pixels out + pixels in flight (at most 2), at most W*H a frame
//   p_frame   inputs and outputs a frame never exceed W*H
// Covers: a whole frame out (every pixel), an output held by back-pressure while the next is ready.
// Two shapes (sr_conv.sby): the engine's first layer (1 -> 5 channels, K 1: S = 9 steps, the
// requant just fits: 5 + 3 = 8 = S - 1) and a 2 -> 2, K 1 layer (S = 18) on a 3 x 2 frame.
module sr_conv_formal #(
    parameter int CIN = 1, COUT = 5, K = 1, RQ = 1, W = 3, H = 2
)(
    input logic                clk,
    input logic                start_i,
    input logic                in_valid,
    input logic [CIN*8-1:0]    in_data,
    input logic                out_ready
);
    localparam int G = CIN / K, S = 9 * G, NJ = COUT / RQ;
    logic rst_n = 1'b0;
    always_ff @(posedge clk) rst_n <= 1'b1;
    logic start;
    assign start = start_i && rst_n;

    logic in_ready, out_valid;
    logic [COUT*8-1:0] out_data;
    sr_conv #(.CIN (CIN), .COUT (COUT), .K (K), .RQ (RQ), .LAST (1'b0), .W (W), .H (H), .SH (8)) dut (
        .clk, .rst_n, .start, .in_valid, .in_ready, .in_data, .out_valid, .out_ready, .out_data);

    // ghost counters since the last start
    logic [7:0] g_in, g_take, g_out;
    logic       g_on;                 // a frame has started since reset
    always_ff @(posedge clk) begin
        if (!rst_n) begin g_in <= '0; g_take <= '0; g_out <= '0; g_on <= 1'b0; end
        else if (start) begin g_in <= '0; g_take <= '0; g_out <= '0; g_on <= 1'b1; end
        else begin
            g_in   <= g_in + 8'(in_valid && in_ready);
            g_take <= g_take + 8'(dut.take);
            g_out  <= g_out + 8'(out_valid && out_ready);
        end
    end
    logic              ov_q, or_q, st_q;
    logic [COUT*8-1:0] od_q;
    always_ff @(posedge clk) begin ov_q <= out_valid; or_q <= out_ready; od_q <= out_data; st_q <= start; end

    always_comb if (rst_n && !start) begin
        p_ob:    assert (!dut.acc_done || !dut.ob_full || (dut.rq_on && int'(dut.j) == NJ - 1));
        p_avail: assert (!(dut.f_on && dut.fk != 2'd3 && dut.f_avail && !dut.f_zero) ||
                         int'(dut.wy) > int'(dut.fr) || (int'(dut.wy) == int'(dut.fr) && dut.wx > dut.fc));
        p_ring:  assert (!(dut.f_on && dut.fk != 2'd3 && !dut.f_zero) || (int'(dut.wy) <= int'(dut.fr) + 3) ||
                         (int'(dut.wy) == int'(dut.fr) + 4 && dut.wx == '0));  // row fr's slot not yet reused
        p_count: assert (g_take == g_out + 8'(dut.inflight) && dut.inflight <= 2'd2 && int'(g_take) <= W * H);
        p_frame: assert (int'(g_in) <= W * H && int'(g_out) <= W * H);
        // helpers for the induction: the pipeline's flags agree with the step counter
        h_p1:    assert (!dut.p1_v || g_on);
        h_rq:    assert (!dut.rq_on || dut.ob_full);
        h_q:     assert (!(dut.q1_v || dut.q2_v) || dut.rq_last_out || dut.rq_on);
        h_out:   assert (!(dut.out_valid && dut.rq_last_out));
        h_obout: assert (int'(dut.inflight) >= int'(dut.ob_full) + int'(dut.out_valid || dut.rq_last_out));
        h_lw:    assert (!(dut.lw_ok && dut.f_on));
        h_end:   assert (dut.frame_on || (!dut.f_on && !dut.lw_ok && !dut.f_rv1 && !dut.f_rv2));
        h_in:    assert (int'(g_in) == int'(dut.wy) * W + int'(dut.wx) && int'(dut.wx) < W && int'(dut.wy) <= H);
        h_take:  assert (int'(g_take) == int'(dut.ly) * W + int'(dut.lx) && int'(dut.lx) < W && int'(dut.ly) <= H &&
                         dut.frame_on == (g_on && int'(dut.ly) < H));
        h_wy:    assert (int'(dut.wy) <= int'(dut.ly) + 2 || (int'(dut.wy) == int'(dut.ly) + 3 && dut.wx == '0));
        h_fc:    assert (!dut.f_on || int'(dut.fc) <= int'(dut.lx) + 1);
        h_busy:  assert (!dut.busy || int'(dut.s) < S);
        h_j:     assert (int'(dut.j) < NJ);
        // where the pixels in flight are: in the steps, in the pipeline's tail, waiting for the
        // requant, in it or in the output register
        h_infl:  assert (int'(dut.inflight) == int'(dut.busy) + int'(dut.p1_v && dut.p1_last) + int'(dut.p2_v && dut.p2_last) +
                         int'(dut.p3_v && dut.p3_last) + int'(dut.acc_done) + int'(dut.ob_full) +
                         int'(dut.rq_last_out || dut.out_valid));
        h_tail:  assert (int'(dut.p1_v && dut.p1_last) + int'(dut.p2_v && dut.p2_last) + int'(dut.p3_v && dut.p3_last) +
                         int'(dut.acc_done) <= 1);
        h_p1s:   assert (!dut.p1_v || dut.p1_last || dut.busy);
        h_p2s:   assert (!dut.p2_v || dut.p2_last || dut.p1_v || dut.busy);
    end
    always_ff @(posedge clk) if (rst_n && !start && !st_q && ov_q && !or_q)
        p_hold: assert (out_valid && out_data == od_q);

`ifdef COVER
    always_comb if (rst_n) begin
        c_frame: cover (g_on && int'(g_out) == W * H);
        c_held:  cover (out_valid && !out_ready && dut.acc_done);
    end
`endif
endmodule
