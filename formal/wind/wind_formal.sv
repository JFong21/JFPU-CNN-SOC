// The wind tunnel's control logic (wind/rtl, guide 80). One harness, two builds:
//
// POS    wt_core's stage counters (wt_pos) at its real offsets on a 32 x 4 grid, all moving with
//        one free clock enable. Each must hold the cell OFF clocks behind the read counter, in
//        the same step's settings bank, and be live (allowed to write) exactly when that cell
//        belongs to a real step:
//          pos_k  == pos_0 - OFF_k (mod N)
//          par_k  == par_0 xor (pos_0 < OFF_k)     (still in the previous step)
//          live_k == (read counter wrapped at least once) or pos_0 >= OFF_k
//        Every lattice write, display write and settings lookup of wt_core depends on this.
// CTL    wt_ctl on a 16 x 4 grid with free keys, buttons and switches (presses are one-clock
//        pulses, as wt_keys makes them). The solver is abstracted to its hold protocol: held
//        rises only at a step boundary (a free event) while hold is high, stays while hold is
//        high, falls the clock after hold goes low. Checked (k-induction):
//          a  a mask write happens only while the solver is held (edits apply to whole steps)
//          b  hold is high whenever the painter is working or has a job waiting
//          c  while paused, hold is low only for a single-step pulse, which lasts one clock and
//             only comes when the solver is held (so exactly one step runs)
//          d  the solver is never offered a restart while a preset is waiting or being drawn
//             (so a preset's restart comes with its obstacles, not a step before them)
//          e  an acknowledge doesn't cancel a restart pressed in the clock it answers
module wind_formal (
    input logic        clk,
    input logic        ce_in,
    input logic [26:0] kh,
    input logic [26:0] kp,
    input logic [4:0]  bp,
    input logic        sw_parab,
    input logic        sw_pause,
    input logic        boundary,          // CTL: the solver reaches a step boundary
    input logic        reinit_ack
);
    logic rst_n = 1'b0;
    always_ff @(posedge clk) rst_n <= 1'b1;

`ifdef POS
    localparam int W = 32, H = 4, N = W * H;
    localparam int NS = 5;
    localparam int OFF [NS] = '{0, W - 3, W + 3, W + 24, 2 * W + 34};
    logic [4:0] x [NS];
    logic [1:0] y [NS];
    logic       par [NS], live [NS], last [NS];
    for (genvar k = 0; k < NS; k++) begin : g_p
        wt_pos #(.W (W), .H (H), .OFF (OFF[k])) u (.clk, .rst_n, .ce (ce_in), .x (x[k]), .y (y[k]), .par (par[k]),
                                                  .live (live[k]), .last (last[k]));
    end
    logic [1:0] wraps;                    // read counter wraps, saturating at 2
    always_ff @(posedge clk)
        if (!rst_n) wraps <= '0;
        else if (ce_in && last[0] && wraps != 2'd2) wraps <= wraps + 2'd1;
    wire [6:0] p0 = {y[0], x[0]};
    always_comb if (rst_n) begin
        for (int k = 1; k < NS; k++) begin
            assert ({y[k], x[k]} == 7'(p0 - 7'(OFF[k])));
            assert (par[k] == (par[0] ^ (p0 < 7'(OFF[k]))));
            assert (live[k] == (wraps != 2'd0 || p0 >= 7'(OFF[k])));
        end
        assert (live[0]);
        assert (wraps != 2'd3);
        assert (last[0] == (p0 == 7'(N - 1)));
    end
`endif


`ifdef CTL
    localparam int W = 16, H = 4;
    logic held = 1'b1;
    logic hold, parab, reinit_req, mw_en, mw_d, paused, busy;
    logic [17:0] ju;
    logic [15:0] om;
    logic [2:0]  gain, br, preset;
    logic [5:0]  mw_addr;
    logic [7:0]  cx, cy;
    logic [5:0]  uidx;
    logic [3:0]  tidx;
    wt_ctl #(.W (W), .H (H), .MOVE_T (3)) dut (.clk, .rst_n, .kh, .kp, .bp, .sw_parab, .sw_pause, .core_held (held),
        .reinit_ack, .hold, .ju, .om, .parab, .reinit_req, .gain, .mw_en, .mw_addr, .mw_d, .cx, .cy, .br, .uidx, .tidx,
        .paused, .preset, .busy);
    // the solver's hold protocol (wt_core)
    always_ff @(posedge clk)
        if (!rst_n) held <= 1'b1;
        else if (held) held <= hold;
        else if (boundary && hold) held <= 1'b1;
    // presses are pulses of held keys
    logic [26:0] kp_q;
    logic [4:0]  bp_q;
    always_ff @(posedge clk) begin kp_q <= kp; bp_q <= bp; end
    always_comb begin
        assume ((kp & kp_q) == '0);
        assume ((bp & bp_q) == '0);
        assume ((kp & ~kh) == '0);
    end
    logic step_q;
    always_ff @(posedge clk) step_q <= dut.step_go;
    always_comb if (rst_n) begin
        if (mw_en) assert (held);                                                    // a
        // (inductive helpers: the painter past its wait runs only with the solver held, and
        // its writes come from those states)
        assert (dut.ps <= 3'd4);
        if (dut.ps == 3'd2 || dut.ps == 3'd3 || dut.ps == 3'd4) assert (held);
        if (mw_en) assert (dut.ps == 3'd2 || dut.ps == 3'd3 || dut.ps == 3'd4);
        if (dut.q1v || dut.q2v) assert (dut.ps == 3'd2 || dut.ps == 3'd3 || dut.ps == 3'd4);
        if (dut.ps != 3'd0 || dut.want_prog || dut.want_brush) assert (hold);  // b
        if (paused && !dut.step_go) assert (hold);                                   // c
        if (dut.step_go) assert (!step_q);
    end
    logic held_q;
    always_ff @(posedge clk) held_q <= held;
    always_comb if (rst_n && dut.step_go) assert (held_q);
    logic ack_new_q;
    always_ff @(posedge clk) ack_new_q <= rst_n && reinit_ack && dut.rq_new;
    always_comb if (rst_n) begin
        if (reinit_req) assert (!dut.want_prog && dut.ps == 3'd0);                   // d
        if (ack_new_q) assert (dut.reinit_q);                                         // e
    end
`ifdef COVER
    always_comb if (rst_n) begin
        cover (mw_en && !dut.want_prog_run && mw_d);                                 // a brush stamp
        cover (mw_en && !dut.want_prog_run && !mw_d);                                // an erase
        cover (dut.ps == 3'd4 && dut.want_prog_run);                           // a preset drawn
        cover (step_q && !held);
    end
`endif
`endif
endmodule
