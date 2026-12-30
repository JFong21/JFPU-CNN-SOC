// Wind tunnel controls: settings from the keys and buttons, the cursor, and the painter that
// draws obstacles into the mask RAMs. The painter only writes while the solver is held at a step
// boundary (it asks with hold and waits for held), so an edit always applies to whole steps; a
// brush stamp holds the solver for at most one step plus 225 clocks.
//
// Painter ops (wt_tables.svh PROG, or a brush stamp at the cursor): clear, rectangle, disc
// (dx^2 + dy^2 <= r^2 + r), airfoil bitmap; one cell per clock, clipped to the grid. A preset is
// a list of ops ending with op 0; loading one also restarts the flow (after the drawing) and sets
// the wind and tau the shape is stable at (PRESET_U, PRESET_TAU).
module wt_ctl #(
    parameter int W      = 256,
    parameter int H      = 64,
    parameter int MOVE_T = 2_500_000      // clocks per cursor step while an arrow is held
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic [26:0] kh,               // wt_keys held
    input  logic [26:0] kp,               // wt_keys presses
    input  logic [4:0]  bp,               // button presses {C, U, D, L, R}
    input  logic        sw_parab,         // switches: inflow profile (xor F), pause (or P)
    input  logic        sw_pause,
    input  logic        core_held,
    input  logic        reinit_ack,
    output logic        hold,
    output logic [17:0] ju,
    output logic [15:0] om,
    output logic        parab,
    output logic        reinit_req,
    output logic [2:0]  gain,
    output logic                     mw_en,
    output logic [$clog2(W*H)-1:0]   mw_addr,
    output logic                     mw_d,
    output logic [7:0]  cx, cy,           // cursor cell
    output logic [2:0]  br,               // brush radius
    output logic [5:0]  uidx,
    output logic [3:0]  tidx,
    output logic        paused,           // effective (key or switch)
    output logic [2:0]  preset,
    output logic        busy              // painter at work
);
`include "wt_tables.svh"
    localparam int XW = $clog2(W), YW = $clog2(H);
    localparam logic [2:0] OP_END = 3'd0, OP_CLEAR = 3'd1, OP_RECT = 3'd2, OP_CIRC = 3'd3, OP_BMP = 3'd4;

    // ---------------- settings
    logic pk, park;
    logic [$clog2(MOVE_T+1)-1:0] tmr;
    logic [3:0] mv;                       // up down left right: move now
    wire  [3:0] arrows = kh[3:0];
    assign paused = pk | sw_pause;
    assign parab  = park ^ sw_parab;
    assign ju     = U_J[uidx];
    assign om     = OMEGA[tidx];

    logic       want_prog, want_brush;    // painter requests
    logic [2:0] want_k;
    logic       step_go;
    logic       reinit_q;                 // restart requested (until the solver takes it)
    logic       rq_new;                   // a restart was pressed in the last clock
    typedef enum logic [2:0] { P_IDLE, P_WAIT, P_FETCH, P_RUN, P_END } ps_t;
    ps_t ps;
    logic        want_prog_run;           // the job being run is a preset (else a brush stamp)
    logic [7:0]  pc;
    logic [35:0] op;
    logic [9:0]  xs, xe, ys, ye, x, y;

    always_comb begin
        mv = kp[3:0];
        if (tmr == $bits(tmr)'(MOVE_T)) mv = mv | arrows;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            uidx <= 6'(U_DEF); tidx <= 4'(TAU_DEF); gain <= 3'(GAIN_DEF); br <= 3'd3;
            pk <= 1'b0; park <= 1'b0; preset <= 3'd1;
            cx <= 8'(W / 2); cy <= 8'(H / 2); tmr <= '0;
            want_prog <= 1'b1; want_k <= 3'd1; want_brush <= 1'b0;
            reinit_q <= 1'b1; rq_new <= 1'b0;
        end else begin
            // cursor
            if (kp[3:0] != 4'd0 || arrows == 4'd0 || tmr == $bits(tmr)'(MOVE_T)) tmr <= '0;
            else tmr <= tmr + 1'b1;
            if (mv[0] && cy != 8'd0) cy <= cy - 8'd1;
            if (mv[1] && cy != 8'(H - 1)) cy <= cy + 8'd1;
            if (mv[2] && cx != 8'd0) cx <= cx - 8'd1;
            if (mv[3] && cx != 8'(W - 1)) cx <= cx + 8'd1;
            if (kp[26]) begin cx <= 8'(W / 2); cy <= 8'(H / 2); end
            // brush stamps: on a draw/erase press, and on every cursor step while one is held
            if ((kp[4] | kp[5]) || ((kh[4] | kh[5]) && (mv != 4'd0 || kp[26]))) want_brush <= 1'b1;
            else if (ps == P_FETCH && !want_prog_run) want_brush <= 1'b0;
            if (kp[6] && br != 3'd0) br <= br - 3'd1;
            if (kp[7] && br != 3'd7) br <= br + 3'd1;
            // flow settings
            if ((kp[8] | bp[3]) && uidx != 6'(N_U - 1)) uidx <= uidx + 6'd1;
            if ((kp[9] | bp[2]) && uidx != 6'd0) uidx <= uidx - 6'd1;
            if (kp[10] && tidx != 4'd0) tidx <= tidx - 4'd1;
            if (kp[11] && tidx != 4'(N_TAU - 1)) tidx <= tidx + 4'd1;
            if (kp[12] && gain != 3'd0) gain <= gain - 3'd1;
            if (kp[13] && gain != 3'd7) gain <= gain + 3'd1;
            if (kp[14]) pk <= !pk;
            if (kp[17]) park <= !park;
            // restart, presets (the painter takes a preset request when it is idle)
            if (ps == P_IDLE && want_prog) want_prog <= 1'b0;
            // a preset also sets the wind and tau its shape is stable at (PRESET_U/PRESET_TAU:
            // at the default u 0.1 / tau 0.54 the plate, the blocks and the slit blow up)
            // (an acknowledge answers the request as it was before the last clock: a restart
            // pressed in that clock still stands)
            rq_new <= (kp[16] | bp[4] | bp[0] | bp[1] | (kp[25:18] != 8'd0));
            if (reinit_ack && !rq_new) reinit_q <= 1'b0;
            if (kp[16] | bp[4]) reinit_q <= 1'b1;
            for (int k = 0; k < 8; k++)
                if (kp[18 + k]) begin
                    want_prog <= 1'b1; want_k <= 3'(k); preset <= 3'(k); reinit_q <= 1'b1;
                    uidx <= 6'(PRESET_U[k]); tidx <= 4'(PRESET_TAU[k]);
                end
            if (bp[0] | bp[1]) begin
                logic [2:0] nk;
                nk = bp[0] ? preset + 3'd1 : preset - 3'd1;
                want_prog <= 1'b1; want_k <= nk; preset <= nk; reinit_q <= 1'b1;
                uidx <= 6'(PRESET_U[nk]); tidx <= 4'(PRESET_TAU[nk]);
            end
        end
    end

    // ---------------- painter
    wire  [2:0] opc  = op[35:33];
    wire        oval = op[32];
    wire  [9:0] ox0 = {2'b00, op[31:24]}, oy0 = {2'b00, op[23:16]}, ox1 = {2'b00, op[15:8]}, oy1 = {2'b00, op[7:0]};

    function automatic logic [9:0] mn(input logic [9:0] a, input logic [9:0] b);
        return (a < b) ? a : b;
    endfunction

    // cell test of the op, in two stages after the cell is visited (q1: offsets, bitmap bit,
    // r^2 + r; q2: dx^2 + dy^2), then the write: no multiply and compare in one clock.
    logic               q1v, q1c, q1p, q1d, q2v, q2c, q2p, q2d;
    logic signed [10:0] q1dx, q1dy;
    logic [21:0]        q1rr, q2rr, q2d2;
    logic [XW+YW-1:0]   q1a, q2a;
    always_ff @(posedge clk) begin
        logic [9:0] bx, by;
        bx = x - ox0;
        by = y - oy0;
        q1c  <= (opc == OP_CIRC);
        q1p  <= (opc == OP_BMP) ? BMP[by[3:0]][bx[5:0]] : 1'b1;
        q1dx <= $signed({1'b0, x}) - $signed({1'b0, ox0});
        q1dy <= $signed({1'b0, y}) - $signed({1'b0, oy0});
        q1rr <= 22'(ox1 * ox1 + ox1);
        q1a  <= {y[YW-1:0], x[XW-1:0]};
        q1d  <= oval;
        q2c  <= q1c; q2p <= q1p; q2rr <= q1rr; q2a <= q1a; q2d <= q1d;
        q2d2 <= 22'(q1dx * q1dx) + 22'(q1dy * q1dy);
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ps <= P_IDLE; pc <= '0; op <= '0; want_prog_run <= 1'b0;
            xs <= '0; xe <= '0; ys <= '0; ye <= '0; x <= '0; y <= '0;
            mw_en <= 1'b0; mw_addr <= '0; mw_d <= 1'b0; q1v <= 1'b0; q2v <= 1'b0;
        end else begin
            q1v     <= (ps == P_RUN);
            q2v     <= q1v;
            mw_en   <= q2v && (q2c ? q2d2 <= q2rr : q2p);
            mw_addr <= q2a;
            mw_d    <= q2d;
            case (ps)
                P_IDLE: if (want_prog) begin
                            ps <= P_WAIT; want_prog_run <= 1'b1; pc <= PRESET_AT[want_k];
                        end else if (want_brush) begin
                            ps <= P_WAIT; want_prog_run <= 1'b0;
                        end
                P_WAIT: if (core_held) ps <= P_FETCH;
                P_FETCH: begin
                    logic [35:0] o;
                    logic [9:0]  r, a0, b0, a1, b1, sx, ex, sy, ey;
                    o  = want_prog_run ? PROG[$clog2(N_PROG)'(pc)] : {OP_CIRC, !kh[5], cx, cy, 5'd0, br, 8'd0};
                    a0 = {2'b00, o[31:24]}; b0 = {2'b00, o[23:16]};
                    a1 = {2'b00, o[15:8]};  b1 = {2'b00, o[7:0]};
                    r  = a1;
                    case (o[35:33])
                        OP_CLEAR: begin sx = '0; ex = 10'(W - 1); sy = '0; ey = 10'(H - 1); end
                        OP_RECT:  begin sx = a0; ex = mn(a1, 10'(W - 1)); sy = b0; ey = mn(b1, 10'(H - 1)); end
                        OP_CIRC:  begin sx = (a0 < r) ? 10'd0 : a0 - r; ex = mn(a0 + r, 10'(W - 1));
                                        sy = (b0 < r) ? 10'd0 : b0 - r; ey = mn(b0 + r, 10'(H - 1)); end
                        default:  begin sx = a0; ex = mn(a0 + 10'(BMP_W - 1), 10'(W - 1));
                                        sy = b0; ey = mn(b0 + 10'(BMP_H - 1), 10'(H - 1)); end
                    endcase
                    op <= o;
                    xs <= sx; xe <= ex; ys <= sy; ye <= ey; x <= sx; y <= sy;
                    if (o[35:33] == OP_END) ps <= P_END;
                    else if (sx > ex || sy > ey) begin                 // nothing of it on the grid
                        if (want_prog_run) pc <= pc + 8'd1;
                        else ps <= P_END;
                    end else ps <= P_RUN;
                end
                P_RUN: begin
                    if (x == xe) begin
                        x <= xs;
                        if (y == ye) begin
                            if (want_prog_run) begin pc <= pc + 8'd1; ps <= P_FETCH; end
                            else ps <= P_END;
                        end else y <= y + 10'd1;
                    end else x <= x + 10'd1;
                end
                P_END: if (!q1v && !q2v) ps <= P_IDLE;   // the last cells' writes drain first
                default: ps <= P_IDLE;
            endcase
        end
    end
    assign busy = (ps != P_IDLE);
    // A restart waits while a preset is pending or being drawn, so that it is taken by the first
    // step after the drawing (else a press landing on a step's first read restarted the step
    // before, with the old obstacles, and the new ones came in without a restart).
    assign reinit_req = reinit_q && !want_prog && ps == P_IDLE;

    // ---------------- hold: paused, or the painter at work; N runs one step while paused
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) step_go <= 1'b0;
        else step_go <= kp[15] && paused && core_held && ps == P_IDLE && !want_prog && !want_brush;
    assign hold = (paused && !step_go) || (ps != P_IDLE) || want_prog || want_brush;
endmodule
