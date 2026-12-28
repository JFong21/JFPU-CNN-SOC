// Logic analyzer, capture side: runs on the clock of the signals it watches (clk_s).
//
// Every sample tick (en high, then every DIV+1-th such clock) the probes go down a two-stage
// pipeline: stage 1 holds the sample and compares it with the one before (edges, changes),
// stage 2 holds it with its trigger hits and feeds the capture state machine, which writes
// entries {delta, probes} into a ring in block RAM (la_ram). delta is the number of sample ticks
// since the entry before (0 for the first entry of a capture).
//
//   IDLE --arm--> FILL --trigger--> POST --(DEPTH-PRE entries)--> DONE --arm--> FILL ...
//                  |                  |
//                  +------halt--------+------> DONE (what was kept so far)
//
// FILL writes round the ring; the last PRE entries before the trigger are kept (fewer if the
// trigger comes sooner). The trigger sample is always an entry (the first after the PRE ones),
// then DEPTH-PRE entries in all from it, so nothing kept is overwritten.
//
// Compression (MODE.RLE): an entry only when a probe bit in CHG changes, plus the first sample,
// the trigger sample, and a repeat when delta would overflow (2^TSW-1 ticks with no change).
// Without RLE every tick is an entry (delta 1).
//
// Trigger: comparators A and B. Each matches when every bit in MASK equals VAL and every bit
// in EDGE changed since the sample before (EDGE and MASK both set: a rising (VAL=1) or falling
// (VAL=0) edge; EDGE alone: any change). MODE.COMB picks A, A or B, A then B (B in a sample
// after A matched), or none (only FORCE or the external input). The trigger is the (COUNT+1)-th
// such sample. MODE.EXT also lets trig_in (sampled with the probes) trigger.
//
// Clock crossing (la_link is the other side, clk_h): every cfg_* input is written by la_link
// only while no capture runs (it refuses writes while busy) and is static while this side
// uses it. arm/force/halt are toggles from la_link (synchronized here, two flops); done/trg
// are toggles back: done_t takes the value of the arm toggle when a capture ends, so la_link
// knows its capture finished when the two are equal again. res_* are written one clock
// before done_t moves and then hold until the next arm, so la_link reads them as static.
module la_core #(
    parameter int W   = 32,          // probe bits
    parameter int TSW = 16,          // delta bits per entry
    parameter int AW  = 10           // log2 of the entries in the ring
)(
    input  logic          clk,
    input  logic          rst_n,     // synchronized to clk (la.sv)
    input  logic [W-1:0]  probe,
    input  logic          en,        // sample qualifier (1: every clock)
    input  logic          trig_in,   // external trigger, sampled with the probes
    output logic          trig_o,    // one clock at the trigger sample's stage 2
    output logic          armed_o,   // FILL or POST
    output logic          trged_o,   // POST, or DONE after a trigger
    // configuration from la_link (quasi-static, see above)
    input  logic [3:0]    cfg_mode,  // [1:0] COMB 0 A, 1 A|B, 2 A then B, 3 none; [2] EXT; [3] RLE
    input  logic [AW-1:0] cfg_pre,   // entries kept before the trigger (<= DEPTH-1)
    input  logic [15:0]   cfg_count, // trigger on the (COUNT+1)-th hit
    input  logic [15:0]   cfg_div,   // sample every DIV+1-th qualified clock
    input  logic [W-1:0]  cfg_mask_a, cfg_val_a, cfg_edge_a,
    input  logic [W-1:0]  cfg_mask_b, cfg_val_b, cfg_edge_b,
    input  logic [W-1:0]  cfg_chg,   // RLE: bits whose change makes an entry
    // control toggles from la_link (clk_h, unsynchronized)
    input  logic          arm_t, force_t, halt_t,
    // status back to la_link
    output logic          done_t,    // = arm toggle seen, once the capture ended
    output logic          trg_t,     // = arm toggle seen, once it triggered
    output logic [AW-1:0] res_start, // ring address of the oldest entry kept
    output logic [AW:0]   res_n,     // entries kept
    output logic [AW:0]   res_trig,  // index of the trigger entry among them (res_n: none)
    // ring write port
    output logic          ram_we,
    output logic [AW-1:0] ram_wa,
    output logic [TSW+W-1:0] ram_wd
);
    localparam int DEPTH = 1 << AW;
    localparam logic [TSW-1:0] DMAX = '1;

    // ---------------------------------------------------------------- control synchronizers
    (* ASYNC_REG = "TRUE" *) logic [1:0] arm_s, force_s, halt_s;
    logic arm_q, force_q, halt_q;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            arm_s <= '0; force_s <= '0; halt_s <= '0; arm_q <= 1'b0; force_q <= 1'b0; halt_q <= 1'b0;
        end else begin
            arm_s   <= {arm_s[0], arm_t};     arm_q   <= arm_s[1];
            force_s <= {force_s[0], force_t}; force_q <= force_s[1];
            halt_s  <= {halt_s[0], halt_t};   halt_q  <= halt_s[1];
        end
    end
    wire arm_ev   = arm_s[1] != arm_q;
    wire force_ev = force_s[1] != force_q;
    wire halt_ev  = halt_s[1] != halt_q;

    // ---------------------------------------------------------------- sample tick
    logic [15:0] dcnt;
    wire tick = en && dcnt == 16'd0;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)       dcnt <= '0;
        else if (arm_ev)  dcnt <= '0;
        else if (en)      dcnt <= (dcnt == cfg_div) ? 16'd0 : dcnt + 16'd1;
    end

    // ---------------------------------------------------------------- stage 1: sample, compare
    logic [W-1:0] s1, p1;
    logic         v1, x1, pv;        // valid, external trigger, p1 holds a sample of this capture
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s1 <= '0; p1 <= '0; v1 <= 1'b0; x1 <= 1'b0; pv <= 1'b0;
        end else begin
            v1 <= tick && !arm_ev;
            if (tick) begin s1 <= probe; x1 <= trig_in; end
            if (arm_ev)  pv <= 1'b0;
            else if (v1) begin p1 <= s1; pv <= 1'b1; end
        end
    end
    wire [W-1:0] dif = s1 ^ p1;      // changed since the sample before (meaningless if !pv)
    function automatic logic hit(input logic [W-1:0] s, d, m, v, e, input logic p);
        return ((s ^ v) & m) == '0 && (p ? (~d & e) == '0 : e == '0);
    endfunction
    wire hit_a1 = hit(s1, dif, cfg_mask_a, cfg_val_a, cfg_edge_a, pv);
    wire hit_b1 = hit(s1, dif, cfg_mask_b, cfg_val_b, cfg_edge_b, pv);
    wire chg1   = pv && (dif & cfg_chg) != '0;

    // ---------------------------------------------------------------- stage 2
    logic [W-1:0] s2;
    logic         v2, ha2, hb2, c2, x2;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s2 <= '0; v2 <= 1'b0; ha2 <= 1'b0; hb2 <= 1'b0; c2 <= 1'b0; x2 <= 1'b0;
        end else begin
            v2 <= v1 && !arm_ev;
            if (v1) begin s2 <= s1; ha2 <= hit_a1; hb2 <= hit_b1; c2 <= chg1; x2 <= x1; end
        end
    end

    // ---------------------------------------------------------------- capture state machine
    typedef enum logic [1:0] { IDLE, FILL, POST, DONE } st_t;
    st_t           st;
    logic [AW-1:0] wp, tp;           // next write address, trigger entry address
    logic [AW:0]   nall;             // entries written this capture, saturating at DEPTH
    logic [AW-1:0] nb;               // entries before the trigger kept (saturates at PRE)
    logic [AW:0]   rem;              // POST: entries still to write
    logic [AW:0]   npost;            // POST: entries written from the trigger on
    logic [15:0]   occ;              // trigger hits so far
    logic          seq_a;            // A then B: A has matched
    logic          first, fpend, fin, arm_v;
    logic [TSW-1:0] dc;              // ticks since the last entry (not counting this one)

    wire [1:0] comb = cfg_mode[1:0];
    wire       rle  = cfg_mode[3];
    logic cond;
    always_comb begin
        case (comb)
            2'd0:    cond = ha2;
            2'd1:    cond = ha2 || hb2;
            2'd2:    cond = seq_a && hb2;
            default: cond = 1'b0;
        endcase
    end
    wire trig_now = st == FILL && v2 && !halt_ev &&
                    ((cond && occ == cfg_count) || fpend || (cfg_mode[2] && x2));
    wire [TSW-1:0] cur  = dc + TSW'(1);
    wire store = (st == FILL || st == POST) && v2 && !halt_ev &&
                 (!rle || first || c2 || cur == DMAX || trig_now);
    wire [AW:0] post_need = (AW+1)'(DEPTH) - {1'b0, cfg_pre};

    assign ram_we = store;
    assign ram_wa = wp;
    assign ram_wd = {first ? '0 : cur, s2};
    assign trig_o  = trig_now;
    assign armed_o = st == FILL || st == POST;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= IDLE; wp <= '0; tp <= '0; nall <= '0; nb <= '0; rem <= '0; npost <= '0;
            occ <= '0; seq_a <= 1'b0; first <= 1'b0; fpend <= 1'b0; fin <= 1'b0; arm_v <= 1'b0;
            dc <= '0; done_t <= 1'b0; trg_t <= 1'b1; trged_o <= 1'b0;   // trg_t != arm_t: not triggered
            res_start <= '0; res_n <= '0; res_trig <= '0;
        end else if (arm_ev) begin
            st <= FILL; wp <= '0; nall <= '0; nb <= '0; occ <= '0; seq_a <= 1'b0;
            first <= 1'b1; fpend <= 1'b0; fin <= 1'b0; dc <= '0; trged_o <= 1'b0;
            arm_v <= arm_s[1];
            trg_t <= !arm_s[1];                      // not triggered (it may hold an old capture's value)
        end else begin
            fin <= 1'b0;
            if (fin) done_t <= arm_v;                // results were written last clock
            if (force_ev && st == FILL) fpend <= 1'b1;
            if (st == FILL || st == POST) begin
                if (v2) begin
                    dc <= store ? '0 : cur;
                    if (store) begin
                        wp    <= wp + AW'(1);
                        first <= 1'b0;
                        if (nall != (AW+1)'(DEPTH)) nall <= nall + 1'b1;
                    end
                end
                if (st == FILL && v2) begin
                    if (comb == 2'd2 && ha2) seq_a <= 1'b1;
                    if (cond && occ != cfg_count) occ <= occ + 16'd1;
                    if (trig_now) begin
                        st <= POST; tp <= wp; trg_t <= arm_v; trged_o <= 1'b1;
                        rem <= post_need - 1'b1; npost <= (AW+1)'(1);
                        if (post_need == (AW+1)'(1)) begin   // PRE = DEPTH-1: just the trigger
                            st <= DONE; fin <= 1'b1;
                            res_start <= wp - nb; res_n <= {1'b0, nb} + 1'b1; res_trig <= {1'b0, nb};
                        end
                    end else if (store && nb != cfg_pre) nb <= nb + AW'(1);
                end
                if (st == POST && v2 && store) begin
                    rem <= rem - 1'b1; npost <= npost + 1'b1;
                    if (rem == (AW+1)'(1)) begin
                        st <= DONE; fin <= 1'b1;
                        res_start <= tp - nb; res_n <= {1'b0, nb} + post_need; res_trig <= {1'b0, nb};
                    end
                end
                // halt: stop now with what is kept (no entry or trigger in the same clock)
                if (halt_ev) begin
                    st <= DONE; fin <= 1'b1;
                    if (st == FILL) begin
                        res_start <= wp - nall[AW-1:0]; res_n <= nall; res_trig <= nall;
                    end else begin
                        res_start <= tp - nb; res_n <= {1'b0, nb} + npost; res_trig <= {1'b0, nb};
                    end
                end
            end
        end
    end
endmodule
