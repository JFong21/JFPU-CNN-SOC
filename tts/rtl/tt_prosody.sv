// The frame engine: one frame of synthesizer parameters per fstep (every 80 samples). Bit exact with
// tts_model.Prosody.step().
//
// A phrase (the front end's tokens in the phrase RAM, with a descriptor: start, length, boundary type)
// starts at a frame when the last one and its pause are done. At its start one pass over its tokens
// finds the last vowel (from there on the phrase is spoken 1.5x slower: final lengthening) and the
// nucleus (the last primary-stressed vowel of a content word: the pitch accent the phrase's tune
// hangs on). Then each phoneme is its one to three segments from the segment ROM (tts/mem/tt_seg.hex,
// from phonemes.py); a segment's frames come from its ROM duration x stress (8/8, 6/8, 4/8 for stress
// 1, 2, 0; a vowel before a voiced consonant of its word 5/4 longer) x final lengthening x the speed
// switch. After the last phoneme, a pause (150 ms after a comma, 300 ms otherwise).
//
// Each frame 17 tracks (Q4) move towards the segment's targets: x += (target - x) >> rate (rate 0
// jumps). Pitch: a line falling 0.25 Hz a frame from the top (switches) to 30 Hz below it, +20 Hz on
// accented vowels, +18 Hz on the nucleus and then -20 Hz (a statement), +8 Hz (a comma: more to come)
// or a rise from +10 Hz by 3 Hz a frame up to +70 Hz (a question).
//
// The tokens (11 bits): {src, word start, function word, phoneme code}; code = stress << 6 | index.
module tt_prosody import tt_pkg::*; #(
    parameter SEG_INIT = "tt_seg.hex"
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        fstep,
    input  logic        abort,          // a clock: drop the phrase being spoken (applied at the next step)
    input  logic [3:0]  spd,            // frames x spd / 8 (latched at a phrase start)
    input  logic [7:0]  f0top,          // Hz (latched at a phrase start; live while idle)
    // the front end's phrase queue
    input  logic        q_v,
    input  logic [8:0]  q_start,
    input  logic [7:0]  q_len,
    input  logic [1:0]  q_bt,
    output logic        q_pop,
    output logic [8:0]  ra,             // phrase RAM read address, data a clock later
    input  logic [10:0] rd,
    output logic        rel,            // a phrase's tokens are no longer needed (done or aborted)
    output logic [7:0]  rel_len,
    // the frame
    output logic        fdone,
    output tt_frame_t   fr,
    // for the screen
    output logic        busy,
    output logic [8:0]  ph_base,
    output logic [7:0]  ph_n,
    output logic [7:0]  pi,             // phoneme being spoken (ph_n: the pause)
    output logic        ph_new,         // a clock: a phrase starts
    output logic        abq             // an abort is waiting for the next step
);
    `include "tt_cfg.svh"

    typedef struct packed {
        logic [5:0]  d;
        logic        s;
        logic [5:0]  av, ah, af;
        logic [11:0] f1, f2, f3;
        logic [9:0]  b1, b2, b3;
        logic [11:0] fz;
        logic [5:0]  a2, a3, a4, a5, a6, ab;
        logic        nx;
    } seg_t;
    seg_t segrom [TT_NSEG];
    initial $readmemh(SEG_INIT, segrom);
    localparam int SAW = $clog2(TT_NSEG);
    logic [7:0] seg_a;
    seg_t       seg_q;
    always_ff @(posedge clk) seg_q <= segrom[seg_a[SAW-1:0]];

    function automatic logic [5:0] phidx(input logic [7:0] c);
        return (c == 8'(TT_AH0)) ? 6'(TT_SCHWA) : c[5:0];
    endfunction
    function automatic logic is_vowel(input logic [7:0] c);
        return c[5:0] >= 6'd1 && c[5:0] <= 6'd15;
    endfunction

    typedef enum logic [4:0] {P_IDLE, P_CHK, P_AN_A, P_AN_D, P_AN_E, P_AN_F, P_LCHK, P_L0, P_TOK0, P_TOK1, P_TOK2,
                              P_SEG0, P_SEG1, P_SEG2, P_NX0, P_NX1, P_NX2, P_DUR0, P_DUR1, P_DUR1B, P_DUR2, P_DUR3, P_F0A, P_F0,
                              P_TRK} pst_t;
    pst_t st;

    // phrase state
    logic [1:0]  bt;
    logic [7:0]  n, i, lastv, lasta, lv, nuc;
    logic        anyv, anya, nuc_v, pre, abort_q;
    logic [1:0]  si;
    logic [7:0]  left;
    logic [15:0] t, since;
    logic [3:0]  l_spd;
    logic [7:0]  l_f0;
    logic [10:0] cur, nxt;               // tokens pi, pi + 1
    logic [1:0]  cur_ns;
    seg_t        sg;
    logic [16:0] dp;
    logic [20:0] dq;
    logic [3:0]  fs;
    logic [3:0]  ff;

    // targets and tracks (Q4)
    logic [5:0]  t_av, t_ah, t_af, t_a2, t_a3, t_a4, t_a5, t_a6, t_ab;
    logic [11:0] t_f1, t_f2, t_f3, t_fz;
    logic [9:0]  t_b1, t_b2, t_b3;
    logic signed [17:0] f0t;
    logic signed [17:0] x [17];

    wire [7:0] pi1 = pi + 8'd1;
    wire       has_nxt = pi1 < n;
    wire [7:0] cc = cur[7:0];
    wire [7:0] nc = nxt[7:0];
    wire       acc_cur = is_vowel(cc) && cc[7:6] == 2'd1 && !cur[8];

    // f0 target (model _f0_target)
    wire signed [17:0] b_line  = 18'(l_f0) * 18'sd16 - 18'(t) * 18'sd4;
    wire signed [17:0] b_floor = (18'(l_f0) - 18'sd30) * 18'sd16;
    wire signed [17:0] base    = (b_line > b_floor) ? b_line : b_floor;
    wire signed [17:0] rise    = (since >= 16'd20) ? 18'sd960 : 18'(since) * 18'sd48;
    logic signed [17:0] base_q, rise_q;          // (P_F0A: off the path into f0t)

    function automatic logic signed [17:0] step(input logic signed [17:0] xv, input logic signed [17:0] tv,
                                                input int r);
        if (r == 0) return tv;
        return xv + ((tv - xv) >>> r);
    endfunction

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= P_IDLE; bt <= '0; n <= '0; i <= '0; lastv <= '0; lasta <= '0; lv <= '0; nuc <= '0;
            anyv <= 1'b0; anya <= 1'b0; nuc_v <= 1'b0; pre <= 1'b0; abort_q <= 1'b0; si <= '0; left <= '0;
            t <= '0; since <= '0; base_q <= '0; rise_q <= '0; l_spd <= 4'd8; l_f0 <= 8'd125; cur <= '0; nxt <= '0; cur_ns <= '0;
            sg <= '0; dp <= '0; dq <= '0; fs <= '0; ff <= '0; f0t <= '0; busy <= 1'b0; ph_base <= '0; ph_n <= '0;
            pi <= '0; ph_new <= 1'b0; q_pop <= 1'b0; ra <= '0; rel <= 1'b0; rel_len <= '0; fdone <= 1'b0;
            seg_a <= '0;
            t_av <= '0; t_ah <= '0; t_af <= '0; t_a2 <= '0; t_a3 <= '0; t_a4 <= '0; t_a5 <= '0; t_a6 <= '0;
            t_ab <= '0; t_f1 <= 12'd500; t_f2 <= 12'd1400; t_f3 <= 12'd2500; t_b1 <= 10'd80; t_b2 <= 10'd100;
            t_b3 <= 10'd150; t_fz <= 12'd272;
            for (int k = 0; k < 17; k++) x[k] <= '0;
            x[3] <= 18'(500 * 16); x[4] <= 18'(1400 * 16); x[5] <= 18'(2500 * 16);
            x[6] <= 18'(80 * 16); x[7] <= 18'(100 * 16); x[8] <= 18'(150 * 16); x[9] <= 18'(272 * 16);
            x[16] <= 18'(125 * 16);
        end else begin
            q_pop  <= 1'b0;
            rel    <= 1'b0;
            fdone  <= 1'b0;
            ph_new <= 1'b0;
            if (abort) abort_q <= 1'b1;
            case (st)
                P_IDLE: if (fstep) st <= P_CHK;
                P_CHK: begin
                    if (abort_q) begin
                        abort_q <= 1'b0;
                        if (busy) begin
                            rel     <= 1'b1;
                            rel_len <= n;
                        end
                        busy <= 1'b0;
                    end
                    if ((!busy || abort_q) && q_v && !abort) begin
                        n     <= q_len;
                        bt    <= q_bt;
                        ph_base <= q_start;
                        i     <= '0;
                        anyv  <= 1'b0;
                        anya  <= 1'b0;
                        st    <= P_AN_A;
                    end else st <= P_LCHK;
                end
                P_AN_A: begin                  // issue token i
                    ra <= ph_base + 9'(i);
                    st <= P_AN_D;
                end
                P_AN_D: st <= P_AN_E;          // (RAM read)
                P_AN_E: begin
                    if (is_vowel(rd[7:0])) begin
                        lastv <= i;
                        anyv  <= 1'b1;
                        if (rd[7:6] == 2'd1 && !rd[8]) begin
                            lasta <= i;
                            anya  <= 1'b1;
                        end
                    end
                    i  <= i + 8'd1;
                    st <= (i + 8'd1 == n) ? P_AN_F : P_AN_A;
                end
                P_AN_F: begin                  // the phrase starts
                    lv      <= anyv ? lastv : n - 8'd1;
                    nuc     <= anya ? lasta : lastv;
                    nuc_v   <= anya || anyv;
                    busy    <= 1'b1;
                    q_pop   <= 1'b1;
                    ph_n    <= n;
                    ph_new  <= 1'b1;
                    l_spd   <= spd;
                    l_f0    <= f0top;
                    pre     <= 1'b1;
                    si      <= '0;
                    t       <= '0;
                    since   <= '0;
                    st      <= P_L0;
                end
                P_L0: begin
                    if (!pre && 2'(si + 2'd1) < cur_ns) begin
                        si <= si + 2'd1;
                        st <= P_SEG0;
                    end else begin
                        pi  <= pre ? 8'd0 : pi1;
                        pre <= 1'b0;
                        si  <= '0;
                        if (!pre && pi1 > n) begin
                            busy    <= 1'b0;
                            rel     <= 1'b1;
                            rel_len <= n;
                            st      <= P_F0A;
                        end else st <= P_TOK0;
                    end
                end
                P_TOK0: begin                  // read tokens pi and pi + 1
                    ra <= ph_base + 9'(pi);
                    st <= P_TOK1;
                end
                P_TOK1: begin
                    ra <= ph_base + 9'(pi1);
                    st <= P_TOK2;
                end
                P_TOK2: begin
                    cur    <= (pi < n) ? rd : 11'd0;
                    cur_ns <= (pi < n) ? TT_SEGN[phidx(rd[7:0])] : 2'd1;
                    st     <= P_SEG0;
                end
                P_SEG0: begin
                    if (si == 2'd0) nxt <= rd;     // token pi + 1 (read in P_TOK1); unused when pi + 1 >= n
                    seg_a <= (pi < n) ? TT_SEGIX[phidx(cc)] + 8'(si) : 8'd0;
                    st    <= P_SEG1;
                end
                P_SEG1: st <= P_SEG2;
                P_SEG2: begin
                    sg <= seg_q;
                    if (pi == n) sg.d <= (bt == 2'd1) ? 6'(TT_PAUSE_C) : 6'(TT_PAUSE_S);
                    t_av <= seg_q.av; t_ah <= seg_q.ah; t_af <= seg_q.af;
                    if (seg_q.f1 != 0) t_f1 <= seg_q.f1;
                    if (seg_q.f2 != 0) t_f2 <= seg_q.f2;
                    if (seg_q.f3 != 0) t_f3 <= seg_q.f3;
                    t_b1 <= seg_q.b1; t_b2 <= seg_q.b2; t_b3 <= seg_q.b3; t_fz <= seg_q.fz;
                    t_a2 <= seg_q.a2; t_a3 <= seg_q.a3; t_a4 <= seg_q.a4; t_a5 <= seg_q.a5; t_a6 <= seg_q.a6;
                    t_ab <= seg_q.ab;
                    st <= (seg_q.nx && has_nxt) ? P_NX0 : P_DUR0;
                end
                P_NX0: begin
                    seg_a <= TT_SEGIX[phidx(nc)];
                    st    <= P_NX1;
                end
                P_NX1: st <= P_NX2;
                P_NX2: begin
                    if (seg_q.f1 != 0) t_f1 <= seg_q.f1;
                    if (seg_q.f2 != 0) t_f2 <= seg_q.f2;
                    if (seg_q.f3 != 0) t_f3 <= seg_q.f3;
                    st <= P_DUR0;
                end
                P_DUR0: begin
                    // stress factor (8ths) and final lengthening
                    if (pi < n && is_vowel(cc) && cc != 8'(TT_AH0)) begin
                        logic [3:0] f;
                        f = (cc[7:6] == 2'd1) ? 4'd8 : (cc[7:6] == 2'd2) ? 4'd6 : 4'd4;
                        if (has_nxt && !nxt[9] && TT_VOICED_C[nc[5:0]]) f = f + (f >> 2);
                        fs <= f;
                    end else fs <= 4'd8;
                    ff <= (lv <= pi && pi < n) ? 4'd12 : 4'd8;
                    st <= P_DUR1;
                end
                P_DUR1: begin                  // (two clocks: one multiply each)
                    dp <= 17'(sg.d) * 17'(fs);
                    st <= P_DUR1B;
                end
                P_DUR1B: begin
                    dp <= dp * 17'(ff);
                    st <= P_DUR2;
                end
                P_DUR2: begin
                    dq <= 21'(dp) * 21'(l_spd);
                    st <= P_DUR3;
                end
                P_DUR3: begin
                    if (!sg.s) left <= 8'(sg.d) - 8'd1;
                    else if ((dq >> 9) <= 21'd1) left <= '0;
                    else left <= 8'((dq >> 9) - 21'd1);
                    st <= P_F0A;
                end
                P_LCHK: begin
                    if (busy && left == 8'd0) st <= P_L0;
                    else begin
                        if (busy) left <= left - 8'd1;
                        st <= P_F0A;
                    end
                end
                P_F0A: begin                   // the pitch line and the question's rise, registered
                    base_q <= base;
                    rise_q <= rise;
                    st     <= P_F0;
                end
                P_F0: begin
                    if (!busy) begin
                        t_av <= '0; t_ah <= '0; t_af <= '0; t_a2 <= '0; t_a3 <= '0; t_a4 <= '0; t_a5 <= '0;
                        t_a6 <= '0; t_ab <= '0; t_fz <= 12'd272;
                        f0t <= 18'(f0top) * 18'sd16;
                    end else begin
                        if (pi >= n)
                            f0t <= base_q;
                        else if (nuc_v && pi == nuc)
                            f0t <= (bt == 2'd3) ? base_q : base_q + 18'sd288;
                        else if (nuc_v && pi > nuc)
                            f0t <= (bt == 2'd3) ? base_q + 18'sd160 + rise_q :
                                   (bt == 2'd1) ? base_q + 18'sd128 : base_q - 18'sd320;
                        else if (acc_cur)
                            f0t <= base_q + 18'sd320;
                        else
                            f0t <= base_q;
                        if (t != 16'hFFFF) t <= t + 16'd1;
                        if (nuc_v && pi > nuc && since != 16'hFFFF) since <= since + 16'd1;
                    end
                    st <= P_TRK;
                end
                default: begin                 // P_TRK
                    x[0]  <= step(x[0],  18'(t_av) <<< 4, 1);
                    x[1]  <= step(x[1],  18'(t_ah) <<< 4, 0);
                    x[2]  <= step(x[2],  18'(t_af) <<< 4, 0);
                    x[3]  <= step(x[3],  18'(t_f1) <<< 4, 2);
                    x[4]  <= step(x[4],  18'(t_f2) <<< 4, 2);
                    x[5]  <= step(x[5],  18'(t_f3) <<< 4, 2);
                    x[6]  <= step(x[6],  18'(t_b1) <<< 4, 1);
                    x[7]  <= step(x[7],  18'(t_b2) <<< 4, 1);
                    x[8]  <= step(x[8],  18'(t_b3) <<< 4, 1);
                    x[9]  <= step(x[9],  18'(t_fz) <<< 4, 1);
                    x[10] <= step(x[10], 18'(t_a2) <<< 4, 0);
                    x[11] <= step(x[11], 18'(t_a3) <<< 4, 0);
                    x[12] <= step(x[12], 18'(t_a4) <<< 4, 0);
                    x[13] <= step(x[13], 18'(t_a5) <<< 4, 0);
                    x[14] <= step(x[14], 18'(t_a6) <<< 4, 0);
                    x[15] <= step(x[15], 18'(t_ab) <<< 4, 0);
                    x[16] <= step(x[16], f0t, 2);
                    st    <= P_IDLE;
                    fdone <= 1'b1;
                end
            endcase
        end
    end

    assign abq = abort_q;

    // the frame: tracks >> 4 (f0 stays Q4); registered with fdone
    always_comb begin
        fr.av = 6'(x[0] >>> 4);  fr.ah = 6'(x[1] >>> 4);  fr.af = 6'(x[2] >>> 4);
        fr.f1 = 12'(x[3] >>> 4); fr.f2 = 12'(x[4] >>> 4); fr.f3 = 12'(x[5] >>> 4);
        fr.b1 = 10'(x[6] >>> 4); fr.b2 = 10'(x[7] >>> 4); fr.b3 = 10'(x[8] >>> 4);
        fr.fz = 12'(x[9] >>> 4);
        fr.a2 = 6'(x[10] >>> 4); fr.a3 = 6'(x[11] >>> 4); fr.a4 = 6'(x[12] >>> 4);
        fr.a5 = 6'(x[13] >>> 4); fr.a6 = 6'(x[14] >>> 4); fr.ab = 6'(x[15] >>> 4);
        fr.f0 = 13'(x[16]);
    end
endmodule
