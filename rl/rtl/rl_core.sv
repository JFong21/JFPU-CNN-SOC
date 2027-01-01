// The learner (rl/model/rl_model.py, Agent with fixed=True, is the spec, bit for bit): DQN on the
// paddle game with no CPU. 64 lanes (rl_lane) hold the network, one per hidden unit; this module
// sequences them, keeps the replay memory, the training game and the exam game, and does the
// scalar work (the output biases, the targets y, the errors e, epsilon, the curve points).
//
// A decision:  ACT  pick an action: explore (epsilon) or a forward pass and argmax
//              STEP hold it for up to SKIP game steps (stopping at a hit or a miss)
//              STORE the transition -> replay[ptr]
//              then, once WARMUP transitions are stored, one minibatch:
//              FETCH 32 random replay entries   T  target net on s' -> y = r + gamma max Q'(s')
//              F  online net on s -> e = clip(Q(s,a) - y)   B  gradients into the lanes' g sums
//              UPD  w -= round(g >> (9 + LR)) in every lane
//              END  t++; every 1024 decisions the target net copy; every 2048 an exam (1024
//                   greedy decisions on the exam game) -> a point on the learning curve
// Between decisions it answers demo_req: a forward pass on demo_st (the game on the screen).
module rl_core import rl_pkg::*; (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        restart,            // start learning again from seed_in
    input  logic [15:0] seed_in,
    input  logic        run_ok,             // may start a training decision
    output logic        dec_pulse,          // a decision finished
    input  logic        demo_req,           // the demo game wants the network's action (level)
    input  st_t         demo_st,
    output logic        demo_ack,           // demo_a / demo_q valid
    output logic [1:0]  demo_a,
    output logic signed [15:0] demo_q [3],
    output st_t         train_st,
    output logic        pt_v,               // a learning-curve point: exam % and training %
    output logic [6:0]  pt_exam,
    output logic [6:0]  pt_train,
    output logic [31:0] t,                  // decisions so far
    output logic [15:0] seed,
    output logic [15:0] eps,                // epsilon x 65536
    output logic [2:0]  lr,                 // learning rate 2^-lr
    output logic        ready,              // the network is set up (after a restart's walk)
    output logic        busy                // a decision (or exam) is under way
);
    // ---- random streams, games ---------------------------------------------------------------
    logic [31:0] r_init, r_act, r_rep;
    logic        tg_load, tg_step, eg_load, eg_step;
    logic [1:0]  tg_a, eg_a;
    st_t         tg_st, eg_st;
    logic signed [1:0] tg_rew, eg_rew;
    logic        tg_done, eg_done;
    rl_game u_tg (.clk, .rst_n, .load (tg_load), .seed (seed_of(seed, 2'd3)), .step (tg_step), .a (tg_a),
                  .st (tg_st), .rew (tg_rew), .done (tg_done));
    rl_game u_eg (.clk, .rst_n, .load (eg_load), .seed (EXAM_SEED), .step (eg_step), .a (eg_a),
                  .st (eg_st), .rew (eg_rew), .done (eg_done));
    assign train_st = tg_st;

    // ---- the lanes ----------------------------------------------------------------------------
    op_t  op, op_n;
    logic op_v, op_v_n;
    logic signed [33:0] tp [NH];
    logic               tv [NH];
    for (genvar j = 0; j < NH; j++) begin : g_lane
        rl_lane #(.LANE (j)) u_lane (.clk, .rst_n, .op_v, .op, .tp (tp[j]), .tv (tv[j]));
    end
    // tags ride LANE_LAT clocks beside the ops, then through the tree: {k 6, a 2}
    logic [7:0] tag_n;
    logic [7:0] tag_q [LANE_LAT];
    always_ff @(posedge clk) begin
        tag_q[0] <= tag_n;
        for (int i = 1; i < LANE_LAT; i++) tag_q[i] <= tag_q[i - 1];
    end
    logic signed [39:0] tsum;
    logic               tsv;
    logic [7:0]         ttag;
    rl_tree #(.TW (8)) u_tree (.clk, .rst_n, .p (tp), .v (tv[0]), .tag (tag_q[LANE_LAT-1]),
                               .sum (tsum), .sv (tsv), .stag (ttag));

    // ---- replay memory ------------------------------------------------------------------------
    logic        rp_we;
    logic [13:0] rp_wa, rp_ra;
    logic [63:0] rp_wd, rp_rd;
    rl_ram #(.AW (REPLAY_L), .DW (64)) u_replay (.clk, .we (rp_we), .wa (rp_wa), .wd (rp_wd), .ra (rp_ra), .rd (rp_rd));
    logic [13:0] ptr;
    logic [14:0] valid;                     // min(stored, 2^14)

    // the minibatch: entries, targets, errors
    (* ram_style = "distributed" *) logic [60:0] sbuf [NB];
    logic signed [17:0] yv [NB];
    logic signed [13:0] ev [NB];

    // ---- scalar parameters: the output biases ----------------------------------------------------
    logic signed [23:0] b2  [3];
    logic signed [15:0] b2t [3];
    logic signed [35:0] gb2 [3];

    // ---- sequencer --------------------------------------------------------------------------
    typedef enum logic [4:0] {
        S_RESET, S_INIT, S_INIT_SYNC, S_IDLE, S_ACT, S_FWD, S_FWD_WAIT, S_STEP, S_STEP_W, S_STORE,
        S_FETCH, S_T, S_F, S_B, S_DRAIN, S_UPD, S_END, S_SYNC, S_EXAM, S_EXAM_STEP, S_EXAM_STEP_W,
        S_DIV
    } st_e;
    st_e         s, ret, s_q_dbg;
    always_ff @(posedge clk) s_q_dbg <= s;   // (for the testbench's state trace)                    // ret: where a forward pass / drain goes back to
    typedef enum logic [1:0] { SRC_TRAIN, SRC_DEMO, SRC_EXAM } src_e;
    src_e        src;
    logic [5:0]  gi;                        // group (sample) counter of a phase, or the init lane
    logic [3:0]  si;                        // slot in the group
    logic [6:0]  nres;                      // tree results still to come
    logic [3:0]  drain;
    logic [2:0]  nstep;
    st_t         s0;                        // the state a decision started from
    logic [1:0]  act_a;
    logic signed [1:0] act_r;
    logic        act_d;
    logic signed [15:0] qv [3];             // a forward pass's Q values
    logic [15:0] tsat;                      // decisions, saturating (epsilon)
    logic [19:0] tlr;                       // decisions, saturating (learning rate)
    logic [15:0] hits, miss, ehits, emiss;
    logic [10:0] ecount;
    logic signed [15:0] qmax;               // T phase: max over a of Q'
    typedef enum logic [1:0] { PH_FWD, PH_T, PH_F } ph_e;
    ph_e         ph;                        // whose tree results are coming
    // fetch pipeline
    logic [5:0]  fk;                        // entries asked for
    logic        f1v, f2v, f3v;
    logic [4:0]  f1k, f2k, f3k;
    logic [31:0] f1r;

    // the games step in the clock their S_STEP state is in, so S_STEP_W sees that step's reward
    assign tg_step = s == S_STEP;
    assign tg_a = act_a;
    assign eg_step = s == S_EXAM_STEP;
    assign eps   = (tsat >= 16'(65535 - EPS_MIN)) ? 16'(EPS_MIN) : 16'(16'd65535 - tsat);
    assign lr    = 3'(LR0) + ((tlr[19:LR_STEP] >= 3'(LR_END - LR0)) ? 3'(LR_END - LR0) : tlr[19:LR_STEP]);
    assign ready = s != S_RESET && s != S_INIT && s != S_INIT_SYNC;

    function automatic logic signed [15:0] qfrom(input logic signed [39:0] sm, input logic signed [15:0] bq);
        logic signed [40:0] v;
        v = (41'(sm) + (41'(bq) <<< 12) + 41'sd2048) >>> 12;
        return (v > 41'sd32767) ? 16'sd32767 : (v < -41'sd32768) ? -16'sd32768 : v[15:0];
    endfunction
    function automatic logic signed [15:0] b2q(input logic signed [23:0] b);
        return b[23:8];
    endfunction

    // the state a forward pass looks at
    st_t fwd_st;
    always_comb case (src)
        SRC_DEMO: fwd_st = demo_st;
        SRC_EXAM: fwd_st = eg_st;
        default:  fwd_st = tg_st;
    endcase

    // ---- which op this clock (combinational from s, gi, si) --------------------------------------
    // T:   group g < 32: L1T(g) x7, then (g >= 1) L2T(g-1) x3;  g = 32: 4 bubbles, L2T(31) x3
    // F:   group g < 32: L1(g) x7,  then (g >= 1) L2(g-1) x1;   g = 32: 4 bubbles, L2(31)
    // B:   group g < 32: DH(g), G2(g), then (g >= 1) G1(g-1) x7; g = 32: G1(31) x7
    // FWD: L1 x7 (slot 32), 4 bubbles, L2 x3
    logic        g_last;                    // the last slot of the group
    logic [60:0] ent;
    always_comb begin
        automatic logic [4:0] kk = '0;
        automatic logic [3:0] a = '0, i = '0;
        op_n = '0; op_v_n = 1'b0; tag_n = '0; g_last = 1'b0;
        op_n.kind = OP_NOP;
        ent = '0;
        case (s)
            S_INIT: begin
                op_v_n = 1'b1; op_n.kind = OP_INIT; op_n.lane = gi; op_n.idx = si;
                op_n.data = (si == 4'd6) ? 24'd0 : 24'($signed(r_init[31:16])) <<< 3;
                g_last = si == 4'd9;
            end
            S_INIT_SYNC, S_SYNC: begin
                op_v_n = 1'b1; op_n.kind = OP_SYNC; op_n.idx = si; g_last = si == 4'd9;
            end
            S_UPD: begin
                op_v_n = 1'b1; op_n.kind = OP_UPD; op_n.idx = si; op_n.sh = 2'(lr - 3'(LR0));
                g_last = si == 4'd9;
            end
            S_FWD: begin
                op_n.k = 6'd32;
                if (si < 4'd7) begin
                    op_v_n = 1'b1; op_n.kind = OP_L1; op_n.idx = si; op_n.last = si == 4'd6;
                    op_n.x = feat(fwd_st, si[2:0]);
                end else if (si >= 4'd11) begin
                    op_v_n = 1'b1; op_n.kind = OP_L2; op_n.idx = si - 4'd4; tag_n = {6'd32, 2'(si - 4'd11)};
                end
                g_last = si == 4'd13;
            end
            S_T: begin
                if (gi < 6'd32 && si < 4'd7) begin
                    kk = gi[4:0]; ent = sbuf[kk];
                    op_v_n = 1'b1; op_n.kind = OP_L1; op_n.tgt = 1'b1; op_n.idx = si; op_n.k = {1'b0, kk};
                    op_n.last = si == 4'd6; op_n.x = feat(ent[60:33], si[2:0]);
                end else if (gi == 6'd32 && si < 4'd4) begin
                    op_v_n = 1'b0;
                end else if (gi != 6'd0) begin
                    a = (gi == 6'd32) ? si - 4'd4 : si - 4'd7;
                    kk = 5'(gi - 6'd1);
                    op_v_n = 1'b1; op_n.kind = OP_L2; op_n.tgt = 1'b1; op_n.idx = 4'd7 + a; op_n.k = {1'b0, kk};
                    tag_n = {1'b0, kk, a[1:0]};
                end
                g_last = (gi == 6'd0) ? si == 4'd6 : (gi == 6'd32) ? si == 4'd6 : si == 4'd9;
            end
            S_F: begin
                if (gi < 6'd32 && si < 4'd7) begin
                    kk = gi[4:0]; ent = sbuf[kk];
                    op_v_n = 1'b1; op_n.kind = OP_L1; op_n.idx = si; op_n.k = {1'b0, kk};
                    op_n.last = si == 4'd6; op_n.x = feat(ent[27:0], si[2:0]);
                end else if (gi == 6'd32 && si < 4'd4) begin
                    op_v_n = 1'b0;
                end else if (gi != 6'd0) begin
                    kk = 5'(gi - 6'd1); ent = sbuf[kk];
                    op_v_n = 1'b1; op_n.kind = OP_L2; op_n.idx = 4'd7 + 4'(ent[29:28]); op_n.k = {1'b0, kk};
                    tag_n = {1'b0, kk, ent[29:28]};
                end
                g_last = (gi == 6'd0) ? si == 4'd6 : (gi == 6'd32) ? si == 4'd4 : si == 4'd7;
            end
            S_B: begin
                if (gi < 6'd32 && si < 4'd2) begin
                    kk = gi[4:0]; ent = sbuf[kk];
                    op_v_n = 1'b1; op_n.kind = (si == 4'd0) ? OP_DH : OP_G2;
                    op_n.idx = 4'd7 + 4'(ent[29:28]); op_n.k = {1'b0, kk}; op_n.e = ev[kk];
                end else begin
                    i = (gi == 6'd32) ? si : si - 4'd2;
                    kk = 5'(gi - 6'd1); ent = sbuf[kk];
                    op_v_n = 1'b1; op_n.kind = OP_G1; op_n.idx = i; op_n.k = {1'b0, kk};
                    op_n.x = feat(ent[27:0], i[2:0]);
                end
                g_last = (gi == 6'd0) ? si == 4'd1 : (gi == 6'd32) ? si == 4'd6 : si == 4'd8;
            end
            default: ;
        endcase
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            op <= '0; op_v <= 1'b0;
        end else begin
            op <= op_n; op_v <= op_v_n;
        end
    end

    // ---- the sequencer ----------------------------------------------------------------------
    logic [17:0] dv_num, dv_rem;            // pct = 100 h / (h + m): restoring division
    logic [16:0] dv_den;
    logic [6:0]  dv_q;
    logic [4:0]  dv_n;
    logic        dv_second;                 // dividing the training rate (after the exam's)

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s <= S_RESET; ret <= S_IDLE; src <= SRC_TRAIN; ph <= PH_FWD; gi <= '0; si <= '0; nres <= '0; drain <= '0;
            nstep <= '0; s0 <= '0; act_a <= '0; act_r <= '0; act_d <= 1'b0; tsat <= '0; tlr <= '0;
            hits <= '0; miss <= '0; ehits <= '0; emiss <= '0; ecount <= '0; qmax <= '0; t <= '0;
            seed <= 16'd1; r_init <= 32'd1; r_act <= 32'd1; r_rep <= 32'd1; ptr <= '0; valid <= '0;
            fk <= '0; f1v <= 1'b0; f2v <= 1'b0; f3v <= 1'b0; f1k <= '0; f2k <= '0; f3k <= '0; f1r <= '0;
            tg_load <= 1'b0; eg_load <= 1'b0; eg_a <= '0;
            rp_we <= 1'b0; rp_wa <= '0; rp_wd <= '0; rp_ra <= '0;
            dec_pulse <= 1'b0; demo_ack <= 1'b0; demo_a <= '0; pt_v <= 1'b0; pt_exam <= '0; pt_train <= '0;
            busy <= 1'b0; dv_num <= '0; dv_rem <= '0; dv_den <= '0; dv_q <= '0; dv_n <= '0; dv_second <= 1'b0;
            for (int a = 0; a < 3; a++) begin
                b2[a] <= '0; b2t[a] <= '0; gb2[a] <= '0; qv[a] <= '0; demo_q[a] <= '0;
            end
        end else begin
            tg_load <= 1'b0; eg_load <= 1'b0; rp_we <= 1'b0;
            dec_pulse <= 1'b0; demo_ack <= 1'b0; pt_v <= 1'b0;

            // tree results
            if (tsv) begin
                automatic logic [1:0] a = ttag[1:0];
                nres <= nres - 7'd1;
                case (ph)
                    PH_FWD: qv[a] <= qfrom(tsum, b2q(b2[a]));
                    PH_T: begin
                        automatic logic signed [15:0] q = qfrom(tsum, b2t[a]);
                        automatic logic signed [15:0] m = (a == 2'd0 || q > qmax) ? q : qmax;
                        qmax <= m;
                    end
                    default: ;          // the error e: the yv/ev block below
                endcase
            end

            case (s)
                S_RESET: begin
                    s <= S_INIT; gi <= '0; si <= '0;
                    r_init <= xorshift32(seed_of(seed, 2'd0));
                    r_act <= seed_of(seed, 2'd1); r_rep <= seed_of(seed, 2'd2); tg_load <= 1'b1;
                    ptr <= '0; valid <= '0; t <= '0; tsat <= '0; tlr <= '0; hits <= '0; miss <= '0;
                    for (int a = 0; a < 3; a++) begin b2[a] <= '0; gb2[a] <= '0; end
                end
                // lanes in order, each W1[j, 0..5], b1 (0), W2[0..2, j]; r_init holds the next number
                S_INIT: begin
                    if (si != 4'd6) r_init <= xorshift32(r_init);
                    si <= si + 4'd1;
                    if (g_last) begin
                        si <= '0; gi <= gi + 6'd1;
                        if (gi == 6'(NH - 1)) begin gi <= '0; s <= S_INIT_SYNC; end
                    end
                end
                S_INIT_SYNC, S_SYNC: begin
                    si <= si + 4'd1;
                    if (g_last) begin
                        si <= '0;
                        for (int a = 0; a < 3; a++) b2t[a] <= b2q(b2[a]);
                        drain <= 4'd6; ret <= (s == S_SYNC && t[EXAM_L-1:0] == '0) ? S_EXAM : S_IDLE;
                        s <= S_DRAIN;
                        if (s == S_SYNC && t[EXAM_L-1:0] == '0) begin
                            eg_load <= 1'b1; ecount <= '0; ehits <= '0; emiss <= '0;
                        end
                    end
                end
                S_IDLE: begin
                    busy <= 1'b0;
                    if (restart) begin
                        seed <= seed_in; s <= S_RESET;
                    end else if (demo_req && !demo_ack) begin
                        src <= SRC_DEMO; s <= S_FWD; si <= '0; nres <= 7'd3; ret <= S_IDLE; ph <= PH_FWD;
                    end else if (run_ok) begin
                        busy <= 1'b1; s <= S_ACT; s0 <= tg_st;
                    end
                end
                S_ACT: begin
                    automatic logic [31:0] r = xorshift32(r_act);
                    r_act <= r;
                    if (r[15:0] < eps) begin
                        act_a <= 2'((32'(r[31:16]) * 32'd3) >> 16);
                        s <= S_STEP; nstep <= '0;
                    end else begin
                        src <= SRC_TRAIN; s <= S_FWD; si <= '0; nres <= 7'd3; ret <= S_STEP; ph <= PH_FWD;
                    end
                end
                S_FWD: begin
                    si <= si + 4'd1;
                    if (g_last) s <= S_FWD_WAIT;
                end
                S_FWD_WAIT: if (nres == 7'd0) begin
                    // argmax, the first of equal maxima
                    automatic logic [1:0] b = 2'd0;
                    if (qv[1] > qv[0]) b = 2'd1;
                    if (qv[2] > ((b == 2'd1) ? qv[1] : qv[0])) b = 2'd2;
                    case (src)
                        SRC_DEMO: begin
                            demo_a <= b; demo_ack <= 1'b1;
                            for (int a = 0; a < 3; a++) demo_q[a] <= qv[a];
                            s <= S_IDLE;
                        end
                        SRC_EXAM: begin eg_a <= b; nstep <= '0; s <= S_EXAM_STEP; end
                        default:  begin act_a <= b; nstep <= '0; s <= S_STEP; end
                    endcase
                end
                // the training game: up to SKIP steps, stopping at a hit or a miss
                S_STEP: begin nstep <= nstep + 3'd1; s <= S_STEP_W; end
                S_STEP_W: begin
                    if (tg_rew != 2'sd0 || nstep == 3'(SKIP)) begin
                        act_r <= tg_rew; act_d <= tg_done; s <= S_STORE;
                    end else s <= S_STEP;
                end
                S_STORE: begin
                    rp_we <= 1'b1; rp_wa <= ptr;
                    rp_wd <= {3'b0, tg_st, act_d, 2'(act_r + 2'sd1), act_a, s0};
                    ptr <= ptr + 14'd1;
                    if (valid != 15'd16384) valid <= valid + 15'd1;
                    if (act_r == 2'sd1)  hits <= hits + 16'd1;
                    if (act_r == -2'sd1) miss <= miss + 16'd1;
                    if (32'(valid) + 32'd1 >= 32'(WARMUP)) begin
                        s <= S_FETCH; fk <= '0;
                    end else s <= S_END;
                end
                // 32 random entries: r -> idx = (r[31:16] * valid) >> 16 -> read -> sbuf
                S_FETCH: begin
                    if (fk != 6'd32) begin
                        automatic logic [31:0] r = xorshift32(r_rep);
                        r_rep <= r; fk <= fk + 6'd1;
                    end
                    if (f3v && f3k == 5'd31) begin
                        s <= S_T; gi <= '0; si <= '0; nres <= 7'd96; ph <= PH_T;
                    end
                end
                S_T, S_F, S_B: begin
                    si <= si + 4'd1;
                    if (g_last) begin
                        si <= '0; gi <= gi + 6'd1;
                        if (gi == 6'd32) begin
                            gi <= '0;
                            s <= S_DRAIN;
                            case (s)
                                S_T: begin ret <= S_F; drain <= 4'd0; end
                                S_F: begin ret <= S_B; drain <= 4'd0; end
                                default: begin ret <= S_UPD; drain <= 4'd5; end
                            endcase
                        end
                    end
                    if (s == S_B && gi < 6'd32 && si == 4'd1) begin
                        automatic logic [60:0] en = sbuf[gi[4:0]];
                        gb2[en[29:28]] <= gb2[en[29:28]] + (36'(ev[gi[4:0]]) <<< 12);
                    end
                end
                // wait for the tree results (nres) and the lanes' last writes (drain)
                S_DRAIN: begin
                    if (drain != 4'd0) drain <= drain - 4'd1;
                    if (nres == 7'd0 && drain == 4'd0) begin
                        s <= ret; gi <= '0; si <= '0;
                        if (ret == S_F) begin nres <= 7'd32; ph <= PH_F; end
                    end
                end
                S_UPD: begin
                    si <= si + 4'd1;
                    if (g_last) begin
                        si <= '0;
                        for (int a = 0; a < 3; a++) begin
                            automatic logic signed [35:0] sh;
                            automatic logic signed [36:0] nb;
                            case (lr - 3'(LR0))
                                3'd0:    sh = (gb2[a] + 36'sd4096)  >>> 13;
                                3'd1:    sh = (gb2[a] + 36'sd8192)  >>> 14;
                                3'd2:    sh = (gb2[a] + 36'sd16384) >>> 15;
                                default: sh = (gb2[a] + 36'sd32768) >>> 16;
                            endcase
                            nb = 37'(b2[a]) - 37'(sh);
                            b2[a] <= (nb > 37'sd8388607) ? 24'sd8388607 : (nb < -37'sd8388608) ? -24'sd8388608 : nb[23:0];
                            gb2[a] <= '0;
                        end
                        s <= S_DRAIN; drain <= 4'd5; ret <= S_END;
                    end
                end
                S_END: begin
                    t <= t + 32'd1;
                    if (tsat != 16'hFFFF) tsat <= tsat + 16'd1;
                    if (tlr != 20'hFFFFF) tlr <= tlr + 20'd1;
                    dec_pulse <= 1'b1;
                    if (t[TARGET_L-1:0] == '1) begin
                        s <= S_SYNC; si <= '0;
                    end else if (t[EXAM_L-1:0] == '1) begin
                        s <= S_EXAM; eg_load <= 1'b1; ecount <= '0; ehits <= '0; emiss <= '0;
                    end else s <= S_IDLE;
                end
                // the exam: EXAM_LEN greedy decisions on a fresh exam game
                S_EXAM: begin
                    if (ecount == 11'(EXAM_LEN)) begin
                        s <= S_DIV; dv_second <= 1'b0;
                        dv_num <= 18'(ehits) * 18'd100; dv_den <= 17'(ehits) + 17'(emiss);
                        dv_rem <= '0; dv_q <= '0; dv_n <= 5'd18;
                    end else begin
                        src <= SRC_EXAM; s <= S_FWD; si <= '0; nres <= 7'd3; ph <= PH_FWD;
                    end
                end
                S_EXAM_STEP: begin nstep <= nstep + 3'd1; s <= S_EXAM_STEP_W; end
                S_EXAM_STEP_W: begin
                    if (eg_rew != 2'sd0 || nstep == 3'(SKIP)) begin
                        if (eg_rew == 2'sd1)  ehits <= ehits + 16'd1;
                        if (eg_rew == -2'sd1) emiss <= emiss + 16'd1;
                        ecount <= ecount + 11'd1; s <= S_EXAM;
                    end else s <= S_EXAM_STEP;
                end
                // restoring division, one quotient bit a clock (18 bits; the quotient is 0..100)
                S_DIV: begin
                    if (dv_n != 5'd0) begin
                        automatic logic [18:0] r2 = {dv_rem, dv_num[17]};
                        dv_num <= dv_num << 1;
                        if (r2 >= 19'(dv_den)) begin
                            dv_rem <= 18'(r2 - 19'(dv_den)); dv_q <= {dv_q[5:0], 1'b1};
                        end else begin
                            dv_rem <= r2[17:0]; dv_q <= {dv_q[5:0], 1'b0};
                        end
                        dv_n <= dv_n - 5'd1;
                    end else begin
                        automatic logic [6:0] p = (dv_den == 17'd0) ? 7'd0 : dv_q;
                        if (!dv_second) begin
                            pt_exam <= p; dv_second <= 1'b1;
                            dv_num <= 18'(hits) * 18'd100; dv_den <= 17'(hits) + 17'(miss);
                            dv_rem <= '0; dv_q <= '0; dv_n <= 5'd18;
                        end else begin
                            pt_train <= p; pt_v <= 1'b1; hits <= '0; miss <= '0; s <= S_IDLE;
                        end
                    end
                end
                default: s <= S_IDLE;
            endcase

            // the fetch pipeline runs beside the FSM
            f1v <= s == S_FETCH && fk != 6'd32; f1k <= fk[4:0]; f1r <= xorshift32(r_rep);
            if (f1v) rp_ra <= 14'((32'(f1r[31:16]) * 32'(valid)) >> 16);
            f2v <= f1v; f2k <= f1k;
            f3v <= f2v; f3k <= f2k;
        end
    end
    // the targets y (T phase) and the errors e (F phase). A block of their own with no reset: the
    // two 32-entry arrays stay LUT RAM (in the reset block above Vivado builds them from flip-flops).
    always_ff @(posedge clk) begin
        if (tsv && ph == PH_T && ttag[1:0] == 2'd2) begin
            automatic logic [60:0] en = sbuf[ttag[6:2]];
            automatic logic signed [15:0] q = qfrom(tsum, b2t[2]);
            automatic logic signed [15:0] m = (q > qmax) ? q : qmax;
            automatic logic signed [17:0] rr = $signed({16'd0, en[31:30]}) - 18'sd1;
            yv[ttag[6:2]] <= (rr <<< 12) + (en[32] ? 18'sd0 : 18'(m) - 18'(16'(m >>> GSH)));
        end
        if (tsv && ph == PH_F) begin
            automatic logic signed [15:0] q = qfrom(tsum, b2q(b2[ttag[1:0]]));
            automatic logic signed [18:0] d = 19'(q) - 19'(yv[ttag[6:2]]);
            ev[ttag[6:2]] <= (d > 19'sd4096) ? 14'sd4096 : (d < -19'sd4096) ? -14'sd4096 : d[13:0];
        end
    end
    // RAM data for the entry asked for at f1 comes two clocks after rp_ra is set (f3 + 1): f4
    logic       f4v;
    logic [4:0] f4k;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin f4v <= 1'b0; f4k <= '0; end
        else begin f4v <= f3v; f4k <= f3k; end
    end
    always_ff @(posedge clk) if (f4v) sbuf[f4k] <= rp_rd[60:0];
endmodule
