// The screen's text RAM (80 x 18 cells of {attribute, character}) and everything that writes it:
// the template after reset, the editor's echo (with scrolling), the phoneme panel when a phrase starts,
// the status row once a frame. Bit exact with ui.Console. The VGA side reads the RAM on its own port.
//
// One state machine, one write a clock, in this priority: the template copy (after reset), an editor
// operation, a new phrase, the status row. hl_lo/hl_hi: the cells of the phoneme being spoken.
module tt_con #(
    parameter TMPL_INIT = "tt_tmpl.hex",
    parameter STAT_INIT = "tt_stat.hex"
)(
    input  logic        clk,
    input  logic        rst_n,
    // editor operations
    input  logic        c_v,
    input  logic [1:0]  c_op,           // 0 char, 1 backspace, 2 new line
    input  logic [7:0]  c_ch,
    output logic        c_rdy,
    // phrases
    input  logic        ph_new,
    input  logic [8:0]  ph_base,
    input  logic [7:0]  ph_n,
    input  logic        busy,
    input  logic [7:0]  pi,
    output logic [8:0]  ra2,
    input  logic [10:0] rd2,
    // status
    input  logic        stat_go,
    input  logic        word,
    input  logic        spell,
    input  logic [3:0]  spd,
    input  logic [7:0]  f0top,
    input  logic [15:0] n_words,
    input  logic [15:0] n_rules,
    // the VGA side
    input  logic [10:0] va,
    output logic [9:0]  vq,
    output logic [10:0] hl_lo,
    output logic [10:0] hl_hi
);
    `include "tt_cfg.svh"
    localparam int NCELL = 80 * 18;
    localparam int PH0 = 12 * 80, NPH = 400;
    localparam logic [2:0] A_DIM = 3'd0, A_WHITE = 3'd1, A_DICT = 3'd3, A_RULE = 3'd4;

    logic [9:0] tram [NCELL];
    logic [9:0] tmpl [NCELL];
    logic [7:0] stat [128];
    initial begin
        $readmemh(TMPL_INIT, tram);
        $readmemh(TMPL_INIT, tmpl);
        $readmemh(STAT_INIT, stat);
    end
    logic        we;
    logic [10:0] wa, ra;
    logic [9:0]  wd, rq, tq;
    always_ff @(posedge clk) begin
        if (we) tram[wa] <= wd;
        vq <= tram[va];
        rq <= tram[ra];
        tq <= tmpl[ra];
    end

    // phoneme positions in the panel
    logic [10:0] pos [128];             // {pcell (9), length (2)}
    logic [7:0]  npos, npos_d;           // npos_d: the entries whose write has landed
    logic        pos_we;
    logic [6:0]  pos_wa;
    logic [10:0] pos_wd;
    always_ff @(posedge clk) if (pos_we) pos[pos_wa] <= pos_wd;   // (no reset: LUT RAM, not flip-flops)
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            hl_lo <= '0; hl_hi <= '0; npos_d <= '0;
        end else if (busy && pi < npos_d) begin
            hl_lo <= 11'(PH0) + 11'(pos[pi[6:0]][10:2]);
            hl_hi <= 11'(PH0) + 11'(pos[pi[6:0]][10:2]) + 11'(pos[pi[6:0]][1:0]);
            npos_d <= npos;
        end else begin
            hl_lo <= '0; hl_hi <= '0;
            npos_d <= npos;
        end
    end

    typedef enum logic [4:0] {C_IR, C_IW1, C_IW2, C_IDLE, C_SR, C_SW1, C_SW2, C_SCLR, C_PCLR, C_PTOK, C_PTW,
                              C_PTD, C_PT2, C_PCH, C_DD, C_SW} cst_t;
    cst_t st;
    logic [4:0]  row;
    logic [6:0]  col;
    logic [10:0] i;
    logic        ph_pend, st_pend;
    logic [8:0]  base;
    logic [7:0]  n, k;
    logic [8:0]  pcell;
    logic [10:0] tok;
    logic [1:0]  j, len;
    // status numbers: double dabble, one bit a clock
    logic [15:0] dd_v;
    logic [19:0] dd_b;
    logic [4:0]  dd_i;
    logic [1:0]  dd_f;
    logic [19:0] bcd [4];               // speed, pitch, words, words from rules

    // phoneme names: PHONES index -> two letters (the second 0 if one); vowels get the stress digit
    wire [5:0]  t_ix = tok[5:0];
    wire [15:0] t_nm = TT_PNAME[t_ix];
    wire        t_vw = t_ix >= 6'd1 && t_ix <= 6'd15;
    wire [1:0]  t_len = 2'd1 + ((t_nm[7:0] != 8'd0) ? 2'd1 : 2'd0) + (t_vw ? 2'd1 : 2'd0);
    wire [8:0]  t_cell = pcell + ((tok[9] && k != 8'd0) ? 9'd1 : 9'd0);
    // registered in C_PT2 (off the path from the token through the name ROM into the panel's checks)
    logic [15:0] tn_q;
    logic [1:0]  tl_q;
    logic [8:0]  tc_q;
    wire [7:0]  t_ch = (j == 2'd0) ? tn_q[15:8] : (j == 2'd1 && tn_q[7:0] != 8'd0) ? tn_q[7:0] :
                       8'h30 + 8'(tok[7:6]);

    // a status character: literal, or a field's letter/digit
    logic [7:0] s_ch;
    always_comb begin
        logic [7:0] e;
        logic [2:0] d;
        logic [3:0] dg;
        e = stat[i[6:0]];
        d = e[2:0];
        s_ch = e;
        dg = '0;
        if (e[7]) begin
            case (e[6:4])
                3'd0: s_ch = TT_MODE[spell ? 2 : word ? 1 : 0][8 * (7 - int'(d)) +: 8];
                3'd1: begin                  // speed, %2d
                    dg = bcd[0][4 * d +: 4];
                    s_ch = (d == 3'd1 && dg == 4'd0) ? 8'h20 : 8'h30 + 8'(dg);
                end
                3'd2: begin                  // pitch, %3d
                    dg = bcd[1][4 * d +: 4];
                    s_ch = ((d == 3'd2 && dg == 4'd0) || (d == 3'd1 && dg == 4'd0 && bcd[1][11:8] == 4'd0))
                           ? 8'h20 : 8'h30 + 8'(dg);
                end
                3'd3:    s_ch = 8'h30 + 8'(bcd[2][4 * d +: 4]);
                default: s_ch = 8'h30 + 8'(bcd[3][4 * d +: 4]);
            endcase
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= C_IR; row <= 5'd3; col <= '0; i <= '0; ph_pend <= 1'b0; st_pend <= 1'b0; base <= '0;
            n <= '0; k <= '0; pcell <= '0; tok <= '0; j <= '0; len <= '0; npos <= '0; we <= 1'b0;
            pos_we <= 1'b0; pos_wa <= '0; pos_wd <= '0;
            wa <= '0; wd <= '0; ra <= '0; ra2 <= '0; c_rdy <= 1'b0; dd_v <= '0; dd_b <= '0; dd_i <= '0;
            dd_f <= '0; tn_q <= '0; tl_q <= '0; tc_q <= '0;
            for (int q = 0; q < 4; q++) bcd[q] <= '0;
        end else begin
            we     <= 1'b0;
            pos_we <= 1'b0;
            c_rdy  <= 1'b0;
            if (ph_new) begin
                ph_pend <= 1'b1;
                base    <= ph_base;
                n       <= ph_n;
            end
            if (stat_go) st_pend <= 1'b1;
            case (st)
                // ---- the template, after reset ----------------------------------------------------
                C_IR: begin
                    ra <= i;
                    st <= C_IW1;
                end
                C_IW1: st <= C_IW2;
                C_IW2: begin
                    we <= 1'b1; wa <= i; wd <= tq;
                    i  <= i + 11'd1;
                    st <= (i == 11'(NCELL - 1)) ? C_IDLE : C_IR;
                end
                C_IDLE: begin
                    if (c_v && !c_rdy) begin          // (c_v drops the clock after c_rdy)
                        c_rdy <= 1'b1;
                        if (c_op == 2'd0) begin
                            we <= 1'b1; wa <= 11'(row) * 11'd80 + 11'(col); wd <= {A_WHITE, c_ch[6:0]};
                            if (col == 7'd79) begin
                                col <= '0;
                                if (row == 5'd9) begin i <= 11'(3 * 80); st <= C_SR; end
                                else row <= row + 5'd1;
                            end else col <= col + 7'd1;
                        end else if (c_op == 2'd1) begin
                            if (col != 7'd0 || row != 5'd3) begin
                                we <= 1'b1;
                                wd <= {A_WHITE, 7'h20};
                                if (col == 7'd0) begin
                                    row <= row - 5'd1;
                                    col <= 7'd79;
                                    wa  <= 11'(row - 5'd1) * 11'd80 + 11'd79;
                                end else begin
                                    col <= col - 7'd1;
                                    wa  <= 11'(row) * 11'd80 + 11'(col - 7'd1);
                                end
                            end
                        end else begin
                            col <= '0;
                            if (row == 5'd9) begin i <= 11'(3 * 80); st <= C_SR; end
                            else row <= row + 5'd1;
                        end
                    end else if (ph_pend) begin
                        ph_pend <= 1'b0;
                        i       <= '0;
                        npos    <= '0;
                        st      <= C_PCLR;
                    end else if (st_pend) begin
                        st_pend <= 1'b0;
                        dd_f    <= '0;
                        dd_v    <= 16'(spd);
                        dd_b    <= '0;
                        dd_i    <= '0;
                        st      <= C_DD;
                    end
                end
                // ---- scroll: rows 4..9 up one, then row 9 cleared -----------------------------------
                C_SR: begin
                    ra <= i + 11'd80;
                    st <= C_SW1;
                end
                C_SW1: st <= C_SW2;
                C_SW2: begin
                    we <= 1'b1; wa <= i; wd <= rq;
                    i  <= i + 11'd1;
                    if (i == 11'(9 * 80 - 1)) begin
                        i  <= 11'(9 * 80);
                        st <= C_SCLR;
                    end else st <= C_SR;
                end
                C_SCLR: begin
                    we <= 1'b1; wa <= i; wd <= {A_DIM, 7'h20};
                    i  <= i + 11'd1;
                    if (i == 11'(10 * 80 - 1)) st <= C_IDLE;
                end
                // ---- the phoneme panel ----------------------------------------------------------
                C_PCLR: begin
                    we <= 1'b1; wa <= 11'(PH0) + i; wd <= {A_DIM, 7'h20};
                    i  <= i + 11'd1;
                    if (i == 11'(NPH - 1)) begin
                        k    <= '0;
                        pcell <= '0;
                        st   <= C_PTOK;
                    end
                end
                C_PTOK: begin
                    if (k == n) st <= C_IDLE;
                    else begin
                        ra2 <= base + 9'(k);
                        st  <= C_PTW;
                    end
                end
                C_PTW: st <= C_PTD;
                C_PTD: begin
                    tok <= rd2;
                    st  <= C_PT2;
                    j   <= '0;
                    len <= '0;               // (computed in C_PT2 from tok)
                end
                C_PT2: begin
                    tn_q <= t_nm;
                    tl_q <= t_len;
                    tc_q <= t_cell;
                    st   <= C_PCH;
                end
                C_PCH: begin
                    if (j == 2'd0 && 10'(tc_q) + 10'(tl_q) > 10'(NPH)) st <= C_IDLE;   // full: the rest unseen
                    else begin
                        if (j == 2'd0) begin
                            pos_we <= 1'b1; pos_wa <= npos[6:0]; pos_wd <= {tc_q, tl_q};
                            npos <= npos + 8'd1;
                        end
                        we <= 1'b1;
                        wa <= 11'(PH0) + 11'(tc_q) + 11'(j);
                        wd <= {tok[10] ? A_DICT : A_RULE, t_ch[6:0]};
                        if (j + 2'd1 == tl_q) begin
                            pcell <= tc_q + 9'(tl_q) + 9'd1;
                            k    <= k + 8'd1;
                            st   <= C_PTOK;
                        end else j <= j + 2'd1;
                    end
                end
                // ---- the status row -------------------------------------------------------------
                C_DD: begin
                    if (dd_i == 5'd16) begin
                        bcd[dd_f] <= dd_b;
                        dd_i <= '0;
                        dd_b <= '0;
                        dd_f <= dd_f + 2'd1;
                        dd_v <= (dd_f == 2'd0) ? 16'(f0top) : (dd_f == 2'd1) ? n_words : n_rules;
                        if (dd_f == 2'd3) begin
                            i  <= '0;
                            st <= C_SW;
                        end
                    end else begin
                        logic [19:0] a;
                        a = dd_b;
                        for (int q = 0; q < 5; q++)
                            if (a[4 * q +: 4] >= 4'd5) a[4 * q +: 4] = a[4 * q +: 4] + 4'd3;
                        dd_b <= {a[18:0], dd_v[15]};
                        dd_v <= {dd_v[14:0], 1'b0};
                        dd_i <= dd_i + 5'd1;
                    end
                end
                default: begin                 // C_SW: the status characters
                    we <= 1'b1; wa <= 11'd81 + i; wd <= {A_WHITE, s_ch[6:0]};
                    i  <= i + 11'd1;
                    if (i == 11'(TT_NSTAT - 1)) st <= C_IDLE;
                end
            endcase
        end
    end
endmodule
