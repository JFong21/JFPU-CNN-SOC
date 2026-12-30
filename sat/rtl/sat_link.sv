// sat_link: the PC protocol over the USB-UART (bytes in from ch_uart, bytes out to it).
//
// PC -> board (little-endian numbers):
//   'L' nv:u16 ncl:u32  then ncl clauses, each: literal codes u16 (2 var + sign) ..., u16 0
//                       loads a CNF (a lone u16 0 is the empty clause)
//   'S' limit:u32 maxl:u32 flags:u8   solve the loaded CNF (limit = conflicts, 0 none; maxl =
//                       first learnt clause limit, 0 = 2000; flags bit0 proof, bit1 Sudoku view)
//   'G' 81 x u8         the Sudoku grid (0 = empty), row by row: the display and the board's
//                       own encoder use it
//   'Y' limit:u32 flags:u8   encode the grid on the board (sat_sudoku) and solve it
//   'X'                 stop (the solver answers UNKNOWN at its next decision)
//   'Q'                 ask for a progress packet
// board -> PC:
//   'R' result:u8 conflicts decisions props restarts reductions:u32 cycles:u40 nv:u16 (29 bytes),
//       then for SAT the model: ceil(nv/8) bytes, bit i of byte j = variable 8 j + i + 1
//       result: 1 SAT, 2 UNSAT, 3 UNKNOWN (limit/stop), 4 out of memory, 5 self-check failed,
//       6 load error (bad literal / too big)
//   'P' the same 29 bytes with result 0, while solving (answer to 'Q')
//   'D' n:u8 n bytes    binary DRAT proof, when flags bit0 was set; the 'R' follows the last one
//   'C'                 a solve was abandoned by a new load ('L' or 'Y' while solving): the 'D'
//                       bytes since the last 'R' belong to no answer (the rest are dropped here)
// While the board encodes its own Sudoku (sy_busy), 'L' 'S' 'Y' 'G' wait in the receive buffer
// (the encoder takes 142.5k clocks, 1.43 ms at 100 MHz: 143 bytes at 1 Mbaud, 190 at 75 MHz;
// the buffer holds 256), and the board's own solve keys are ignored while a command is being
// received (act).
module sat_link #(
    parameter int VW = 12,
    parameter int PBD = 512                   // proof byte buffer
)(
    input  logic          clk,
    input  logic          rst_n,
    input  logic          rx_v,
    input  logic [7:0]    rx_d,
    output logic          tx_v,
    output logic [7:0]    tx_d,
    input  logic          tx_busy,
    // solver
    output logic          ld_start,
    output logic [VW-1:0] ld_nv,
    output logic          ld_bad,
    output logic          tk_v,
    output logic          tk_end,
    output logic [15:0]   tk_lit,
    input  logic          tk_rdy,
    output logic          go,
    output logic [31:0]   go_limit,
    output logic [19:0]   go_maxl,
    output logic          go_proof,
    output logic          stop,
    input  logic          busy,
    input  logic          done,
    input  logic [2:0]    result,
    input  logic [31:0]   st_conf, st_dec, st_prop, st_rest, st_red,
    input  logic [39:0]   st_cyc,
    input  logic [VW-1:0] st_nv,
    output logic [VW-1:0] mr_var,
    input  logic [1:0]    mr_val,
    input  logic          pb_v,               // proof bytes (sat_drat)
    input  logic [7:0]    pb_d,
    output logic          pb_rdy,
    input  logic          proof_idle,         // no proof token left inside the solver
    input  logic          flush,              // a load while solving: the proof so far is void
    input  logic          sy_busy,            // the board's Sudoku encoder is loading the solver
    output logic          act,                // a command is being received
    // Sudoku
    output logic          gw_v,
    output logic [6:0]    gw_i,
    output logic [3:0]    gw_d,
    output logic          sy_go,              // encode the grid and solve
    output logic          sudoku_view,
    input  logic          sy_go_local,        // the board's own solve (keys/buttons): Sudoku view
    input  logic          stop_local
);
    // ------------------------------------------------------------ receive
    logic       rf_pop;
    logic [7:0] rf_d;
    logic [8:0] rf_cnt;
    sat_fifo #(8, 256) m_rf (.clk, .rst_n, .clr(1'b0), .push(rx_v), .din(rx_d), .pop(rf_pop), .dout(rf_d), .cnt(rf_cnt));
    wire rf_v = rf_cnt != '0;

    typedef enum logic [3:0] {C_CMD, C_LHDR, C_LIT, C_TOK, C_SARG, C_GRID, C_YARG} cst_e;
    cst_e        cs;
    logic [7:0]  cmd;
    logic [3:0]  nb;                          // argument bytes so far
    logic [71:0] arg;
    logic [31:0] ncl;
    logic [7:0]  lo;
    logic        half;
    logic [6:0]  gi;
    logic        tok_pend;
    // commands that load the solver or change the grid wait while the board's encoder runs
    wire hold = sy_busy && (rf_d == "L" || rf_d == "S" || rf_d == "Y" || rf_d == "G");

    always_comb begin
        rf_pop = 0;
        unique case (cs)
            C_CMD: rf_pop = rf_v && !hold;
            C_LHDR, C_SARG, C_GRID, C_YARG: rf_pop = rf_v;
            C_LIT: rf_pop = rf_v && !tok_pend;
            default: ;
        endcase
    end

    assign tk_v = tok_pend;
    // act stays up for 2^15 clocks (0.33 ms at 100 MHz, ~30 byte times) after the PC's last
    // byte: a key press between an 'L' and the 'S' right behind it must not take the solver
    logic [14:0] quiet;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) quiet <= '0;
        else if (cs != C_CMD || rf_v) quiet <= '1;
        else if (quiet != '0) quiet <= quiet - 1'b1;
    assign act  = cs != C_CMD || rf_v || quiet != '0;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cs <= C_CMD; cmd <= '0; nb <= '0; arg <= '0; ncl <= '0; lo <= '0; half <= 0; gi <= '0;
            tok_pend <= 0; tk_end <= 0; tk_lit <= '0; ld_bad <= 0;
            ld_start <= 0; ld_nv <= '0; go <= 0; go_limit <= '0; go_maxl <= '0; go_proof <= 0;
            stop <= 0; gw_v <= 0; gw_i <= '0; gw_d <= '0; sy_go <= 0; sudoku_view <= 0;
        end else begin
            ld_start <= 0; go <= 0; gw_v <= 0; sy_go <= 0;
            if (tok_pend && tk_rdy) tok_pend <= 0;
            if (done || ld_start) stop <= 0;    // a load ends the solve a stop was meant for
            if (stop_local && busy) stop <= 1;
            if (sy_go_local) sudoku_view <= 1;
            unique case (cs)
            C_CMD: if (rf_v && !hold) begin
                cmd <= rf_d; nb <= '0;
                unique case (rf_d)
                    "L": cs <= C_LHDR;
                    "S": cs <= C_SARG;
                    "Y": cs <= C_YARG;
                    "G": begin cs <= C_GRID; gi <= '0; end
                    "X": if (busy) stop <= 1;
                    default: ;                    // 'Q' is seen by the sender; others ignored
                endcase
            end
            C_LHDR: if (rf_v) begin
                arg <= {rf_d, arg[71:8]};
                nb  <= nb + 1'b1;
                if (nb == 4'd5) begin
                    ld_start <= 1;
                    // a variable count the solver can't hold: load 0 variables and flag it, so
                    // the solve answers 6 (load error)
                    ld_bad <= (arg[47:32] == '0) || (arg[47:32] > 16'((1 << VW) - 1));
                    ld_nv  <= VW'(arg[47:32]);
                    ncl <= {rf_d, arg[71:48]};
                    half <= 0;
                    cs <= ({rf_d, arg[71:48]} == '0) ? C_CMD : C_LIT;
                end
            end
            C_LIT: if (rf_v && !tok_pend) begin
                if (!half) begin lo <= rf_d; half <= 1; end
                else begin
                    half <= 0;
                    tok_pend <= 1; tk_lit <= {rf_d, lo}; tk_end <= ({rf_d, lo} == 16'd0);
                    if ({rf_d, lo} == 16'd0) begin
                        ncl <= ncl - 1'b1;
                        if (ncl == 32'd1) cs <= C_CMD;
                    end
                end
            end
            C_SARG: if (rf_v) begin
                arg <= {rf_d, arg[71:8]};
                nb  <= nb + 1'b1;
                if (nb == 4'd8) begin              // limit(4) maxl(4) flags(1): arg holds 8, rf_d flags
                    go <= 1;
                    go_limit <= arg[39:8];
                    go_maxl  <= (arg[71:40] == '0) ? 20'd2000 :
                                (arg[71:60] != '0) ? 20'hFFFFF : arg[59:40];
                    go_proof <= rf_d[0];
                    sudoku_view <= rf_d[1];
                    cs <= C_CMD;
                end
            end
            C_YARG: if (rf_v) begin
                arg <= {rf_d, arg[71:8]};
                nb  <= nb + 1'b1;
                if (nb == 4'd4) begin
                    sy_go <= 1;
                    go_limit <= arg[71:40];
                    go_maxl  <= 20'd2000;
                    go_proof <= rf_d[0];
                    sudoku_view <= 1;
                    cs <= C_CMD;
                end
            end
            C_GRID: if (rf_v) begin
                gw_v <= 1; gw_i <= gi; gw_d <= (rf_d > 8'd9) ? 4'd0 : rf_d[3:0];
                gi <= gi + 1'b1;
                if (gi == 7'd80) cs <= C_CMD;
            end
            default: cs <= C_CMD;
            endcase
        end
    end

    // ------------------------------------------------------------ proof buffer
    logic        pf_pop;
    logic [7:0]  pf_d;
    logic [$clog2(PBD):0] pf_cnt;
    sat_fifo #(8, PBD) m_pf (.clk, .rst_n, .clr(1'b0), .push(pb_v && pb_rdy), .din(pb_d), .pop(pf_pop), .dout(pf_d),
                             .cnt(pf_cnt));
    assign pb_rdy = pf_cnt != PBD[$clog2(PBD):0];

    // ------------------------------------------------------------ send
    typedef enum logic [2:0] {T_IDLE, T_STAT, T_MODEL, T_PHDR, T_PLEN, T_PDAT, T_CAN} tst_e;
    tst_e        ts;
    logic        res_pend, q_pend;
    logic [5:0]  bi;                          // stat packet byte
    logic [7:0]  kind, mbyte;
    logic [2:0]  sres;
    logic [31:0] s_conf, s_dec, s_prop, s_rest, s_red;
    logic [39:0] s_cyc;
    logic [VW-1:0] s_nv;
    logic [VW:0]   mv;                        // model: next variable to read
    logic [3:0]    mb;                        // bits gathered
    logic          mwait;
    logic [7:0]    plen, pleft;
    // an abandoned solve: its proof bytes not yet promised to a 'D' packet are dropped, then 'C'
    localparam int PW = $clog2(PBD) + 1;
    logic [PW-1:0] pdrop;
    logic          c_pend;
    wire  [8:0]    promised = (ts == T_PHDR || ts == T_PLEN || ts == T_PDAT) ? {1'b0, pleft} : 9'd0;
    wire           drop = (ts == T_IDLE) && pdrop != '0;
    wire  [8:0]    proof_all = (pf_cnt > 255) ? 9'd255 : 9'(pf_cnt);

    logic [7:0] sbyte;
    always_comb begin
        unique case (bi)
            6'd0: sbyte = kind;          6'd1: sbyte = 8'(sres);
            6'd2: sbyte = s_conf[7:0];   6'd3: sbyte = s_conf[15:8];  6'd4: sbyte = s_conf[23:16]; 6'd5: sbyte = s_conf[31:24];
            6'd6: sbyte = s_dec[7:0];    6'd7: sbyte = s_dec[15:8];   6'd8: sbyte = s_dec[23:16];  6'd9: sbyte = s_dec[31:24];
            6'd10: sbyte = s_prop[7:0];  6'd11: sbyte = s_prop[15:8]; 6'd12: sbyte = s_prop[23:16]; 6'd13: sbyte = s_prop[31:24];
            6'd14: sbyte = s_rest[7:0];  6'd15: sbyte = s_rest[15:8]; 6'd16: sbyte = s_rest[23:16]; 6'd17: sbyte = s_rest[31:24];
            6'd18: sbyte = s_red[7:0];   6'd19: sbyte = s_red[15:8];  6'd20: sbyte = s_red[23:16];  6'd21: sbyte = s_red[31:24];
            6'd22: sbyte = s_cyc[7:0];   6'd23: sbyte = s_cyc[15:8];  6'd24: sbyte = s_cyc[23:16];
            6'd25: sbyte = s_cyc[31:24]; 6'd26: sbyte = s_cyc[39:32];
            6'd27: sbyte = 8'(s_nv);     6'd28: sbyte = 8'(16'(s_nv) >> 8);
            default: sbyte = 8'h00;
        endcase
    end

    assign mr_var = mv[VW-1:0];
    assign pf_pop = ((ts == T_PDAT) && !tx_busy && !tx_v_q) || drop;
    logic tx_v_q;                             // a byte handed to the UART last clock (busy lags)
    assign tx_v = (!tx_busy && !tx_v_q) && (ts == T_STAT || (ts == T_MODEL && !mwait && mb == 4'd8) ||
                                            ts == T_PHDR || ts == T_PLEN || ts == T_PDAT || ts == T_CAN);
    always_comb begin
        unique case (ts)
            T_STAT:  tx_d = sbyte;
            T_MODEL: tx_d = mbyte;
            T_PHDR:  tx_d = "D";
            T_PLEN:  tx_d = plen;
            T_PDAT:  tx_d = pf_d;
            T_CAN:   tx_d = "C";
            default: tx_d = 8'h00;
        endcase
    end

    wire want_q = (cs == C_CMD) && rf_v && rf_d == "Q";

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ts <= T_IDLE; res_pend <= 0; q_pend <= 0; bi <= '0; kind <= '0; sres <= '0;
            s_conf <= '0; s_dec <= '0; s_prop <= '0; s_rest <= '0; s_red <= '0; s_cyc <= '0; s_nv <= '0;
            mv <= '0; mb <= '0; mbyte <= '0; mwait <= 0; plen <= '0; pleft <= '0; tx_v_q <= 0;
            pdrop <= '0; c_pend <= 0;
        end else begin
            tx_v_q <= tx_v;
            if (done) res_pend <= 1;
            if (want_q) q_pend <= 1;
            // the bytes in the buffer after this clock, less those a 'D' packet has promised
            // (pf_cnt + push - pop - (promised - PDAT pop); a drop pop is in T_IDLE)
            if (flush) begin
                pdrop  <= PW'(pf_cnt + PW'(pb_v && pb_rdy) - PW'(drop) - PW'(promised));
                c_pend <= 1;
            end else if (drop) pdrop <= pdrop - 1'b1;
            unique case (ts)
            T_IDLE: begin
                if (pdrop != '0 || flush) ;    // dropping the abandoned proof
                else if (c_pend) begin
                    c_pend <= 0; ts <= T_CAN;
                end else if (res_pend && pf_cnt == '0 && !pb_v && proof_idle) begin
                    res_pend <= 0; kind <= "R"; sres <= result; ts <= T_STAT; bi <= '0;
                    s_conf <= st_conf; s_dec <= st_dec; s_prop <= st_prop; s_rest <= st_rest;
                    s_red <= st_red; s_cyc <= st_cyc; s_nv <= st_nv;
                end else if (pf_cnt != '0 && (pf_cnt >= 64 || res_pend || !busy)) begin
                    plen <= 8'(proof_all); pleft <= 8'(proof_all); ts <= T_PHDR;
                end else if (q_pend) begin
                    q_pend <= 0; kind <= "P"; sres <= '0; ts <= T_STAT; bi <= '0;
                    s_conf <= st_conf; s_dec <= st_dec; s_prop <= st_prop; s_rest <= st_rest;
                    s_red <= st_red; s_cyc <= st_cyc; s_nv <= st_nv;
                end
            end
            T_STAT: if (tx_v) begin
                bi <= bi + 1'b1;
                if (bi == 6'd28) begin
                    if (kind == "R" && sres == 3'd1) begin
                        ts <= T_MODEL; mv <= 1; mb <= '0; mwait <= 1;
                    end else ts <= T_IDLE;
                end
            end
            T_MODEL: begin
                // gather 8 bits: each read of mr_val comes back one clock after mr_var is set
                if (mwait) mwait <= 0;
                else if (mb != 4'd8) begin
                    mbyte <= {(mv <= {1'b0, s_nv}) && mr_val[0], mbyte[7:1]};
                    mb <= mb + 1'b1;
                    mv <= mv + 1'b1;
                    mwait <= 1;
                end else if (tx_v) begin
                    mb <= '0;
                    if (mv > {1'b0, s_nv}) ts <= T_IDLE;
                    else mwait <= 1;
                end
            end
            T_PHDR: if (tx_v) ts <= T_PLEN;
            T_PLEN: if (tx_v) ts <= T_PDAT;
            T_PDAT: if (tx_v) begin
                pleft <= pleft - 1'b1;
                if (pleft == 8'd1) ts <= T_IDLE;
            end
            T_CAN: if (tx_v) ts <= T_IDLE;
            default: ts <= T_IDLE;
            endcase
        end
    end
endmodule
