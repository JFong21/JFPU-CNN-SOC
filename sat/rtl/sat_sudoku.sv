// sat_sudoku: encodes the 9x9 grid as CNF on the board and streams it into the solver, clause for
// clause the encoding of sat/model/puzzles.py sudoku():
//   variable v(cell, k) = 9 cell + k + 1 ("cell holds digit k+1")
//   324 groups of 9 variables, each: at least one (one 9-literal clause), at most one (36 pairs)
//     groups 0..80:    cell c, the 9 digits                       v(c, k)
//     groups 81..323:  digit d (outer) x unit g (inner, rows 0-8, columns 9-17, boxes 18-26),
//                      the 9 cells of the unit                    v(cell(g, k), d)
//   then a unit clause per given digit.
// 11,988 clauses + givens; ~25k literal tokens at one per clock (the solver takes a token every 2).
module sat_sudoku (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        start,
    output logic [6:0]  gr_i,              // grid read (combinational answer)
    input  logic [3:0]  gr_d,
    output logic        ld_start,
    output logic        tk_v,
    output logic        tk_end,
    output logic [15:0] tk_lit,             // registered
    input  logic        tk_rdy,
    output logic        busy,
    output logic        fin                // pulse: every clause sent (now start the solve)
);
    typedef enum logic [2:0] {S_IDLE, S_LD, S_ALO, S_AMO, S_GIV, S_DRAIN} st_e;
    st_e        st;
    logic [8:0] grp;                       // 0..323
    logic [3:0] k1, k2;
    logic [1:0] half;                      // AMO: first literal, second literal, end
    logic [6:0] gi;

    // x / 3 and x % 3 for x = 0..8 as tables (a divider here was the slowest path of the board)
    function automatic logic [1:0] div3(input logic [3:0] x);
        logic [1:0] q;
        case (x)
            4'd0, 4'd1, 4'd2: q = 2'd0;
            4'd3, 4'd4, 4'd5: q = 2'd1;
            default:          q = 2'd2;
        endcase
        return q;
    endfunction
    function automatic logic [1:0] mod3(input logic [3:0] x);
        logic [1:0] m;
        case (x)
            4'd0, 4'd3, 4'd6: m = 2'd0;
            4'd1, 4'd4, 4'd7: m = 2'd1;
            default:          m = 2'd2;
        endcase
        return m;
    endfunction
    // cell of unit g (0..26: rows, columns, boxes), member k (0..8)
    function automatic logic [6:0] ucell(input logic [4:0] g, input logic [3:0] k);
        logic [3:0] r, c, b;
        b = 4'(g - 5'd18);
        if (g < 5'd9) begin r = 4'(g); c = k; end
        else if (g < 5'd18) begin r = k; c = 4'(g - 5'd9); end
        else begin
            r = {div3(b), 1'b0} + 4'(div3(b)) + 4'(div3(k));       // 3 * (b / 3) + k / 3
            c = {mod3(b), 1'b0} + 4'(mod3(b)) + 4'(mod3(k));       // 3 * (b % 3) + k % 3
        end
        return {r, 3'd0} + 7'(r) + 7'(c);               // 9 * r + c
    endfunction

    // variable of member k in the current group: a cell group (grp < 81: var 9*cell + k + 1) or
    // digit ud of unit ug (counters kept beside grp, so no division by 27 here)
    logic [3:0] ud;
    logic [4:0] ug;
    function automatic logic [9:0] gvar(input logic [8:0] gp, input logic [3:0] k);
        logic [9:0] r;
        if (gp < 9'd81) r = {gp[6:0], 3'd0} + 10'(gp) + 10'(k) + 10'd1;
        else r = {ucell(ug, k), 3'd0} + 10'(ucell(ug, k)) + 10'(ud) + 10'd1;   // 9 * cell + d + 1
        return r;
    endfunction

    assign gr_i = gi;
    assign busy = st != S_IDLE;

    // the generator's token this clock (g_*), and a register in front of the solver (tk_*): the
    // generator moves on when its token goes into the register (fire)
    logic       g_v, g_end, fire, take;
    logic [15:0] g_lit;
    assign take = tk_v && tk_rdy;
    assign fire = g_v && (!tk_v || take);
    always_comb begin
        g_v = 0; g_end = 0; g_lit = '0;
        unique case (st)
            S_ALO: begin
                g_v = 1;
                if (k1 == 4'd9) g_end = 1; else g_lit = {5'd0, gvar(grp, k1), 1'b0};
            end
            S_AMO: begin
                g_v = 1;
                if (half == 2'd0) g_lit = {5'd0, gvar(grp, k1), 1'b1};
                else if (half == 2'd1) g_lit = {5'd0, gvar(grp, k2), 1'b1};
                else g_end = 1;
            end
            S_GIV: if (gr_d != '0) begin
                g_v = 1;
                if (half == 2'd0) g_lit = {5'd0, {gi, 3'd0} + 10'(gi) + 10'(gr_d), 1'b0};
                else g_end = 1;
            end
            default: ;
        endcase
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; grp <= '0; k1 <= '0; k2 <= '0; half <= '0; gi <= '0; ud <= '0; ug <= '0;
            ld_start <= 0; fin <= 0; tk_v <= 0; tk_end <= 0; tk_lit <= '0;
        end else begin
            ld_start <= 0; fin <= 0;
            if (take) tk_v <= 0;
            if (fire) begin tk_v <= 1; tk_end <= g_end; tk_lit <= g_lit; end
            unique case (st)
            S_IDLE: if (start) begin ld_start <= 1; st <= S_LD; end
            S_LD: begin grp <= '0; k1 <= '0; ud <= '0; ug <= '0; st <= S_ALO; end
            S_ALO: if (fire) begin
                if (k1 == 4'd9) begin k1 <= '0; k2 <= 4'd1; half <= '0; st <= S_AMO; end
                else k1 <= k1 + 1'b1;
            end
            S_AMO: if (fire) begin
                if (half != 2'd2) half <= half + 1'b1;
                else begin
                    half <= '0;
                    if (k2 != 4'd8) k2 <= k2 + 1'b1;
                    else if (k1 != 4'd7) begin k1 <= k1 + 1'b1; k2 <= k1 + 4'd2; end
                    else if (grp != 9'd323) begin
                        grp <= grp + 1'b1; k1 <= '0; st <= S_ALO;
                        if (grp >= 9'd81) begin                // unit groups: g inner, d outer
                            if (ug == 5'd26) begin ug <= '0; ud <= ud + 1'b1; end
                            else ug <= ug + 1'b1;
                        end
                    end
                    else begin gi <= '0; st <= S_GIV; end
                end
            end
            S_GIV: if (gr_d == '0 || (fire && half == 2'd1)) begin
                half <= '0;
                if (gi == 7'd80) st <= S_DRAIN;
                else gi <= gi + 1'b1;
            end else if (fire) half <= half + 1'b1;
            S_DRAIN: if (!tk_v || take) begin fin <= 1; st <= S_IDLE; end
            default: st <= S_IDLE;
            endcase
        end
    end
endmodule
