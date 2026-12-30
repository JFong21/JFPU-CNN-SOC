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
    output logic [15:0] tk_lit,
    input  logic        tk_rdy,
    output logic        busy,
    output logic        fin                // pulse: every clause sent (now start the solve)
);
    typedef enum logic [2:0] {S_IDLE, S_LD, S_ALO, S_AMO, S_GIV} st_e;
    st_e        st;
    logic [8:0] grp;                       // 0..323
    logic [3:0] k1, k2;
    logic [1:0] half;                      // AMO: first literal, second literal, end
    logic [6:0] gi;

    // cell of unit g (0..26), member k (0..8)
    function automatic logic [6:0] ucell(input logic [4:0] g, input logic [3:0] k);
        logic [3:0] r, c, b;
        if (g < 5'd9) begin r = 4'(g); c = k; end
        else if (g < 5'd18) begin r = k; c = 4'(g - 5'd9); end
        else begin
            b = 4'(g - 5'd18);
            r = 4'(3 * (b / 3) + k / 3);
            c = 4'(3 * (b % 3) + k % 3);
        end
        return 7'(9 * r + c);
    endfunction

    // variable of member k in the current group
    function automatic logic [9:0] gvar(input logic [8:0] gp, input logic [3:0] k);
        logic [8:0] q;
        logic [3:0] d;
        logic [4:0] g;
        if (gp < 9'd81) return 10'(9 * gp + k + 1);
        q = gp - 9'd81;
        d = 4'(q / 27);
        g = 5'(q % 27);
        return 10'(9 * ucell(g, k) + d + 1);
    endfunction

    assign gr_i = gi;
    assign busy = st != S_IDLE;

    always_comb begin
        tk_v = 0; tk_end = 0; tk_lit = '0;
        unique case (st)
            S_ALO: begin
                tk_v = 1;
                if (k1 == 4'd9) tk_end = 1; else tk_lit = {5'd0, gvar(grp, k1), 1'b0};
            end
            S_AMO: begin
                tk_v = 1;
                if (half == 2'd0) tk_lit = {5'd0, gvar(grp, k1), 1'b1};
                else if (half == 2'd1) tk_lit = {5'd0, gvar(grp, k2), 1'b1};
                else tk_end = 1;
            end
            S_GIV: if (gr_d != '0) begin
                tk_v = 1;
                if (half == 2'd0) tk_lit = {5'd0, 10'(9 * gi + gr_d), 1'b0};
                else tk_end = 1;
            end
            default: ;
        endcase
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; grp <= '0; k1 <= '0; k2 <= '0; half <= '0; gi <= '0;
            ld_start <= 0; fin <= 0;
        end else begin
            ld_start <= 0; fin <= 0;
            unique case (st)
            S_IDLE: if (start) begin ld_start <= 1; st <= S_LD; end
            S_LD: begin grp <= '0; k1 <= '0; st <= S_ALO; end
            S_ALO: if (tk_rdy) begin
                if (k1 == 4'd9) begin k1 <= '0; k2 <= 4'd1; half <= '0; st <= S_AMO; end
                else k1 <= k1 + 1'b1;
            end
            S_AMO: if (tk_rdy) begin
                if (half != 2'd2) half <= half + 1'b1;
                else begin
                    half <= '0;
                    if (k2 != 4'd8) k2 <= k2 + 1'b1;
                    else if (k1 != 4'd7) begin k1 <= k1 + 1'b1; k2 <= k1 + 4'd2; end
                    else if (grp != 9'd323) begin grp <= grp + 1'b1; k1 <= '0; st <= S_ALO; end
                    else begin gi <= '0; st <= S_GIV; end
                end
            end
            S_GIV: if (gr_d == '0 || (tk_rdy && half == 2'd1)) begin
                half <= '0;
                if (gi == 7'd80) begin fin <= 1; st <= S_IDLE; end
                else gi <= gi + 1'b1;
            end else if (tk_rdy) half <= half + 1'b1;
            default: st <= S_IDLE;
            endcase
        end
    end
endmodule
