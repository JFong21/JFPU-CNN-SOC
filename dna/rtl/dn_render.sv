// The alignment as text for the screen: the first 2 x 76 columns of the alignment, three lines
// per block (reference, bars, query), into the text memory that dn_vga shows (rows 20..22 and
// 24..26, from column 2). Written every query, blanks past the alignment's end (and everywhere
// when there is no alignment), so the screen always shows the last query's.
//
// Text memory word: {class[1:0], font code[5:0]} at address {line 0..5, column 0..75}; class 0
// grey, 1 a match (green), 2 a mismatch (red), 3 a gap and the base across it (blue).
//   '=': ref base | query base (1)     'X': ref base, blank, query base (2)
//   'I': '-', blank, query base (3)    'D': ref base, blank, '-' (3)
// dn_model.py screen() draws the same.
module dn_render (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        go,
    input  logic        aligned,
    input  logic [9:0]  nruns,
    input  logic [6:0]  i_s,
    input  logic [9:0]  j_s,
    output logic [9:0]  op_ra,
    input  logic [15:0] op_rd,           // a clock after op_ra
    output logic [6:0]  q_i,
    input  logic [2:0]  q_b,
    output logic [9:0]  r_j,
    input  logic [1:0]  r_b,
    output logic        txt_we,
    output logic [9:0]  txt_wa,
    output logic [7:0]  txt_wd,
    output logic        done
);
    localparam int COLS = 76;
    typedef enum logic [2:0] {R_IDLE, R_NEXT, R_W1, R_GET, R_C0, R_C1, R_C2} st_t;
    st_t         st;
    logic [9:0]  k;                       // runs left (the buffer holds them last first)
    logic [1:0]  op;
    logic [13:0] rem;
    logic        blk, al;
    logic [6:0]  col;
    logic [6:0]  iw;
    logic [9:0]  jw;
    assign q_i = iw;
    assign r_j = jw;

    function automatic logic [5:0] letter(input logic [2:0] b);
        case (b)
            3'd0: return 6'd11;           // A
            3'd1: return 6'd13;           // C
            3'd2: return 6'd17;           // G
            3'd3: return 6'd30;           // T
            default: return 6'd24;        // N
        endcase
    endfunction
    localparam logic [5:0] DASH = 6'd38, BAR = 6'd46, BLANK = 6'd0;

    logic [7:0] c_ref, c_mid, c_qry;
    always_comb begin
        c_ref = {2'd0, BLANK}; c_mid = {2'd0, BLANK}; c_qry = {2'd0, BLANK};
        if (rem != '0)
            case (op)
                2'd0: begin c_ref = {2'd1, letter({1'b0, r_b})}; c_mid = {2'd1, BAR}; c_qry = {2'd1, letter(q_b)}; end
                2'd1: begin c_ref = {2'd2, letter({1'b0, r_b})}; c_qry = {2'd2, letter(q_b)}; end
                2'd2: begin c_ref = {2'd3, DASH}; c_qry = {2'd3, letter(q_b)}; end
                default: begin c_ref = {2'd3, letter({1'b0, r_b})}; c_qry = {2'd3, DASH}; end
            endcase
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= R_IDLE; k <= '0; op <= '0; rem <= '0; blk <= 1'b0; col <= '0; iw <= '0; jw <= '0; al <= 1'b0;
            op_ra <= '0; txt_we <= 1'b0; txt_wa <= '0; txt_wd <= '0; done <= 1'b0;
        end else begin
            txt_we <= 1'b0; done <= 1'b0;
            case (st)
                R_IDLE: if (go) begin
                    st <= R_NEXT; k <= nruns; rem <= '0; blk <= 1'b0; col <= '0; iw <= i_s; jw <= j_s; al <= aligned;
                end
                R_NEXT: if (rem == '0 && k != '0 && al) begin
                    op_ra <= k - 1'b1; k <= k - 1'b1; st <= R_W1;
                end else st <= R_C0;
                R_W1: st <= R_GET;
                R_GET: begin op <= op_rd[15:14]; rem <= op_rd[13:0]; st <= R_C0; end
                R_C0: begin txt_we <= 1'b1; txt_wa <= {blk, 2'd0, col}; txt_wd <= c_ref; st <= R_C1; end
                R_C1: begin txt_we <= 1'b1; txt_wa <= {blk, 2'd1, col}; txt_wd <= c_mid; st <= R_C2; end
                R_C2: begin
                    txt_we <= 1'b1; txt_wa <= {blk, 2'd2, col}; txt_wd <= c_qry;
                    if (rem != '0) begin
                        rem <= rem - 1'b1;
                        if (op != 2'd3) iw <= iw + 1'b1;          // '=', 'X', 'I' use a query base
                        if (op != 2'd2) jw <= jw + 1'b1;          // '=', 'X', 'D' a reference base
                    end
                    if (col == 7'(COLS - 1)) begin
                        col <= '0;
                        if (blk) begin st <= R_IDLE; done <= 1'b1; end
                        else begin blk <= 1'b1; st <= R_NEXT; end
                    end else begin col <= col + 1'b1; st <= R_NEXT; end
                end
                default: st <= R_IDLE;
            endcase
        end
    end
endmodule
