// The changing text under the pictures (ct_model.dynamic_text), rewritten over and over: a snapshot
// of the numbers, then each field into the dynamic text memory that ct_vga shows (240 cells: rows
// 21..23, cell (row - 21) * 80 + column, chesshw font codes, 0 = blank). About 300 clocks a round.
//
// Fields (ct_model.FIELDS): scan, views, scans done, scans a second, lost views, the filter's name,
// the window, the level (signed), air scans. Numbers are right-aligned decimals, leading zeros
// blank, clipped to the digits (a sequential double dabble converts each, 20 clocks); the level
// puts its minus sign just before its first digit.
module ct_text import ct_pkg::*; (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [15:0] scan,
    input  logic [11:0] views,
    input  logic [31:0] scans,
    input  logic [15:0] sps,
    input  logic [31:0] lost,
    input  logic [1:0]  filt,
    input  logic [15:0] win,
    input  logic signed [15:0] lev,
    input  logic [31:0] air,
    output logic        tw_we,
    output logic [7:0]  tw_addr,
    output logic [5:0]  tw_code
);
`include "ct_tables.svh"
    localparam logic [5:0] C_MINUS = 6'd38;
    typedef enum logic [1:0] {S_SNAP, S_CONV, S_EMIT} st_t;
    st_t         st;
    logic [3:0]  f;                      // field 0..8
    logic [3:0]  k;                      // character in the field
    logic [4:0]  step;
    logic [19:0] bin;
    logic [23:0] bcd, bcd_w;
    logic [19:0] v_num [9];
    logic        s_neg;
    logic [1:0]  s_filt;

    function automatic logic [19:0] clip(input logic [31:0] v, input logic [19:0] mx);
        return (v > 32'(mx)) ? mx : 20'(v);
    endfunction

    // field geometry: row 0 or 2 (of 21..23), the value's first column, its width
    logic [1:0] f_row;
    logic [6:0] f_col;
    logic [3:0] f_len;
    always_comb begin
        case (f)
            4'd0: begin f_row = 2'd0; f_col = 7'd9;  f_len = 4'd5; end
            4'd1: begin f_row = 2'd0; f_col = 7'd24; f_len = 4'd4; end
            4'd2: begin f_row = 2'd0; f_col = 7'd43; f_len = 4'd6; end
            4'd3: begin f_row = 2'd0; f_col = 7'd61; f_len = 4'd3; end
            4'd4: begin f_row = 2'd0; f_col = 7'd72; f_len = 4'd4; end
            4'd5: begin f_row = 2'd2; f_col = 7'd11; f_len = 4'd9; end
            4'd6: begin f_row = 2'd2; f_col = 7'd31; f_len = 4'd4; end
            4'd7: begin f_row = 2'd2; f_col = 7'd45; f_len = 4'd5; end
            default: begin f_row = 2'd2; f_col = 7'd63; f_len = 4'd4; end
        endcase
    end

    // the character at (f, k)
    logic [5:0] ch;
    always_comb begin
        logic [2:0] j, nd;
        logic [3:0] dg;
        j = 3'(f_len - 4'd1 - k);         // digit position from the right
        dg = bcd[4*j +: 4];
        nd = 3'd1;
        for (int q = 1; q < 6; q++) if (bcd[4*q +: 4] != 4'd0) nd = 3'(q + 1);
        ch = 6'd0;
        if (f == 4'd5) ch = ct_fname(s_filt, k);
        else if (j < nd) ch = 6'(dg) + 6'd1;
        else if (f == 4'd7 && s_neg && j == nd) ch = C_MINUS;
    end

    always_comb begin
        bcd_w = bcd;
        for (int q = 0; q < 6; q++)
            if (bcd_w[4*q +: 4] >= 4'd5) bcd_w[4*q +: 4] = bcd_w[4*q +: 4] + 4'd3;
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_SNAP; f <= '0; k <= '0; step <= '0; bin <= '0; bcd <= '0; s_neg <= 1'b0; s_filt <= '0;
            tw_we <= 1'b0; tw_addr <= '0; tw_code <= '0;
            for (int q = 0; q < 9; q++) v_num[q] <= '0;
        end else begin
            tw_we <= 1'b0;
            case (st)
                S_SNAP: begin
                    automatic logic [15:0] al = lev[15] ? 16'(-lev) : 16'(lev);
                    v_num[0] <= clip({16'd0, scan}, 20'd99999);
                    v_num[1] <= clip({20'd0, views}, 20'd9999);
                    v_num[2] <= clip(scans, 20'd999999);
                    v_num[3] <= clip({16'd0, sps}, 20'd999);
                    v_num[4] <= clip(lost, 20'd9999);
                    v_num[5] <= '0;
                    v_num[6] <= clip({16'd0, win}, 20'd9999);
                    v_num[7] <= clip({16'd0, al}, 20'd9999);
                    v_num[8] <= clip(air, 20'd9999);
                    s_neg <= lev[15]; s_filt <= filt;
                    f <= '0; bin <= clip({16'd0, scan}, 20'd99999); bcd <= '0; step <= '0;
                    st <= S_CONV;
                end
                S_CONV: begin
                    bcd <= {bcd_w[22:0], bin[19]};
                    bin <= {bin[18:0], 1'b0};
                    step <= step + 1'b1;
                    if (step == 5'd19) begin st <= S_EMIT; k <= '0; end
                end
                default: begin                   // S_EMIT
                    tw_we   <= 1'b1;
                    tw_addr <= 8'(f_row) * 8'd80 + 8'(f_col) + 8'(k);
                    tw_code <= ch;
                    if (k == f_len - 4'd1) begin
                        if (f == 4'd8) st <= S_SNAP;
                        else begin
                            f <= f + 1'b1;
                            bin <= v_num[f + 1'b1];
                            bcd <= '0; step <= '0;
                            st <= S_CONV;
                        end
                    end else k <= k + 1'b1;
                end
            endcase
        end
    end
endmodule
