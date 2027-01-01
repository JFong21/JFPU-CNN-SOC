// The text panel's numbers (sl_model.FIELDS, dynamic_text): on go, the values are taken, then each
// field is written digit by digit from the right into the dynamic text memory that sl_vga shows
// (DYN_ROWS x 20 cells, cell (row - 3) x 20 + column - 60, chesshw font codes, 0 = blank).
// Unsigned fields: right-aligned, clipped to the field's digits, leading zeros blank. Signed: the
// same with '+' or '-' just left of the digits. Mode: a 13-character name. A digit is v mod 10
// with v / 10 = (v x 0xCCCCCD) >> 27 (exact below 2^24), one a clock.
module sl_text import sl_pkg::*; (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        go,
    input  logic [31:0] scans,
    input  logic [16:0] x, y,
    input  logic [15:0] th,
    input  logic [31:0] score,
    input  logic [4:0]  dx, dy, k,
    input  logic [31:0] clocks,
    input  logic [31:0] drop,
    input  logic [1:0]  mode,
    output logic        tw_we,
    output logic [7:0]  tw_addr,
    output logic [5:0]  tw_code
);
`include "sl_tables.svh"
    localparam int NF = 11;
    logic [23:0] val [NF];
    logic        neg [NF];
    logic [1:0]  mode_q;
    logic        run, pend;
    logic [3:0]  f;
    logic [3:0]  p;                      // characters left in the field
    logic [23:0] v;
    logic        sgn;                    // the sign is still to be written

    function automatic logic [23:0] clip(input logic [31:0] a, input logic [3:0] n);
        automatic logic [31:0] mx = (n == 4'd3) ? 32'd999 : (n == 4'd5) ? 32'd99_999 : 32'd9_999_999;
        return (a > mx) ? mx[23:0] : a[23:0];
    endfunction
    function automatic logic [23:0] mag(input logic [4:0] a);
        return a[4] ? 24'(5'(-a)) : 24'(a);
    endfunction
    // field geometry: cell of its first character, length, kind (0 u, 1 s, 2 mode)
    logic [7:0] f_cell;
    logic [3:0] f_len;
    logic [1:0] f_kind;
    always_comb begin
        case (f)
            4'd0:  begin f_cell = 8'd12;  f_len = 4'd7;  f_kind = 2'd0; end
            4'd1:  begin f_cell = 8'd34;  f_len = 4'd5;  f_kind = 2'd0; end
            4'd2:  begin f_cell = 8'd54;  f_len = 4'd5;  f_kind = 2'd0; end
            4'd3:  begin f_cell = 8'd76;  f_len = 4'd3;  f_kind = 2'd0; end
            4'd4:  begin f_cell = 8'd92;  f_len = 4'd7;  f_kind = 2'd0; end
            4'd5:  begin f_cell = 8'd108; f_len = 4'd3;  f_kind = 2'd1; end
            4'd6:  begin f_cell = 8'd112; f_len = 4'd3;  f_kind = 2'd1; end
            4'd7:  begin f_cell = 8'd116; f_len = 4'd3;  f_kind = 2'd1; end
            4'd8:  begin f_cell = 8'd132; f_len = 4'd7;  f_kind = 2'd0; end
            4'd9:  begin f_cell = 8'd154; f_len = 4'd5;  f_kind = 2'd0; end
            default: begin f_cell = 8'd186; f_len = 4'd13; f_kind = 2'd2; end
        endcase
    end

    wire [47:0] prod = 48'(v) * 48'h00CC_CCCD;
    wire [23:0] q10 = 24'(prod >> 27);
    wire [3:0]  dig = 4'(v - q10 * 24'd10);
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            run <= 1'b0; pend <= 1'b0; f <= '0; p <= '0; v <= '0; sgn <= 1'b0; mode_q <= '0;
            tw_we <= 1'b0; tw_addr <= '0; tw_code <= '0;
            for (int i = 0; i < NF; i++) begin val[i] <= '0; neg[i] <= 1'b0; end
        end else begin
            tw_we <= 1'b0;
            if (go) pend <= 1'b1;
            if (!run) begin
                if (pend || go) begin
                    pend <= 1'b0; run <= 1'b1; f <= '0; p <= 4'd7; v <= clip(scans, 4'd7); sgn <= 1'b0;
                    val[1] <= clip(32'((34'(x) * 34'd50) >> 8), 4'd5);
                    val[2] <= clip(32'((34'(y) * 34'd50) >> 8), 4'd5);
                    val[3] <= 24'((32'(th) * 32'd360) >> 16);
                    val[4] <= clip(score, 4'd7);
                    val[5] <= mag(dx); neg[5] <= dx[4];
                    val[6] <= mag(dy); neg[6] <= dy[4];
                    val[7] <= mag(k);  neg[7] <= k[4];
                    val[8] <= clip(clocks, 4'd7);
                    val[9] <= clip(drop, 4'd5);
                    mode_q <= mode;
                end
            end else begin
                tw_we <= 1'b1;
                tw_addr <= f_cell + 8'(p) - 8'd1;
                if (f_kind == 2'd2) tw_code <= sl_mode(mode_q, p - 4'd1);
                else if (p == f_len || v != '0) tw_code <= 6'(dig) + 6'd1;
                else if (sgn) tw_code <= neg[f] ? 6'd38 : 6'd37;
                else tw_code <= 6'd0;
                if (p != f_len && v == '0) sgn <= 1'b0;          // the sign went (or a blank)
                v <= q10;
                if (p == 4'd1) begin
                    if (f == 4'(NF - 1)) run <= 1'b0;
                    else begin
                        automatic logic [3:0] nf = f + 1'b1;
                        f <= nf;
                        p <= (nf == 4'd1 || nf == 4'd2 || nf == 4'd9) ? 4'd5 : (nf == 4'd3 || nf >= 4'd5 && nf <= 4'd7) ? 4'd3 :
                             (nf == 4'd10) ? 4'd13 : 4'd7;
                        v <= val[nf];
                        sgn <= nf >= 4'd5 && nf <= 4'd7;
                    end
                end else p <= p - 1'b1;
            end
        end
    end
endmodule
