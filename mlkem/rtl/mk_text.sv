// The screen's changing text (model/mk_screen.py FIELDS), rewritten over and over: each field's
// value (vals[], the order of mk_screen.VALS) into the text memory mk_vga shows, 2400 cells of
// {class, character code} (code 0 = nothing here, the fixed text shows).
//   num   right-aligned decimal, leading zeros blank, clipped to the field's digits (a sequential
//         double dabble, 32 clocks)
//   str   one of a string set's strings, picked by the value, in its colour
//   bar   '#' up to (value >> shift) cells, the rest blank
//   us    num of a clock count shown in microseconds: clocks * 5243 >> 18 (clocks / 50, 50 MHz)
// A pass over all fields takes about 2,500 clocks.
module mk_text (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [31:0] vals [46],
    output logic        tw_we = 1'b0,   // (power-up value: the first clock comes before reset acts)
    output logic [11:0] tw_addr,
    output logic [8:0]  tw_data
);
`include "mk_tables.svh"
    localparam logic [5:0] C_HASH = 6'd42;     // '#'
    typedef enum logic [1:0] {S_FETCH, S_DD, S_EMIT} st_t;
    st_t         st;
    logic [5:0]  f;
    logic [36:0] fd;
    logic [31:0] v;
    logic [31:0] bin;
    logic [39:0] bcd;
    logic [5:0]  step;
    logic [6:0]  k;
    logic        started;
    wire  [4:0]  f_row = fd[36:32];
    wire  [6:0]  f_col = fd[31:25];
    wire  [6:0]  f_w   = fd[24:18];
    wire  [1:0]  f_kind = fd[17:16];
    wire  [2:0]  f_cls = fd[9:7];
    wire  [4:0]  f_ext = fd[6:2];

    function automatic logic [31:0] maxd(input logic [6:0] w);
        case (w)
            7'd1: return 32'd9;        7'd2: return 32'd99;        7'd3: return 32'd999;
            7'd4: return 32'd9999;     7'd5: return 32'd99999;     7'd6: return 32'd999999;
            7'd7: return 32'd9999999;  7'd8: return 32'd99999999;  7'd9: return 32'd999999999;
            default: return 32'hFFFFFFFF;
        endcase
    endfunction

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_FETCH; f <= '0; fd <= '0; v <= '0; bin <= '0; bcd <= '0; step <= '0; k <= '0; started <= 1'b0;
            tw_we <= 1'b0; tw_addr <= '0; tw_data <= '0;
        end else begin
            tw_we <= 1'b0;
            case (st)
                S_FETCH: begin
                    automatic logic [36:0] d = mk_field(f);
                    automatic logic [31:0] x = vals[d[15:10]];
                    if (d[17:16] == 2'd3) x = 32'((64'(x) * 64'd5243) >> 18);     // clocks -> microseconds
                    fd <= d; v <= x;
                    bin <= (x > maxd(d[24:18])) ? maxd(d[24:18]) : x;
                    bcd <= '0; step <= '0; k <= '0; started <= 1'b0;
                    st <= (d[17:16] == 2'd0 || d[17:16] == 2'd3) ? S_DD : S_EMIT;
                end
                S_DD: begin
                    automatic logic [39:0] b = bcd;
                    for (int i = 0; i < 10; i++) if (b[4 * i +: 4] >= 4'd5) b[4 * i +: 4] = b[4 * i +: 4] + 4'd3;
                    bcd <= {b[38:0], bin[31]};
                    bin <= bin << 1;
                    step <= step + 1'b1;
                    if (step == 6'd31) st <= S_EMIT;
                end
                default: begin           // S_EMIT: character k of the field
                    automatic logic [5:0] code = 6'd0;
                    automatic logic [2:0] cls  = f_cls;
                    automatic logic [6:0] j    = f_w - 7'd1 - k;            // num: the digit's place
                    automatic logic [3:0] dg   = bcd[4 * j[3:0] +: 4];
                    case (f_kind)
                        2'd0, 2'd3: begin
                            if (dg != 4'd0 || j == 7'd0 || started) begin
                                code = 6'd1 + 6'(dg);
                                started <= 1'b1;
                            end
                        end
                        2'd1: begin
                            code = mk_str(f_ext[2:0], v[3:0], 6'(k));
                            cls = mk_strcls(f_ext[2:0], v[3:0]);
                        end
                        2'd2: code = (32'(k) < (v >> f_ext)) ? C_HASH : 6'd0;
                        default: ;
                    endcase
                    tw_we <= 1'b1;
                    tw_addr <= 12'(f_row) * 12'd80 + 12'(f_col) + 12'(k);
                    tw_data <= {cls, code};
                    k <= k + 1'b1;
                    if (k == f_w - 7'd1) begin
                        st <= S_FETCH;
                        f <= (f == 6'(NFIELD - 1)) ? 6'd0 : f + 1'b1;
                    end
                end
            endcase
        end
    end
endmodule
