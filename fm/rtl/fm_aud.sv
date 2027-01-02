// Stereo matrix and de-emphasis at 32 kHz (fm_model.audio):
//   b  = mono 1: 0, mono 2: 16, else the blend that came with the sample
//   dd = (d b) >>> 4;  L = s + dd;  R = s - dd
//   y  = (b0 x + b1 x1 - a1 y1 + 32768) >>> 16       (50 or 75 us; deemph 0: y = x)
//   out = sat16((7 y + 8) >>> 4);   mono = (outL + outR) >>> 1
module fm_aud (
    input  logic               clk,
    input  logic               rst_n,
    input  logic [1:0]         mode,     // 0 blend, 1 mono, 2 stereo
    input  logic [1:0]         deemph,   // 0 off, 1 50 us, 2 75 us
    input  logic               iv,
    input  logic signed [17:0] s_i,
    input  logic signed [17:0] d_i,
    input  logic [4:0]         blend,
    output logic               ov,
    output logic signed [15:0] l_o,
    output logic signed [15:0] r_o,
    output logic signed [15:0] mono_o
);
`include "fm_tables.svh"
    logic [2:0]         st;
    logic signed [21:0] xl, xr, xl1, xr1, yl1, yr1;
    logic signed [22:0] dd;
    logic signed [17:0] b0, b1, a1;
    logic signed [42:0] al, ar;
    logic signed [27:0] yl_q, yr_q;               // the filter outputs, before the output scaling
    always_comb begin
        case (deemph)
            2'd2:    begin b0 = 18'(FM_DEEMPH75_B0); b1 = 18'(FM_DEEMPH75_B1); a1 = 18'(FM_DEEMPH75_A1); end
            default: begin b0 = 18'(FM_DEEMPH50_B0); b1 = 18'(FM_DEEMPH50_B1); a1 = 18'(FM_DEEMPH50_A1); end
        endcase
    end
    function automatic logic signed [15:0] sat16(input logic signed [42:0] v);
        if (v > 43'sd32767)  return 16'sd32767;
        if (v < -43'sd32768) return -16'sd32768;
        return 16'(v);
    endfunction
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= '0; xl <= '0; xr <= '0; xl1 <= '0; xr1 <= '0; yl1 <= '0; yr1 <= '0; dd <= '0; al <= '0; ar <= '0; yl_q <= '0; yr_q <= '0;
            ov <= 1'b0; l_o <= '0; r_o <= '0; mono_o <= '0;
        end else begin
            ov <= 1'b0;
            case (st)
                3'd0: if (iv) begin
                    automatic logic [4:0] b = (mode == 2'd1) ? 5'd0 : (mode == 2'd2) ? 5'd16 : blend;
                    dd <= (23'(d_i) * $signed({18'd0, b})) >>> 4;
                    xl <= 22'(s_i);          // (s kept for the next clock)
                    st <= 3'd1;
                end
                3'd1: begin
                    xr <= xl - 22'(dd);
                    xl <= xl + 22'(dd);
                    st <= 3'd2;
                end
                3'd2: begin
                    al <= 43'(b0) * 43'(xl) + 43'(b1) * 43'(xl1) - 43'(a1) * 43'(yl1) + 43'sd32768;
                    ar <= 43'(b0) * 43'(xr) + 43'(b1) * 43'(xr1) - 43'(a1) * 43'(yr1) + 43'sd32768;
                    st <= 3'd3;
                end
                3'd3: begin
                    automatic logic signed [42:0] yl = (deemph == 2'd0) ? 43'(xl) : al >>> 16;
                    automatic logic signed [42:0] yr = (deemph == 2'd0) ? 43'(xr) : ar >>> 16;
                    xl1 <= xl; xr1 <= xr; yl1 <= 22'(yl); yr1 <= 22'(yr);
                    yl_q <= 28'(yl); yr_q <= 28'(yr);
                    st <= 3'd4;
                end
                3'd4: begin                              // x 7/16, rounded: 7y = 8y - y (no multiplier)
                    automatic logic signed [15:0] ol  = sat16((43'(yl_q) * 43'sd8 - 43'(yl_q) + 43'sd8) >>> 4);
                    automatic logic signed [15:0] orr = sat16((43'(yr_q) * 43'sd8 - 43'(yr_q) + 43'sd8) >>> 4);
                    l_o <= ol; r_o <= orr;
                    mono_o <= 16'((17'(ol) + 17'(orr)) >>> 1);
                    ov <= 1'b1;
                    st <= 3'd0;
                end
                default: st <= 3'd0;
            endcase
        end
    end
endmodule
