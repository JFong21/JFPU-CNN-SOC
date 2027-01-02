// The coefficient engine: one frame of parameters -> the sample engine's coefficient bank (written into
// the bank not in use) and the glottal phase increment. Bit exact with tts_model.coefs().
//
// For each resonator (frequency f, bandwidth b, both clamped):
//   n  = f * KF >> 16                 the pole angle, 2048 = pi
//   cs = cos(pi n / 2048), sn = sin    from a quarter-wave table (1025 x 18 bits, Q17)
//   r, r2 = exp(-pi b / FS), its square   (1024-entry tables, Q17)
//   B = round(r cs >> 18), C = -round(r2 >> 2), A = 32768 - B - C (cascade: unity gain at 0 Hz)
//   Ap = round((2^17 - r) sn >> 18)    (parallel: about unity gain at the peak)
// then the nasal zero from its table (by fz / 16), the nine gains from the dB table, the constant 1.0,
// and inc = f0 * KP >> KP_SH. One 25 x 18 multiplier; ~130 clocks a frame.
module tt_coef import tt_pkg::*; #(
    parameter COS_INIT = "tt_cos.hex",
    parameter RT_INIT  = "tt_rtab.hex",
    parameter R2_INIT  = "tt_r2tab.hex",
    parameter NZ_INIT  = "tt_nz.hex"
)(
    input  logic               clk,
    input  logic               rst_n,
    input  logic               start,
    input  tt_frame_t          fr,
    output logic               kw_en,
    output logic [5:0]         kw_a,
    output logic signed [17:0] kw_d,
    output logic [23:0]        inc,
    output logic               done          // a clock, after the last write
);
    `include "tt_cfg.svh"

    logic [17:0] cos_t [1025];
    logic [17:0] rt_t  [1024];
    logic [17:0] r2_t  [1024];
    logic [53:0] nz_t  [128];
    initial begin
        $readmemh(COS_INIT, cos_t);
        $readmemh(RT_INIT, rt_t);
        $readmemh(R2_INIT, r2_t);
        $readmemh(NZ_INIT, nz_t);
    end
    logic [10:0] cos_a;
    logic [9:0]  rt_a;
    logic [6:0]  nz_a;
    logic [17:0] cos_q, rt_q, r2_q;
    logic [53:0] nz_q;
    always_ff @(posedge clk) begin
        cos_q <= cos_t[cos_a];
        rt_q  <= rt_t[rt_a];
        r2_q  <= r2_t[rt_a];
        nz_q  <= nz_t[nz_a];
    end

    tt_frame_t f;                         // latched at start
    logic [3:0]  j;                        // resonator 0..10
    logic [3:0]  stp;
    logic [4:0]  gi;
    typedef enum logic [2:0] {C_IDLE, C_RES, C_NZ, C_GAIN, C_INC} cst_t;
    cst_t st;

    // resonator j: frequency, bandwidth, parallel?, bank index
    logic [12:0] rf_f;
    logic [9:0]  rf_b;
    always_comb begin
        case (j)
            4'd0:    begin rf_f = 13'(f.f1); rf_b = f.b1; end
            4'd1:    begin rf_f = 13'(f.f2); rf_b = f.b2; end
            4'd2:    begin rf_f = 13'(f.f3); rf_b = f.b3; end
            4'd3:    begin rf_f = 13'(TT_F4); rf_b = 10'(TT_B4); end
            4'd4:    begin rf_f = 13'(TT_F5); rf_b = 10'(TT_B5); end
            4'd5:    begin rf_f = 13'(TT_FNP); rf_b = 10'(TT_BNP); end
            4'd6:    begin rf_f = 13'(f.f2); rf_b = f.b2; end
            4'd7:    begin rf_f = 13'(f.f3); rf_b = f.b3; end
            4'd8:    begin rf_f = 13'(TT_F4); rf_b = 10'(TT_B4); end
            4'd9:    begin rf_f = 13'(TT_F5); rf_b = 10'(TT_B5); end
            default: begin rf_f = 13'(TT_F6); rf_b = 10'(TT_B6); end
        endcase
    end
    wire        par   = j >= 4'd6;
    wire [5:0]  kbase = (j <= 4'd5) ? 6'(3 * j) : 6'(3 * j + 3);      // P2.. after NZ (18..20)
    wire [12:0] fcl   = (rf_f < 13'(TT_FMIN)) ? 13'(TT_FMIN) : (rf_f > 13'(TT_FMAX)) ? 13'(TT_FMAX) : rf_f;
    wire [9:0]  bcl   = (rf_b < 10'(TT_BMIN)) ? 10'(TT_BMIN) : rf_b;

    // the multiplier, 25 x 18 so it is one DSP48 (19 x 19 took two in a row): the 25-bit side takes
    // the operands that can reach 2^17 (cos and sin, Q17, up to 1.0) and the constants; the 18-bit side
    // the ones that stay below 2^17 (f, f0, r = exp(-pi b / FS) < 1 for b >= TT_BMIN, 2^17 - r)
    logic signed [24:0] ma;
    logic signed [17:0] mb;
    logic signed [37:0] mp;
    logic [10:0]        n;
    logic               neg;
    logic signed [18:0] cs, sn;
    logic [17:0]        r, r2;
    logic signed [17:0] B, C, Ap;

    // gains: index gi 0..8 -> parameter, sign; 9 -> the constant 1.0
    logic [5:0] g_db;
    always_comb begin
        case (gi)
            5'd0: g_db = f.av;
            5'd1: g_db = f.ah;
            5'd2: g_db = f.af;
            5'd3: g_db = f.a2;
            5'd4: g_db = f.a3;
            5'd5: g_db = f.a4;
            5'd6: g_db = f.a5;
            5'd7: g_db = f.a6;
            default: g_db = f.ab;
        endcase
    end
    wire signed [17:0] g_v = 18'($signed({2'b00, TT_DB[g_db]}));
    wire               g_neg = (gi == 5'd4) || (gi == 5'd6);        // G3, G5

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= C_IDLE; f <= '0; j <= '0; stp <= '0; gi <= '0; kw_en <= 1'b0; kw_a <= '0; kw_d <= '0;
            inc <= '0; done <= 1'b0; ma <= '0; mb <= '0; mp <= '0; n <= '0; neg <= 1'b0; cs <= '0;
            sn <= '0; r <= '0; r2 <= '0; B <= '0; C <= '0; Ap <= '0; cos_a <= '0; rt_a <= '0; nz_a <= '0;
        end else begin
            kw_en <= 1'b0;
            done  <= 1'b0;
            mp    <= 38'(ma * mb);
            case (st)
                C_IDLE: if (start) begin
                    f   <= fr;
                    j   <= '0;
                    stp <= '0;
                    st  <= C_RES;
                end
                C_RES: begin
                    stp <= stp + 4'd1;
                    case (stp)
                        4'd0: begin ma <= 25'(TT_KF); mb <= 18'(fcl); end
                        4'd1: ;                                          // mp = f * KF next clock
                        4'd2: n <= 11'(mp >>> 16);
                        4'd3: begin
                            cos_a <= (n <= 11'd1024) ? n : 11'(12'd2048 - 12'(n));
                            neg   <= n > 11'd1024;
                            rt_a  <= bcl;
                        end
                        4'd4: cos_a <= (n <= 11'd1024) ? 11'(11'd1024 - n) : 11'(n - 11'd1024);
                        4'd5: begin
                            cs <= neg ? -$signed({1'b0, cos_q}) : $signed({1'b0, cos_q});
                            r  <= rt_q;
                            r2 <= r2_q;
                        end
                        4'd6: begin
                            sn <= $signed({1'b0, cos_q});
                            ma <= 25'(cs);
                            mb <= $signed({1'b0, r[16:0]});
                        end
                        4'd7: begin
                            ma <= 25'(sn);
                            mb <= $signed({1'b0, 17'(18'd131072 - r)});
                        end
                        4'd8: begin
                            B <= 18'((mp + 38'sd131072) >>> 18);
                            C <= -18'(($signed({20'd0, r2}) + 38'sd2) >>> 2);
                        end
                        4'd9: begin
                            Ap    <= 18'((mp + 38'sd131072) >>> 18);
                        end
                        4'd10: begin
                            kw_en <= 1'b1;
                            kw_a  <= kbase;
                            kw_d  <= par ? Ap : 18'(18'sd32768 - B - C);
                        end
                        4'd11: begin
                            kw_en <= 1'b1;
                            kw_a  <= kbase + 6'd1;
                            kw_d  <= B;
                        end
                        default: begin
                            kw_en <= 1'b1;
                            kw_a  <= kbase + 6'd2;
                            kw_d  <= C;
                            stp   <= '0;
                            if (j == 4'd10) begin
                                st   <= C_NZ;
                                nz_a <= f.fz[11:4] > 8'd127 ? 7'd127 : 7'(f.fz[11:4]);
                            end else j <= j + 4'd1;
                        end
                    endcase
                end
                C_NZ: begin
                    stp <= stp + 4'd1;
                    if (stp >= 4'd2) begin
                        kw_en <= 1'b1;
                        kw_a  <= 6'(TT_K_NZ) + 6'(stp - 4'd2);
                        kw_d  <= (stp == 4'd2) ? nz_q[53:36] : (stp == 4'd3) ? nz_q[35:18] : nz_q[17:0];
                        if (stp == 4'd4) begin
                            st <= C_GAIN;
                            gi <= '0;
                        end
                    end
                end
                C_GAIN: begin
                    kw_en <= 1'b1;
                    kw_a  <= 6'(TT_K_GAV) + 6'(gi);
                    kw_d  <= (gi == 5'd9) ? 18'sd32768 : g_neg ? -g_v : g_v;
                    gi    <= gi + 5'd1;
                    if (gi == 5'd9) begin
                        st  <= C_INC;
                        stp <= '0;
                        ma  <= 25'(TT_KP);
                        mb  <= 18'(f.f0);
                    end
                end
                default: begin                // C_INC
                    stp <= stp + 4'd1;
                    if (stp == 4'd2) begin
                        inc  <= 24'(mp >>> TT_KP_SH);
                        done <= 1'b1;
                        st   <= C_IDLE;
                    end
                end
            endcase
        end
    end
endmodule
