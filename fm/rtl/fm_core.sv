// The receive chain, band bytes to audio and RDS (fm_model.receive), no CPU:
//
//   bytes --> fm_mix --> HB1 /2 --> HB2 /2 --> CH /2 --> fm_demod --> fm_pll --+--> ST4 /4 --> ST2 /2 --> fm_aud --> L, R, mono (32 kHz)
//   2.048M    (tuner)    1.024M     512k      256k      (multiplex)           |    (s, d, blend riding along)
//                                                                              +--> R8 /8 --> R2 /2 --> fm_rds --> fm_rdsblk --> fm_rdsdec
//                                                                                   32k        16k      (bits)     (blocks,      (PS, RT, PI,
//                                                                                                                   groups)       PTY, CT)
// One sample is taken every SPC clocks at most (s_ready): every stage then has a fixed budget (HB1
// 2 SPC, HB2 4 SPC, CH 8 SPC, ... a 16 kHz RDS sample 128 SPC), so nothing in the chain ever waits.
// At 50 MHz and SPC = 20: 2.5 Msps, 1.22 x real time.
module fm_core #(
    parameter int SPC = 20
)(
    input  logic               clk,
    input  logic               rst_n,
    input  logic [15:0]        tune_inc,         // kHz x 32
    input  logic [1:0]         mode,             // 0 blend, 1 mono, 2 stereo
    input  logic [1:0]         deemph,
    input  logic [2:0]         maxb,
    input  logic               rds_clr,
    // samples
    input  logic               s_valid,
    output logic               s_ready,
    input  logic [7:0]         s_i,
    input  logic [7:0]         s_q,
    // audio at the stream's rate
    output logic               av,
    output logic signed [15:0] al,
    output logic signed [15:0] ar,
    output logic signed [15:0] amono,
    // the multiplex (the screen's second spectrum)
    output logic               mv,
    output logic signed [15:0] mpx,
    // RDS
    output logic               kv,
    output logic [2:0]         kt,
    output logic [1:0]         ks,
    output logic               gv,
    output logic [63:0]        gd,
    output logic [7:0]         gs,
    output logic               gcp,
    output logic               rds_sync,
    output logic [15:0]        n_sync,
    output logic [15:0]        n_loss,
    output logic               pi_v,
    output logic [15:0]        pi,
    output logic [4:0]         pty,
    output logic               tp,
    output logic               ta,
    output logic               ct_v,
    output logic [16:0]        ct_mjd,
    output logic [4:0]         ct_h,
    output logic [5:0]         ct_m,
    output logic signed [5:0]  ct_off,
    input  logic [2:0]         ps_a,
    output logic [7:0]         ps_c,
    input  logic [5:0]         rt_a,
    output logic [7:0]         rt_c,
    // signal quality
    output logic [23:0]        q_m1,
    output logic [41:0]        q_var,
    output logic [32:0]        q_pw,
    output logic signed [20:0] p_li4,
    output logic signed [11:0] p_snr,
    output logic               stereo,
    output logic [4:0]         blend,
    output logic               chip_v,
    output logic signed [20:0] chip_d,
    output logic [24:0]        rds_amp
);
    `include "fm_tables.svh"
    // ---- the pacer ------------------------------------------------------------------------------------
    localparam int GW = $clog2(SPC + 1);
    logic [GW-1:0] gap;
    assign s_ready = gap == '0;
    wire take = s_valid && s_ready;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)    gap <= '0;
        else if (take) gap <= GW'(SPC - 1);
        else if (gap != '0) gap <= gap - 1'b1;

    // ---- tuner ----------------------------------------------------------------------------------------
    logic               v_mx, v_h1, v_h2, v_ch, v_dm, v_pl, v_s4, v_s2, v_r8, v_r2;
    logic signed [17:0] mx_i, mx_q, h1_i, h1_q, h2_i, h2_q, ch_i, ch_q;
    fm_mix u_mix (.clk, .rst_n, .inc (tune_inc), .iv (take), .ui (s_i), .uq (s_q), .ov (v_mx), .yi (mx_i), .yq (mx_q));
    /* verilator lint_off PINCONNECTEMPTY */
    fm_fir #(.ID (0), .N (FM_NT_HB1), .D (2), .SH (17)) u_hb1 (.clk, .rst_n, .iv (v_mx), .x0 (mx_i), .x1 (mx_q), .sb_i (1'b0),
        .ov (v_h1), .y0 (h1_i), .y1 (h1_q), .sb_o (), .busy ());
    fm_fir #(.ID (1), .N (FM_NT_HB2), .D (2), .SH (17)) u_hb2 (.clk, .rst_n, .iv (v_h1), .x0 (h1_i), .x1 (h1_q), .sb_i (1'b0),
        .ov (v_h2), .y0 (h2_i), .y1 (h2_q), .sb_o (), .busy ());
    fm_fir #(.ID (2), .N (FM_NT_CH), .D (2), .SH (17)) u_ch (.clk, .rst_n, .iv (v_h2), .x0 (h2_i), .x1 (h2_q), .sb_i (1'b0),
        .ov (v_ch), .y0 (ch_i), .y1 (ch_q), .sb_o (), .busy ());
    /* verilator lint_on PINCONNECTEMPTY */

    // ---- demodulator, pilot ---------------------------------------------------------------------------
    logic [19:0] mag;
    fm_demod u_dm (.clk, .rst_n, .iv (v_ch), .xi (ch_i), .xq (ch_q), .ov (v_dm), .mpx, .mag, .m1 (q_m1),
                   .var_q (q_var), .pw (q_pw));
    assign mv = v_dm;
    logic signed [17:0] pl_s, pl_d, pl_ri, pl_rq;
    logic [4:0]         pl_b;
    logic               pl_st;
    fm_pll u_pll (.clk, .rst_n, .iv (v_dm), .m_i (mpx), .ov (v_pl), .s_o (pl_s), .d_o (pl_d), .ri_o (pl_ri), .rq_o (pl_rq),
                  .blend (pl_b), .stereo (pl_st), .li4 (p_li4), .snr (p_snr));
    assign stereo = pl_st;
    assign blend  = pl_b;

    // ---- stereo ---------------------------------------------------------------------------------------
    logic signed [17:0] s4_s, s4_d, s2_s, s2_d;
    logic [4:0]         s4_b, s2_b;
    /* verilator lint_off PINCONNECTEMPTY */
    fm_fir #(.ID (3), .N (FM_NT_ST4), .D (4), .SH (int'(FM_ST4_SH)), .SBW (5)) u_st4 (.clk, .rst_n, .iv (v_pl), .x0 (pl_s), .x1 (pl_d),
        .sb_i (pl_b), .ov (v_s4), .y0 (s4_s), .y1 (s4_d), .sb_o (s4_b), .busy ());
    fm_fir #(.ID (4), .N (FM_NT_ST2), .D (2), .SH (int'(FM_ST2_SH)), .SBW (5)) u_st2 (.clk, .rst_n, .iv (v_s4), .x0 (s4_s), .x1 (s4_d),
        .sb_i (s4_b), .ov (v_s2), .y0 (s2_s), .y1 (s2_d), .sb_o (s2_b), .busy ());
    /* verilator lint_on PINCONNECTEMPTY */
    fm_aud u_aud (.clk, .rst_n, .mode, .deemph, .iv (v_s2), .s_i (s2_s), .d_i (s2_d), .blend (s2_b),
                  .ov (av), .l_o (al), .r_o (ar), .mono_o (amono));

    // ---- RDS ------------------------------------------------------------------------------------------
    logic signed [17:0] r8_i, r8_q, r2_i, r2_q;
    logic               bv, bd;
    /* verilator lint_off PINCONNECTEMPTY */
    fm_fir #(.ID (5), .N (FM_NT_R8), .D (8), .SH (int'(FM_R8_SH))) u_r8 (.clk, .rst_n, .iv (v_pl), .x0 (pl_ri), .x1 (pl_rq),
        .sb_i (1'b0), .ov (v_r8), .y0 (r8_i), .y1 (r8_q), .sb_o (), .busy ());
    fm_fir #(.ID (6), .N (FM_NT_R2), .D (2), .SH (int'(FM_R2_SH))) u_r2 (.clk, .rst_n, .iv (v_r8), .x0 (r8_i), .x1 (r8_q),
        .sb_i (1'b0), .ov (v_r2), .y0 (r2_i), .y1 (r2_q), .sb_o (), .busy ());
    /* verilator lint_on PINCONNECTEMPTY */
    fm_rds u_rds (.clk, .rst_n, .iv (v_r2), .zi (r2_i), .zq (r2_q), .bv, .bd, .cv (chip_v), .cd (chip_d), .amp_o (rds_amp));
    fm_rdsblk u_blk (.clk, .rst_n, .maxb, .bv, .bd, .kv, .kt, .ks, .gv, .gd, .gs, .gcp, .sync (rds_sync), .n_sync, .n_loss);
    fm_rdsdec u_dec (.clk, .rst_n, .clr (rds_clr), .gv, .gd, .gs, .gcp, .pi_v, .pi, .pty, .tp, .ta, .ct_v, .ct_mjd, .ct_h,
                     .ct_m, .ct_off, .ps_a, .ps_c, .rt_a, .rt_c);
endmodule
