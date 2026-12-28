// Noise-removing microphone, whole board function:
//
//   M_DATA -- pdm_rx -- cic_decim -- fir_dc --(one of 2 channels)-- x2**SW[5:4] --+-- dn_engine
//      --(576 samples later)-- x2**SW[1:0] -- sy_out (synth/: interpolate x32, delta-sigma) -- aud
//
// The PDM front end is the beamformer's (beamformer/rtl), built for 2 channels like the
// spectrogram and the modem (+define+BF_NMIC_OVERRIDE=2). The board's mic answers in one half of
// the PDM clock: channel 1 by default, SW15 picks channel 0.
//
// Switches: SW15 mic channel, SW14 bypass (same delay and 8 kHz band, no noise removal: flip it
// to hear the difference), SW13..12 how far the noise may be turned down (none / -20 / -12 /
// -6 dB floor), SW5..4 mic gain x1..x8, SW1..0 volume x1..x8 (both saturate).
// LEDs: 7..0 input level, 15..8 output level (2 bits of sample size per LED, per hop's peak).
module dn_core import dn_pkg::*; #(
    parameter COEF_INIT = "fir_coef.hex",
    parameter WIN_INIT  = "dn_win.hex",
    parameter TW_INIT   = "dn_tw.hex",
    parameter W_INIT    = "dn_w.hex",
    parameter B_INIT    = "dn_b.hex",
    parameter ACT_INIT  = "dn_act.hex"
)(
    input  logic        clk,                   // 100 MHz
    input  logic        rst_n,
    output logic        pdm_clk,
    input  logic        pdm_dat,
    input  logic [15:0] sw,
    output logic        aud,                   // 1: release the pin, 0: pull it low
    output logic [15:0] led,
    output logic [7:0]  overruns,
    output logic        tick,                  // (testbench) a played sample went to sy_out
    output logic signed [15:0] play            // (testbench) that sample
);
    import bf_pkg::*;
    initial begin
        if (BF_NMIC != 2) $error("dn_core needs the 2-channel front end: +define+BF_NMIC_OVERRIDE=2");
    end

    // ---- mic front end ----------------------------------------------------------------------------
    logic                         pdm_stb, cic_stb, dc_v;
    logic [BF_NMIC-1:0]           pdm_bits;
    logic signed [BF_CIC_W-1:0]   cic_out [BF_NMIC];
    logic [$clog2(BF_NMIC)-1:0]   dc_ch;
    logic signed [15:0]           dc_y;
    pdm_rx u_pdm (.clk, .rst_n, .pdm_clk, .pdm_dat, .stb (pdm_stb), .bits (pdm_bits));
    cic_decim u_cic (.clk, .rst_n, .in_stb (pdm_stb), .in_bits (pdm_bits),
                     .out_stb (cic_stb), .out (cic_out));
    fir_dc #(.COEF_INIT (COEF_INIT)) u_fir (
        .clk, .rst_n, .in_stb (cic_stb), .in (cic_out),
        .out_v (dc_v), .out_ch (dc_ch), .out_y (dc_y));

    function automatic logic signed [15:0] shl_sat(input logic signed [15:0] x, input logic [1:0] s);
        logic signed [18:0] y;
        y = 19'(x) <<< s;
        return y > 19'sd32767 ? 16'sd32767 : y < -19'sd32768 ? -16'sd32768 : 16'(y);
    endfunction

    logic               s_v;
    logic signed [15:0] s_x;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s_v <= 1'b0; s_x <= '0;
        end else begin
            s_v <= dc_v && dc_ch == !sw[15];
            s_x <= shl_sat(dc_y, sw[5:4]);
        end
    end

    // ---- engine ---------------------------------------------------------------------------------------
    logic               o_v;
    logic signed [15:0] o_x;
    dn_engine #(.WIN_INIT (WIN_INIT), .TW_INIT (TW_INIT), .W_INIT (W_INIT), .B_INIT (B_INIT),
                .ACT_INIT (ACT_INIT)) u_eng (
        .clk, .rst_n, .s_v, .s_x, .sw ({sw[14], sw[13:12]}), .o_v, .o_x, .overruns, .busy ());

    // ---- audio out: tick with each played sample, delta-sigma steps every 64 clocks between -------
    logic [5:0] dcnt;
    logic       ds_stb;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tick <= 1'b0; play <= '0; dcnt <= '0;
        end else begin
            tick <= o_v;
            if (o_v) play <= shl_sat(o_x, sw[1:0]);
            dcnt <= tick ? 6'd0 : dcnt + 1'b1;
        end
    end
    assign ds_stb = dcnt == 6'd31;
    logic signed [15:0] x_dbg_unused;
    sy_out u_out (.clk, .rst_n, .tick, .ds_stb, .smp (play), .aud, .x_dbg (x_dbg_unused));

    // ---- level meters ---------------------------------------------------------------------------------
    // (magnitudes registered at s_v, compared a clock later: shorter paths)
    logic [15:0] pk_in, pk_out, m_in, m_out;
    logic [7:0]  hc;
    logic        m_v;
    function automatic logic [15:0] mag(input logic signed [15:0] x);
        return x[15] ? 16'(-x) : 16'(x);
    endfunction
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            m_v <= 1'b0; m_in <= '0; m_out <= '0;
        end else begin
            m_v <= s_v;
            if (s_v) begin
                m_in  <= mag(s_x);
                m_out <= mag(play);
            end
        end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pk_in <= '0; pk_out <= '0; hc <= '0; led <= '0;
        end else if (m_v) begin
            logic [15:0] a, b;
            a = m_in > pk_in ? m_in : pk_in;
            b = m_out > pk_out ? m_out : pk_out;
            hc <= hc + 1'b1;
            if (&hc) begin
                for (int k = 0; k < 8; k++) begin
                    led[k]     <= a > 16'((1 << (2 * k + 1)) - 1);
                    led[8 + k] <= b > 16'((1 << (2 * k + 1)) - 1);
                end
                pk_in <= '0; pk_out <= '0;
            end else begin
                pk_in <= a; pk_out <= b;
            end
        end
    end
endmodule
