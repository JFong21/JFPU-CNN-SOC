// Live spectrogram core: the board's PDM microphone to a scrolling spectrogram on VGA.
//
//   M_DATA ── pdm_rx ── cic_decim ── fir_dc ──(one of 2 channels)── sp_engine ── VGA
//   3.125 MHz           195 kHz      48.8 kHz                        FFT, log, display
//
// The front end is the beamformer's (beamformer/rtl), built for 2 channels with
// +define+BF_NMIC_OVERRIDE=2: one data line carries two "mics", the one that drives it while
// the PDM clock is high (channel 0) and the one that drives it while it's low (channel 1).
// The board has one mic, and which half it uses depends on its L/R select pin (driven low by
// the board top). Digilent's manual says that with L/R select low the data is valid on the
// clock's rising edge, i.e. it was driven in the low half: channel 1. SW15 picks channel 0
// instead, in case that's the wrong way round (the other channel is then just noise).
//
// clk must be 100 MHz: pdm_rx divides it by 32 for the mic clock, sp_vga by 4 for the pixels.
module sp_core import bf_pkg::*; #(
    parameter     COEF_INIT = "fir_coef.hex",
    parameter     HANN_INIT = "sp_hann.hex",
    parameter     TW_INIT   = "sp_twiddle.hex",
    parameter     CMAP_INIT = "sp_cmap.hex",
    parameter int FPC_BASE  = sp_pkg::SP_FPC_BASE
)(
    input  logic        clk,
    input  logic        rst_n,
    output logic        pdm_clk,
    input  logic        pdm_dat,
    input  logic [15:0] sw,
    output logic [15:0] led,
    output logic [3:0]  vga_r,
    output logic [3:0]  vga_g,
    output logic [3:0]  vga_b,
    output logic        vga_hs,
    output logic        vga_vs
);
    if (BF_NMIC != 2) begin : g_nmic
        $error("sp_core needs the 2-channel front end: +define+BF_NMIC_OVERRIDE=2");
    end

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

    // the chosen channel's samples
    logic               s_v;
    logic signed [15:0] s_x;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s_v <= 1'b0; s_x <= '0;
        end else begin
            s_v <= dc_v && dc_ch == !sw[15];
            s_x <= dc_y;
        end
    end

    logic [7:0] overruns;
    sp_engine #(.HANN_INIT (HANN_INIT), .TW_INIT (TW_INIT), .CMAP_INIT (CMAP_INIT),
                .FPC_BASE (FPC_BASE)) u_eng (
        .clk, .rst_n, .s_v, .s_x, .sw (sw[10:0]), .led, .overruns,
        .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs);
endmodule
