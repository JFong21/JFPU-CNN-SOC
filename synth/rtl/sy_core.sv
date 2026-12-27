// Polyphonic synthesizer core: a USB keyboard (through the board's PS/2 emulation) in, the
// mono audio jack out, a live spectrogram of the sound on VGA.
//
//   PS2_CLK/DATA ─ sy_ps2 ─ bytes ─ sy_keys ─ events ─┐
//   SW[15:0] ────────────────────────────────────────┴ sy_engine (16 voices) ─ smp 48.8 kHz
//        smp ─ sy_out (interpolate x32, delta-sigma 1.56 MHz) ─ aud ─ AUD_PWM
//        smp ─ sp_engine (spectro/: 512-point FFT, scrolling picture) ─ VGA
//
// Switches (latched once per sample):
//   SW[2:0]   waveform: sine, triangle, saw, square, pulse 25%, FM e-piano, FM bell, FM metal
//   SW[4:3]   envelope: organ, pluck, pad, bell
//   SW[8:5]   filter cutoff: 0 = off (bypass), 1 = 7 kHz ... 15 = 80 Hz
//   SW[10:9]  resonance: none, some, more, a lot (q = 1.41, 1, 0.5, 0.25)
//   SW[11]    filter follows the envelope (opens up to +0.6 with the level: "wah")
//   SW[13:12] volume: normal, loud, soft, softer
//   SW[14]    spectrogram zoom: 0..11.4 kHz instead of 0..22.8 kHz
//   SW[15]    aliasing on: plain saw/square without PolyBLEP (to hear the difference)
// LED[15:0]: one per voice, lit while it sounds.
//
// clk must be 100 MHz (sample rate 100 MHz / 2048, VGA pixel enable 100 MHz / 4).
module sy_core import sy_pkg::*; #(
    parameter     NOTE_INIT = "sy_note.hex",
    parameter     SINE_INIT = "sy_sine.hex",
    parameter     SCAN_INIT = "sy_scan.hex",
    parameter     KOFS_INIT = "sy_kofs.hex",
    parameter     HANN_INIT = "sp_hann.hex",
    parameter     TW_INIT   = "sp_twiddle.hex",
    parameter     CMAP_INIT = "sp_cmap.hex",
    parameter int FPC_BASE  = sp_pkg::SP_FPC_BASE,
    parameter int SEG_REF   = 17,
    parameter bit SPEC      = 1          // 0: no spectrogram (VGA dark); estimate runs only
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        ps2_clk,
    input  logic        ps2_dat,
    input  logic [15:0] sw,
    output logic [15:0] led,
    output logic        aud,
    output logic [6:0]  seg,
    output logic        dp,
    output logic [7:0]  an,
    output logic [3:0]  vga_r,
    output logic [3:0]  vga_g,
    output logic [3:0]  vga_b,
    output logic        vga_hs,
    output logic        vga_vs
);
    // sample tick (one clock in 2048) and delta-sigma steps (every 64, half way between ticks)
    logic [10:0] cnt;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) cnt <= '0;
        else        cnt <= cnt + 11'd1;
    end
    wire tick   = cnt == 11'(SY_DIV - 1);
    wire ds_stb = cnt[5:0] == 6'd31;

    logic       b_v, b_err;
    logic [7:0] b_d;
    sy_ps2 u_ps2 (.clk, .rst_n, .ps2_clk, .ps2_dat, .byte_v (b_v), .byte_d (b_d), .err (b_err));

    logic       ev_v;
    logic [2:0] ev_t, octave;
    logic [5:0] ev_k;
    logic [6:0] ev_n;
    sy_keys #(.SCAN_INIT (SCAN_INIT), .KOFS_INIT (KOFS_INIT)) u_keys (
        .clk, .rst_n, .byte_v (b_v), .byte_d (b_d), .err (b_err), .ev_v, .ev_t, .ev_k, .ev_n, .octave);

    logic signed [15:0] smp, x_dbg;
    logic               smp_v, clip, ev_take;
    logic [SY_NV-1:0]   active;
    logic [7:0]         ev_lost, overruns;
    sy_engine #(.NOTE_INIT (NOTE_INIT), .SINE_INIT (SINE_INIT)) u_eng (
        .clk, .rst_n, .tick, .sw, .ev_v, .ev_t, .ev_k, .ev_n, .smp, .smp_v, .clip, .active,
        .ev_take, .ev_lost, .overruns);

    sy_out u_out (.clk, .rst_n, .tick, .ds_stb, .smp, .aud, .x_dbg);

    logic [4:0] nvoices;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) nvoices <= '0;
        else        nvoices <= 5'($countones(active));
    end
    assign led = active;
    sy_seg #(.REF (SEG_REF)) u_seg (
        .clk, .rst_n, .note_v (ev_v && ev_t == EV_ON), .note (ev_n), .octave, .nvoices, .clip,
        .seg, .dp, .an);

    // spectrogram: floor 64 + 8*16 = 192 shown black, gain 1 (48 dB over the colour map),
    // fastest scroll, zoom on SW14
    if (SPEC) begin : g_spec
        logic [15:0] sp_led;
        logic [7:0]  sp_over;
        sp_engine #(.HANN_INIT (HANN_INIT), .TW_INIT (TW_INIT), .CMAP_INIT (CMAP_INIT),
                    .FPC_BASE (FPC_BASE)) u_spec (
            .clk, .rst_n, .s_v (smp_v), .s_x (smp), .sw ({sw[14], 1'b0, 2'b00, 2'b01, 5'd16}),
            .led (sp_led), .overruns (sp_over), .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs);
    end else begin : g_nospec
        assign {vga_r, vga_g, vga_b} = '0;
        assign vga_hs = 1'b1;
        assign vga_vs = 1'b1;
    end
endmodule
