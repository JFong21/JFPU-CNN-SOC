// Nexys A7-100T top for the polyphonic synthesizer: a USB keyboard on the board's USB host port
// in, the mono audio jack out, a spectrogram of the sound on VGA, voices on the LEDs, the last
// note on the 7-segment display. Switch map: rtl/sy_core.sv.
//
// No MMCM: everything runs on the 100 MHz board clock. Pins: constraints/nexys_a7_synth.xdc.
// USB keyboard: the board's PIC24 USB host turns it into a PS/2 keyboard on PS2_CLK (F4) and
// PS2_DATA (B2), open drain: the XDC turns on the FPGA's pull-ups there (Digilent reference
// manual, "USB HID Host"). The FPGA only listens.
// Audio: AUD_PWM is open drain on this board (drive 0 or let the pull-up raise it, "Mono Audio
// Output"); AUD_SD high enables the amplifier.
module nexys_a7_synth_top #(
    parameter     NOTE_INIT = "sy_note.hex",
    parameter     SINE_INIT = "sy_sine.hex",
    parameter     SCAN_INIT = "sy_scan.hex",
    parameter     KOFS_INIT = "sy_kofs.hex",
    parameter     HANN_INIT = "sp_hann.hex",
    parameter     TW_INIT   = "sp_twiddle.hex",
    parameter     CMAP_INIT = "sp_cmap.hex",
    parameter int FPC_BASE  = sp_pkg::SP_FPC_BASE,
    parameter int SEG_REF   = 17,
    parameter bit SPEC      = 1
)(
    input  logic        CLK100MHZ,
    input  logic        CPU_RESETN,
    input  logic [15:0] SW,
    output logic [15:0] LED,
    input  logic        PS2_CLK,
    input  logic        PS2_DATA,
    output tri          AUD_PWM,
    output logic        AUD_SD,
    output logic        CA, CB, CC, CD, CE, CF, CG, DP,
    output logic [7:0]  AN,
    output logic [3:0]  VGA_R,
    output logic [3:0]  VGA_G,
    output logic [3:0]  VGA_B,
    output logic        VGA_HS,
    output logic        VGA_VS
);
    logic [3:0] rst_sr;
    always_ff @(posedge CLK100MHZ or negedge CPU_RESETN) begin
        if (!CPU_RESETN) rst_sr <= '0;
        else             rst_sr <= {rst_sr[2:0], 1'b1};
    end

    logic [15:0] sw1, sw2;
    always_ff @(posedge CLK100MHZ) begin
        sw1 <= SW;
        sw2 <= sw1;
    end

    logic       aud;
    logic [6:0] seg;
    sy_core #(.NOTE_INIT (NOTE_INIT), .SINE_INIT (SINE_INIT), .SCAN_INIT (SCAN_INIT),
              .KOFS_INIT (KOFS_INIT), .HANN_INIT (HANN_INIT), .TW_INIT (TW_INIT),
              .CMAP_INIT (CMAP_INIT), .FPC_BASE (FPC_BASE), .SEG_REF (SEG_REF), .SPEC (SPEC)) u_core (
        .clk (CLK100MHZ), .rst_n (rst_sr[3]), .ps2_clk (PS2_CLK), .ps2_dat (PS2_DATA),
        .sw (sw2), .led (LED), .aud, .seg, .dp (DP), .an (AN), .vga_r (VGA_R), .vga_g (VGA_G),
        .vga_b (VGA_B), .vga_hs (VGA_HS), .vga_vs (VGA_VS));

    assign {CG, CF, CE, CD, CC, CB, CA} = seg;
    assign AUD_PWM = aud ? 1'bz : 1'b0;
    assign AUD_SD  = 1'b1;
endmodule
