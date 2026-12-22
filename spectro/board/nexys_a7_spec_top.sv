// Nexys A7-100T top for the live spectrogram: the board's PDM microphone in, VGA out.
//
// No MMCM: everything runs on the 100 MHz board clock (pdm_rx makes the 3.125 MHz mic clock,
// sp_vga the 25 MHz pixel enable). Pins: constraints/nexys_a7_spec.xdc. The 7-segment display
// is kept dark.
module nexys_a7_spec_top #(
    parameter     COEF_INIT = "fir_coef.hex",
    parameter     HANN_INIT = "sp_hann.hex",
    parameter     TW_INIT   = "sp_twiddle.hex",
    parameter     CMAP_INIT = "sp_cmap.hex",
    parameter int FPC_BASE  = sp_pkg::SP_FPC_BASE
)(
    input  logic        CLK100MHZ,
    input  logic        CPU_RESETN,
    input  logic [15:0] SW,
    output logic [15:0] LED,
    output logic [7:0]  AN,
    output logic        M_CLK,
    input  logic        M_DATA,
    output logic        M_LRSEL,
    output logic [3:0]  VGA_R,
    output logic [3:0]  VGA_G,
    output logic [3:0]  VGA_B,
    output logic        VGA_HS,
    output logic        VGA_VS
);
    // reset: asserted at once by the button, released on the clock
    logic [3:0] rst_sr;
    always_ff @(posedge CLK100MHZ or negedge CPU_RESETN) begin
        if (!CPU_RESETN) rst_sr <= '0;
        else             rst_sr <= {rst_sr[2:0], 1'b1};
    end

    // switches into the clock domain (they are latched per frame anyway; this keeps the
    // channel select from glitching mid-sample)
    logic [15:0] sw1, sw2;
    always_ff @(posedge CLK100MHZ) begin
        sw1 <= SW;
        sw2 <= sw1;
    end

    sp_core #(.COEF_INIT (COEF_INIT), .HANN_INIT (HANN_INIT), .TW_INIT (TW_INIT),
              .CMAP_INIT (CMAP_INIT), .FPC_BASE (FPC_BASE)) u_core (
        .clk (CLK100MHZ), .rst_n (rst_sr[3]), .pdm_clk (M_CLK), .pdm_dat (M_DATA), .sw (sw2),
        .led (LED), .vga_r (VGA_R), .vga_g (VGA_G), .vga_b (VGA_B), .vga_hs (VGA_HS),
        .vga_vs (VGA_VS));
    assign M_LRSEL = 1'b0;
    assign AN      = 8'hFF;
endmodule
