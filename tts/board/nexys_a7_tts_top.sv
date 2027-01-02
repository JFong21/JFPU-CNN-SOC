// Nexys A7-100T top for the talking keyboard: text to speech in RTL, no CPU. A USB keyboard on the
// board's USB host port (PS/2 emulation) or a terminal on the USB-UART (115,200 8N1) types; the board
// speaks it on the audio jack and shows the text, its phonemes and the pitch and formant tracks on VGA.
// Everything runs on the 100 MHz board clock. Switches and LEDs: tt_core.sv.
module nexys_a7_tts_top (
    input  logic        CLK100MHZ,
    input  logic        CPU_RESETN,
    input  logic [15:0] SW,
    output logic [15:0] LED,
    input  logic        PS2_CLK,
    input  logic        PS2_DATA,
    input  logic        UART_TXD_IN,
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
    // reset: the button, sampled on the clock; released 4 clocks after it is let go. rst_sr starts at 0
    // as the FPGA's flip-flops do after configuration.
    logic [3:0] rst_sr = '0;
    always_ff @(posedge CLK100MHZ) begin
        if (!CPU_RESETN) rst_sr <= '0;
        else             rst_sr <= {rst_sr[2:0], 1'b1};
    end
    logic [15:0] sw1, sw2;
    always_ff @(posedge CLK100MHZ) begin
        sw1 <= SW;
        sw2 <= sw1;
    end
    logic aud;
    /* verilator lint_off PINCONNECTEMPTY */
    tt_core u_core (.clk (CLK100MHZ), .rst_n (rst_sr[3]), .ps2_clk (PS2_CLK), .ps2_dat (PS2_DATA),
                    .uart_rx (UART_TXD_IN), .sw (sw2), .led (LED), .aud, .vga_r (VGA_R), .vga_g (VGA_G),
                    .vga_b (VGA_B), .vga_hs (VGA_HS), .vga_vs (VGA_VS), .px_de (), .px_x (), .px_y (), .smp (),
                    .smp_v (), .tick (), .s48 (), .fdone (), .ph_new (), .abort ());
    /* verilator lint_on PINCONNECTEMPTY */
    assign AUD_PWM = aud ? 1'bz : 1'b0;
    assign AUD_SD  = 1'b1;
    assign {CA, CB, CC, CD, CE, CF, CG, DP} = 8'hFF;
    assign AN = 8'hFF;
endmodule
