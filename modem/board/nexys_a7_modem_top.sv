// Nexys A7-100T top for the acoustic modem: the board's PDM mic in, the mono audio jack out,
// the USB-UART to the PC.
//
// No MMCM: everything runs on the 100 MHz board clock. Pins: constraints/nexys_a7_modem.xdc.
// The audio output (AUD_PWM) is open drain on this board: drive 0 or let the pull-up raise it
// (Digilent reference manual, "Mono Audio Output"); AUD_SD high enables the amplifier. The
// 7-segment display is kept dark.
module nexys_a7_modem_top #(
    parameter COEF_INIT = "fir_coef.hex",
    parameter TW_INIT   = "sp_twiddle.hex",
    parameter COMB_INIT = "am_comb.hex",
    parameter VDL_INIT  = "am_vdl.hex",
    parameter COS_INIT  = "am_cos.hex",
    parameter PRE_INIT  = "am_pre.hex",
    parameter REF_INIT  = "am_ref.hex",
    parameter ILV_INIT  = "am_ilv.hex",
    parameter int UART_DIV = am_pkg::AM_UART_DIV,
    parameter int DEB_LOG2 = 20
)(
    input  logic        CLK100MHZ,
    input  logic        CPU_RESETN,
    input  logic [15:0] SW,
    input  logic        BTNC,
    output logic [15:0] LED,
    output logic [7:0]  AN,
    output logic        M_CLK,
    input  logic        M_DATA,
    output logic        M_LRSEL,
    output tri          AUD_PWM,
    output logic        AUD_SD,
    input  logic        UART_TXD_IN,      // from the PC
    output logic        UART_RXD_OUT      // to the PC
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

    logic aud;
    am_core #(.COEF_INIT (COEF_INIT), .TW_INIT (TW_INIT), .COMB_INIT (COMB_INIT), .VDL_INIT (VDL_INIT),
              .COS_INIT (COS_INIT), .PRE_INIT (PRE_INIT), .REF_INIT (REF_INIT),
              .ILV_INIT (ILV_INIT), .UART_DIV (UART_DIV), .DEB_LOG2 (DEB_LOG2)) u_core (
        .clk (CLK100MHZ), .rst_n (rst_sr[3]), .pdm_clk (M_CLK), .pdm_dat (M_DATA), .sw (sw2),
        .btn (BTNC), .uart_rx (UART_TXD_IN), .uart_tx (UART_RXD_OUT), .aud, .led (LED));

    assign AUD_PWM = aud ? 1'bz : 1'b0;
    assign AUD_SD  = 1'b1;
    assign M_LRSEL = 1'b0;
    assign AN      = 8'hFF;
endmodule
