// Nexys A7-100T top for the noise-removing microphone: the board's PDM mic in, the mono audio
// jack out (plug in headphones or a powered speaker; keep the speaker away from the mic).
//
// No MMCM: everything runs on the 100 MHz board clock. Pins: constraints/nexys_a7_dn.xdc.
// AUD_PWM is open drain on this board: drive 0 or let the pull-up raise it (Digilent reference
// manual, "Mono Audio Output"); AUD_SD high enables the amplifier. The 7-segment display shows
// nothing (dark).
module nexys_a7_dn_top #(
    parameter COEF_INIT = "fir_coef.hex",
    parameter WIN_INIT  = "dn_win.hex",
    parameter TW_INIT   = "dn_tw.hex",
    parameter W_INIT    = "dn_w.hex",
    parameter B_INIT    = "dn_b.hex",
    parameter ACT_INIT  = "dn_act.hex"
)(
    input  logic        CLK100MHZ,
    input  logic        CPU_RESETN,
    input  logic [15:0] SW,
    output logic [15:0] LED,
    output logic [7:0]  AN,
    output logic        M_CLK,
    input  logic        M_DATA,
    output logic        M_LRSEL,
    output tri          AUD_PWM,
    output logic        AUD_SD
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
    dn_core #(.COEF_INIT (COEF_INIT), .WIN_INIT (WIN_INIT), .TW_INIT (TW_INIT), .W_INIT (W_INIT),
              .B_INIT (B_INIT), .ACT_INIT (ACT_INIT)) u_core (
        .clk (CLK100MHZ), .rst_n (rst_sr[3]), .pdm_clk (M_CLK), .pdm_dat (M_DATA), .sw (sw2),
        .aud, .led (LED), .overruns (), .tick (), .play ());

    assign AUD_PWM = aud ? 1'bz : 1'b0;
    assign AUD_SD  = 1'b1;
    assign M_LRSEL = 1'b0;
    assign AN      = 8'hFF;
endmodule
