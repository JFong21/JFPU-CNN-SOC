// dv/tests/test_board.py's toplevel for board/nexys_a7_top.sv, with the Xilinx primitives
// stubbed (xilinx_stubs.sv; mmcm_unlock makes the MMCM lose lock when CLK_MHZ != 100).
module board_tb #(
    parameter int CLK_MHZ = 100,
    parameter     FW_HEX  = ""
)(
    input  logic        CLK100MHZ,
    input  logic        CPU_RESETN,
    input  logic        mmcm_unlock,
    input  logic [15:0] SW,
    input  logic        BTNC, BTNU, BTNL, BTNR, BTND,
    output logic [15:0] LED,
    output logic        CA, CB, CC, CD, CE, CF, CG, DP,
    output logic [7:0]  AN,
    input  logic        UART_TXD_IN,
    output logic        UART_RXD_OUT
);
    nexys_a7_top #(.FW_HEX(FW_HEX), .CLK_MHZ(CLK_MHZ)) u_top (
        .CLK100MHZ, .CPU_RESETN, .SW, .BTNC, .BTNU, .BTNL, .BTNR, .BTND, .LED,
        .CA, .CB, .CC, .CD, .CE, .CF, .CG, .DP, .AN, .UART_TXD_IN, .UART_RXD_OUT
    );
endmodule

// The same for board/nexys_a7_det_top.sv, plus the MDIO pad: a pull-up and a PHY the test
// drives through phy_oe / phy_o; mdio_pad is what the wire carries.
module board_det_tb #(
    parameter int CLK_MHZ   = 100,
    parameter     FW_HEX    = "",
    parameter     SND_COEF  = "",
    parameter     SND_DELAY = ""
)(
    input  logic        CLK100MHZ,
    input  logic        CPU_RESETN,
    input  logic        mmcm_unlock,
    input  logic [15:0] SW,
    input  logic        BTNC, BTNU, BTNL, BTNR, BTND,
    output logic [15:0] LED,
    output logic        CA, CB, CC, CD, CE, CF, CG, DP,
    output logic [7:0]  AN,
    input  logic        UART_TXD_IN,
    output logic        UART_RXD_OUT,
    output logic        ETH_REFCLK,
    output logic        ETH_RSTN,
    input  logic        ETH_CRSDV,
    input  logic [1:0]  ETH_RXD,
    output logic        ETH_TXEN,
    output logic [1:0]  ETH_TXD,
    output logic        ETH_MDC,
    output logic        mdio_pad,
    input  logic        phy_oe,
    input  logic        phy_o
);
    wire ETH_MDIO;
    assign ETH_MDIO = phy_oe ? phy_o : 1'bz;
    pullup (ETH_MDIO);
    assign mdio_pad = ETH_MDIO;
    nexys_a7_det_top #(.FW_HEX(FW_HEX), .CLK_MHZ(CLK_MHZ), .SND_COEF(SND_COEF), .SND_DELAY(SND_DELAY)) u_top (
        .CLK100MHZ, .CPU_RESETN, .SW, .BTNC, .BTNU, .BTNL, .BTNR, .BTND, .LED,
        .CA, .CB, .CC, .CD, .CE, .CF, .CG, .DP, .AN, .UART_TXD_IN, .UART_RXD_OUT,
        .ETH_REFCLK, .ETH_RSTN, .ETH_CRSDV, .ETH_RXD, .ETH_TXEN, .ETH_TXD, .ETH_MDC,
        .ETH_MDIO, .PDM_CLK0 (), .PDM_CLK1 (), .PDM_DAT (4'd0), .SERVO (),
        .LEP_SCK (), .LEP_CS_N (), .LEP_MISO (1'b0), .MAV_RX (1'b1), .MAV_TX (), .DROP_PWM (), .STROBE (), .SIREN ()
    );
endmodule
