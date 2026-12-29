// The many-core chip on a Nexys A7-100T (docs/learn/66): 4 x 4 RV32IM tiles on the mesh network,
// the console on the USB-UART (1 Mbaud, 8N1), one LED per tile (lit while it works on
// something), CPU_RESET starts the demo again. The logic runs at CLK_MHZ from an MMCM.
// Never built in Vivado yet: the size and speed in guide 66 are open-source estimates.
module nexys_a7_mc_top #(
    parameter int W       = 4,
    parameter int H       = 4,
    parameter int CLK_MHZ = 50,          // 1000 / CLK_MHZ must be a whole number (VCO 1 GHz)
    parameter     HEX     = "demo.hex"
)(
    input  logic        CLK100MHZ,
    input  logic        CPU_RESETN,
    input  logic        UART_TXD_IN,     // from the PC
    output logic        UART_RXD_OUT,    // to the PC
    output logic [15:0] LED
);
    logic clk, clkfb, clk_m, locked;
`ifdef OSS_EST
    assign clk = CLK100MHZ;
    assign locked = 1'b1;
    assign {clkfb, clk_m} = 2'b0;
`else
    MMCME2_BASE #(
        .CLKIN1_PERIOD    (10.0),
        .CLKFBOUT_MULT_F  (10.0),        // VCO 1000 MHz
        .DIVCLK_DIVIDE    (1),
        .CLKOUT0_DIVIDE_F (1000.0 / CLK_MHZ)
    ) u_mmcm (
        .CLKIN1(CLK100MHZ), .CLKFBIN(clkfb), .CLKFBOUT(clkfb), .CLKOUT0(clk_m), .LOCKED(locked),
        .RST(1'b0), .PWRDWN(1'b0),
        .CLKFBOUTB(), .CLKOUT0B(), .CLKOUT1(), .CLKOUT1B(), .CLKOUT2(), .CLKOUT2B(), .CLKOUT3(),
        .CLKOUT3B(), .CLKOUT4(), .CLKOUT5(), .CLKOUT6());
    BUFG u_bufg (.I(clk_m), .O(clk));
`endif

    // reset: held while the button is down or the clock isn't locked, released in clk's domain
    logic [3:0] rst_sr;
    always_ff @(posedge clk or negedge locked)
        if (!locked)          rst_sr <= '0;
        else if (!CPU_RESETN) rst_sr <= '0;
        else                  rst_sr <= {rst_sr[2:0], 1'b1};
    logic rst_n;
    assign rst_n = rst_sr[3];

    logic rxd_s1, rxd_s2;
    always_ff @(posedge clk) begin rxd_s1 <= UART_TXD_IN; rxd_s2 <= rxd_s1; end

    logic [W*H-1:0] led;
    mc_soc #(.W(W), .H(H), .HEX(HEX), .UART_DIV(CLK_MHZ)) u_soc (
        .clk, .rst_n, .uart_rxd(rxd_s2), .uart_txd(UART_RXD_OUT), .led);

    always_comb begin
        LED = '0;
        LED[W*H-1:0] = led;
    end
endmodule
