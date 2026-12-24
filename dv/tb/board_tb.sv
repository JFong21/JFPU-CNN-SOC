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
        .CA, .CB, .CC, .CD, .CE, .CF, .CG, .DP, .AN, .UART_TXD_IN, .UART_RXD_OUT,
        .JA_TCK (1'b0), .JA_TMS (1'b1), .JA_TDI (1'b1), .JA_TDO ()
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

// dv/tests/test_board_pins.py's toplevel: board/nexys_a7_det_top.sv with every pin out to the
// testbench, running fw/pintest.c (a bus monitor on the USB UART). Models sit on the pins:
//   - ov7670_model on the camera pins, its SCCB data line a real open-drain pad (pull-up, the
//     top's IOBUF and the model each pulling low). It sends only while the top gives it XCLK
//     (an edge in the last 8 clocks), RESET high and PWDN low.
//   - lepton_model on the Lepton SPI pins (+LEP, +LEP_SYNC)
//   - pdm_noise[i] puts random bits on PDM data pin i, one per PDM clock edge (both mics of
//     the pair hear it); otherwise the pin carries 0101... (silence: no power in the audio band)
//   - a VGA grabber: vga_grab high asks for the next whole frame, sampled on the pins at the
//     middle of each 25 MHz pixel (from HS / VS alone, as a monitor would). It writes the 640 x
//     480 RGB444 pixels to +VGA_OUT (one hex word per line, row by row) and raises vga_done.
// The slow parts are sped up through the top's simulation parameters (dv/Makefile board_pins).
module board_pins_tb #(
    parameter int CLK_MHZ   = 100,
    parameter     FW_HEX    = "",
    parameter     SND_COEF  = "",
    parameter     SND_DELAY = "",
    parameter int RESYNC    = 20_000
)(
    output logic        CLK100MHZ,           // made here: a 100 MHz clock from Python costs too much
    input  logic        CPU_RESETN,
    input  logic        mmcm_unlock,
    input  logic [15:0] SW,
    input  logic        BTNC, BTNU, BTNL, BTNR, BTND,
    output logic [15:0] LED,
    input  logic        UART_TXD_IN,
    output logic        UART_RXD_OUT,
    // camera
    output logic        CAM_XCLK,
    output logic        CAM_SIOC,
    output logic        cam_siod_pad,
    output logic        CAM_RESET,
    output logic        CAM_PWDN,
    output logic        CAM_PCLK,
    output logic        CAM_HREF,
    output logic        CAM_VSYNC,
    output int          cam_frames,
    output int          cam_writes,
    // VGA
    output logic [3:0]  VGA_R,
    output logic [3:0]  VGA_G,
    output logic [3:0]  VGA_B,
    output logic        VGA_HS,
    output logic        VGA_VS,
    input  logic        vga_grab,
    output logic        vga_done,
    // sound tracker
    output logic        PDM_CLK0,
    output logic        PDM_CLK1,
    input  logic [3:0]  pdm_noise,
    output logic        SERVO,
    output logic        STP_STEP,
    output logic        STP_DIR,
    output logic        STP_EN_N,
    input  logic        STP_HOME,
    // SAR payload
    output logic        LEP_SCK,
    output logic        LEP_CS_N,
    output logic        LEP_MISO,
    output int          lep_resyncs,
    input  logic        MAV_RX,
    output logic        MAV_TX,
    output logic        DROP_PWM,
    output logic        STROBE,
    output logic        SIREN,
    output logic        ALARM
);
    initial CLK100MHZ = 1'b0;
    always #5 CLK100MHZ = !CLK100MHZ;

    // ---- camera, with its SCCB data line as a pad ----------------------------------------------
    wire  CAM_SIOD;
    logic siod_drv, siod_i;
    logic [7:0] cam_d;
    assign CAM_SIOD = siod_drv ? 1'b0 : 1'bz;
    pullup (CAM_SIOD);
    assign cam_siod_pad = CAM_SIOD;
    logic [3:0] xclk_age = 4'hF;
    logic       xclk_q = 1'b0;
    always @(posedge CLK100MHZ) begin
        xclk_q <= CAM_XCLK;
        xclk_age <= (CAM_XCLK != xclk_q) ? 4'd0 : (xclk_age == 4'hF ? xclk_age : xclk_age + 4'd1);
    end
    ov7670_model u_ov (
        .sioc (CAM_SIOC), .siod_oe (!CAM_SIOD && !siod_drv), .siod_i (siod_i), .siod_drv (siod_drv), .pan (0),
        .xclk_on (xclk_age < 4'd8 && CAM_RESET && !CAM_PWDN),
        .pclk (CAM_PCLK), .href (CAM_HREF), .vsync (CAM_VSYNC), .d (cam_d),
        .frames (cam_frames), .sccb_writes (cam_writes), .cur_vga (), .cur_x (), .cur_y (),
        .cur_w (), .cur_h ());

    // ---- mics: noise or silence on each data pin, a new bit at each clock edge ------------------
    logic [3:0]  pdm_dat;
    logic [15:0] lfsr [4];
    initial begin
        lfsr[0] = 16'hACE1; lfsr[1] = 16'h1D0F; lfsr[2] = 16'h7A53; lfsr[3] = 16'hE38B;
        pdm_dat = 4'b0101;
    end
    always @(PDM_CLK0) begin
        for (int i = 0; i < 4; i++) begin
            lfsr[i] = {lfsr[i][14:0], lfsr[i][15] ^ lfsr[i][13] ^ lfsr[i][12] ^ lfsr[i][10]};
            pdm_dat[i] <= #(5) pdm_noise[i] ? lfsr[i][0] : !pdm_dat[i];
        end
    end

    // ---- Lepton -------------------------------------------------------------------------------------
    lepton_model #(.RESYNC_MIN (RESYNC)) u_lep (
        .clk (CLK100MHZ), .sck (LEP_SCK), .cs_n (LEP_CS_N), .miso (LEP_MISO),
        .pkt (), .n_bytes (), .n_resync (lep_resyncs));

    // ---- the board -----------------------------------------------------------------------------------
    nexys_a7_det_top #(
        .FW_HEX (FW_HEX), .CLK_MHZ (CLK_MHZ), .SND_COEF (SND_COEF), .SND_DELAY (SND_DELAY),
        .SND_BLOCK_LOG2 (8), .STEP_CLK_HZ (2_500_000), .SERVO_PERIOD_US (3_000),
        .MAV_BAUD (1_000_000), .LEP_RESYNC (RESYNC), .SAR_TIME_DIV (10)
    ) u_top (
        .CLK100MHZ, .CPU_RESETN, .SW, .BTNC, .BTNU, .BTNL, .BTNR, .BTND, .LED,
        .CA (), .CB (), .CC (), .CD (), .CE (), .CF (), .CG (), .DP (), .AN (),
        .UART_TXD_IN, .UART_RXD_OUT,
        .ETH_REFCLK (), .ETH_RSTN (), .ETH_CRSDV (1'b0), .ETH_RXD (2'b00), .ETH_TXEN (), .ETH_TXD (),
        .ETH_MDC (), .ETH_MDIO (),
        .VGA_R, .VGA_G, .VGA_B, .VGA_HS, .VGA_VS,
        .CAM_D (cam_d), .CAM_PCLK, .CAM_HREF, .CAM_VSYNC, .CAM_XCLK, .CAM_SIOC, .CAM_SIOD,
        .CAM_RESET, .CAM_PWDN, .ALARM,
        .PDM_CLK0, .PDM_CLK1, .PDM_DAT (pdm_dat), .SERVO, .STP_STEP, .STP_DIR, .STP_EN_N, .STP_HOME,
        .LEP_SCK, .LEP_CS_N, .LEP_MISO, .MAV_RX, .MAV_TX,
        .ddr2_dq (), .ddr2_dqs_p (), .ddr2_dqs_n (), .ddr2_addr (), .ddr2_ba (), .ddr2_ras_n (),
        .ddr2_cas_n (), .ddr2_we_n (), .ddr2_ck_p (), .ddr2_ck_n (), .ddr2_cke (), .ddr2_cs_n (),
        .ddr2_dm (), .ddr2_odt (),
        .DROP_PWM, .STROBE, .SIREN
    );

    // ---- VGA grabber ----------------------------------------------------------------------------------
    // Pixel x of row y is on the pins from 4 * (144 + x) system clocks after the falling HS edge
    // that ends row y - 1 (the 144 = the sync pulse and back porch): row y's line follows the
    // (33 + y)th HS fall after VS rises (the 33 blank lines 492..524). Sampled at the second of
    // the pixel's four 100 MHz clocks, on the falling edge, away from the pins' changes.
    logic [11:0] grab [640 * 480];
    logic        hs_q = 1'b1, vs_q = 1'b1;
    logic [1:0]  gst = 2'd0;               // 0 idle, 1 waiting for VS, 2 capturing
    int          hcnt = 0, scnt = 0;
    initial vga_done = 1'b0;
    always @(negedge CLK100MHZ) begin
        hs_q <= VGA_HS;
        vs_q <= VGA_VS;
        scnt <= scnt + 1;
        if (hs_q && !VGA_HS) begin hcnt <= hcnt + 1; scnt <= 1; end
        case (gst)
            2'd0: if (vga_grab) begin gst <= 2'd1; vga_done <= 1'b0; end
            2'd1: if (!vs_q && VGA_VS) begin gst <= 2'd2; hcnt <= 0; end
            default: begin
                if (hcnt >= 33 && hcnt < 33 + 480 && scnt >= 4 * 144 && scnt < 4 * (144 + 640) && scnt % 4 == 2)
                    grab[(hcnt - 33) * 640 + (scnt / 4 - 144)] <= {VGA_R, VGA_G, VGA_B};
                if (hcnt == 33 + 480) begin
                    string f;
                    int fd;
                    if ($value$plusargs("VGA_OUT=%s", f)) begin
                        fd = $fopen(f, "w");
                        for (int i = 0; i < 640 * 480; i++) $fdisplay(fd, "%03h", grab[i]);
                        $fclose(fd);
                    end
                    gst <= 2'd0;
                    vga_done <= 1'b1;
                end
            end
        endcase
    end
endmodule
