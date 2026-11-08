// The detector build's video subsystem in bus slot 0x1500_0000: video_eth (frame RAM, Ethernet
// MAC), the camera input (cam_dvp) and the VGA output (vga_overlay), which share the frame RAM's
// second port on eth_clk. Byte offsets inside the slot:
//   0x00000 .. 0xDFFFF  video_eth (frame RAM, its registers, RX and TX RAM): see video_eth.sv
//   0xE0000             VGA output registers, vga_overlay.sv (aliased through 0xEFFFF)
//   0xF0000             camera registers, cam_dvp.sv (aliased through 0xFFFFF)
module video_sys #(
    parameter        INIT        = "",
    parameter int    FRAME_BYTES = 57600
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        stb,
    input  logic        we,
    input  logic [31:0] adr,
    input  logic [31:0] dat_w,
    input  logic [3:0]  sel,
    output logic        ack,
    output logic [31:0] dat_r,
    // Ethernet
    input  logic        eth_clk,
    input  logic        rmii_crs_dv,
    input  logic [1:0]  rmii_rxd,
    output logic        rmii_tx_en,
    output logic [1:0]  rmii_txd,
    output logic        phy_rst_n,
    output logic        mdc,
    output logic        mdio_o,
    output logic        mdio_oe,
    input  logic        mdio_i,
    // camera
    input  logic        cam_pclk,
    input  logic        cam_href,
    input  logic        cam_vsync,
    input  logic [7:0]  cam_d,
    output logic        cam_xclk,
    output logic        cam_rst_n,
    output logic        cam_pwdn,
    output logic        cam_sioc,
    output logic        cam_siod_oe,
    input  logic        cam_siod_i,
    // VGA
    output logic [3:0]  vga_r,
    output logic [3:0]  vga_g,
    output logic [3:0]  vga_b,
    output logic        vga_hs,
    output logic        vga_vs,
    output logic        vga_sof
);
    localparam int FW = $clog2(FRAME_BYTES / 4);

    logic sel_vga, sel_cam, sel_eth;
    assign sel_vga = stb && adr[19:16] == 4'hE;
    assign sel_cam = stb && adr[19:16] == 4'hF;
    assign sel_eth = stb && !sel_vga && !sel_cam;

    logic        eth_ack, vga_ack, cam_ack;
    logic [31:0] eth_dat, vga_dat, cam_dat;
    assign ack   = eth_ack | vga_ack | cam_ack;
    assign dat_r = vga_ack ? vga_dat : cam_ack ? cam_dat : eth_dat;

    logic          cam_own, cam_tgl;
    logic [3:0]    cam_we;
    logic [FW-1:0] cam_addr, disp_addr;
    logic [7:0]    cam_px;
    logic [15:0]   cam_id;
    logic          disp_req, disp_gnt;
    logic [31:0]   disp_data;

    video_eth #(.INIT(INIT), .FRAME_BYTES(FRAME_BYTES)) u_eth (
        .clk, .rst_n, .stb (sel_eth), .we, .adr, .dat_w, .sel, .ack (eth_ack), .dat_r (eth_dat),
        .eth_clk, .rmii_crs_dv, .rmii_rxd, .rmii_tx_en, .rmii_txd,
        .phy_rst_n, .mdc, .mdio_o, .mdio_oe, .mdio_i,
        .cam_own, .cam_we, .cam_addr, .cam_px, .cam_frame_tgl (cam_tgl), .cam_id,
        .disp_req, .disp_addr, .disp_gnt, .disp_data
    );

    cam_dvp #(.FW(FW)) u_cam (
        .clk, .rst_n, .stb (sel_cam), .we, .adr, .dat_w, .sel, .ack (cam_ack), .dat_r (cam_dat),
        .vclk (eth_clk), .own (cam_own), .fr_we (cam_we), .fr_addr (cam_addr), .fr_px (cam_px),
        .frame_tgl (cam_tgl), .frame_id (cam_id),
        .pclk (cam_pclk), .href (cam_href), .vsync (cam_vsync), .d (cam_d), .xclk (cam_xclk),
        .cam_rst_n, .cam_pwdn, .sioc (cam_sioc), .siod_oe (cam_siod_oe), .siod_i (cam_siod_i)
    );

    vga_overlay #(.FW(FW)) u_vga (
        .clk, .rst_n, .stb (sel_vga), .we, .adr, .dat_w, .sel, .ack (vga_ack), .dat_r (vga_dat),
        .vclk (eth_clk), .rd_req (disp_req), .rd_addr (disp_addr), .rd_gnt (disp_gnt),
        .rd_data (disp_data),
        .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs, .sof (vga_sof)
    );
endmodule
