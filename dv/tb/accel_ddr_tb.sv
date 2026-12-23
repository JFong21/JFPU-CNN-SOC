// accel_top in the DDR2 build (WMEM = 1) with what soc_top puts behind it: ddr_bridge and, in
// place of the MIG, mig_ui_model. The ports are accel_top's own plus ui_clk, so the BIG tests
// (test_accel_big.py, ACCEL_DDR=1) drive it unchanged. STALL_PCT makes the model drop app_rdy
// and app_wdf_rdy at random, to shake the bridge's handshakes.
module accel_ddr_tb #(
    parameter int COLS      = 16,
    parameter bit PIPE      = 1,
    parameter bit ZSKIP     = 1,     // the detector build's zero skipping (guide 30)
    parameter int STALL_PCT = 10,
    parameter int RD_LAT    = 20
)(
    input  logic        clk,
    input  logic        ui_clk,
    input  logic        rst_n,
    input  logic        we,
    input  logic [31:0] adr,
    input  logic [31:0] dat_w,
    input  logic [3:0]  sel,
    input  logic        csr_stb,  output logic csr_ack,  output logic [31:0] csr_dat,
    input  logic        act0_stb, output logic act0_ack, output logic [31:0] act0_dat,
    input  logic        act1_stb, output logic act1_ack, output logic [31:0] act1_dat,
    input  logic        wbuf_stb, output logic wbuf_ack, output logic [31:0] wbuf_dat,
    input  logic        bias_stb, output logic bias_ack, output logic [31:0] bias_dat,
    output logic        busy
);
    logic         link_rst_n, calib, c_valid, c_ready, c_we, r_valid;
    logic [22:0]  c_addr;
    logic [127:0] c_wdata, r_data;
    logic [15:0]  c_wbe;
    accel_top #(.BIG(1), .COLS(COLS), .PIPE(PIPE), .WMEM(1), .ZSKIP(ZSKIP)) u_accel (
        .clk, .rst_n, .we, .adr, .dat_w, .sel,
        .csr_stb, .csr_ack, .csr_dat, .act0_stb, .act0_ack, .act0_dat,
        .act1_stb, .act1_ack, .act1_dat, .wbuf_stb, .wbuf_ack, .wbuf_dat,
        .bias_stb, .bias_ack, .bias_dat, .busy,
        .ddr_link_rst_n (link_rst_n), .ddr_calib (calib), .ddr_c_valid (c_valid),
        .ddr_c_ready (c_ready), .ddr_c_we (c_we), .ddr_c_addr (c_addr), .ddr_c_wdata (c_wdata),
        .ddr_c_wbe (c_wbe), .ddr_r_valid (r_valid), .ddr_r_data (r_data)
    );

    logic         ui_rst, init_calib_complete, app_en, app_rdy, app_wdf_wren, app_wdf_end;
    logic         app_wdf_rdy, app_rd_data_valid;
    logic [26:0]  app_addr;
    logic [2:0]   app_cmd;
    logic [127:0] app_wdf_data, app_rd_data;
    logic [15:0]  app_wdf_mask;
    ddr_bridge u_bridge (
        .clk, .rst_n, .c_valid, .c_ready, .c_we, .c_addr, .c_wdata, .c_wbe (c_wbe), .r_valid, .r_data,
        .calib, .link_rst_n, .ui_clk, .ui_rst, .init_calib_complete,
        .app_addr, .app_cmd, .app_en, .app_rdy, .app_wdf_data, .app_wdf_mask, .app_wdf_wren,
        .app_wdf_end, .app_wdf_rdy, .app_rd_data, .app_rd_data_valid
    );
    logic [3:0] por = '0;
    always_ff @(posedge ui_clk) if (!(&por)) por <= por + 4'd1;
    mig_ui_model #(.STALL_PCT (STALL_PCT), .RD_LAT (RD_LAT)) u_mig (
        .ui_clk, .sys_rst_n (&por), .ui_clk_sync_rst (ui_rst), .init_calib_complete,
        .app_addr, .app_cmd, .app_en, .app_rdy, .app_wdf_data, .app_wdf_mask, .app_wdf_wren,
        .app_wdf_end, .app_wdf_rdy, .app_rd_data, .app_rd_data_valid,
        .n_reads (), .n_writes (), .n_row_miss (), .n_refresh ()
    );
endmodule
