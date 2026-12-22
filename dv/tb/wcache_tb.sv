// The weight ring (rtl/accel/wcache.sv) with the DDR2 path behind it: ddr_bridge and the MIG
// model, which starts out holding a known pattern (PATTERN) and drops app_rdy / app_wdf_rdy at
// random. test_wcache.py plays the engine and the bus. A small ring (DEPTH 256) so blocks
// wrap around its end often.
module wcache_tb #(
    parameter int DEPTH     = 256,
    parameter int STALL_PCT = 15
)(
    input  logic           clk,
    input  logic           ui_clk,
    input  logic           rst_n,
    input  logic           mig_rst_n,          // the MIG's own reset (sys_rst), as at power-up
    input  logic           req,
    input  logic [13:0]    req_base,
    input  logic [16:0]    req_len,
    output logic           gnt,
    output logic [$clog2(DEPTH)-1:0] gnt_addr,
    input  logic           take,
    input  logic           rd_en,
    input  logic [$clog2(DEPTH)-1:0] rd_addr,
    output logic [127:0]   rd_data,
    input  logic           bw_en,
    input  logic [13:0]    bw_word,
    input  logic [1:0]     bw_lane,
    input  logic [31:0]    bw_data,
    input  logic [3:0]     bw_sel,
    input  logic           rb_start,
    input  logic [22:0]    rb_addr,
    output logic           rb_valid,
    output logic [127:0]   rb_data,
    output logic           wr_idle,
    output logic           ovf,
    input  logic           ovf_clr,
    output logic           filling,
    output logic [31:0]    fill_words,
    output logic           calib,
    // what the MIG model saw, for coverage
    output logic           cmd_stalled,
    output logic           wdf_stalled,
    output longint         n_reads,
    output longint         n_writes,
    output longint         n_row_miss,
    output longint         n_refresh
);
    logic         link_rst_n, c_valid, c_ready, c_we, r_valid;
    logic [22:0]  c_addr;
    logic [127:0] c_wdata, r_data;
    logic [15:0]  c_wbe;
    wcache #(.AW(14), .DAW(23), .DEPTH(DEPTH)) u_wcache (
        .clk, .rst_n, .req, .req_base, .req_len, .gnt, .gnt_addr, .take, .rd_en, .rd_addr, .rd_data,
        .bw_en, .bw_word, .bw_lane, .bw_data, .bw_sel, .rb_start, .rb_addr, .rb_valid, .rb_data,
        .wr_idle, .ovf, .ovf_clr, .filling, .fill_words, .link_rst_n,
        .c_valid, .c_ready, .c_we, .c_addr, .c_wdata, .c_wbe, .r_valid, .r_data
    );

    logic         ui_rst, init_calib_complete, app_en, app_rdy, app_wdf_wren, app_wdf_end;
    logic         app_wdf_rdy, app_rd_data_valid;
    logic [26:0]  app_addr;
    logic [2:0]   app_cmd;
    logic [127:0] app_wdf_data, app_rd_data;
    logic [15:0]  app_wdf_mask;
    ddr_bridge u_bridge (
        .clk, .rst_n, .c_valid, .c_ready, .c_we, .c_addr, .c_wdata, .c_wbe, .r_valid, .r_data,
        .calib, .link_rst_n, .ui_clk, .ui_rst, .init_calib_complete,
        .app_addr, .app_cmd, .app_en, .app_rdy, .app_wdf_data, .app_wdf_mask, .app_wdf_wren,
        .app_wdf_end, .app_wdf_rdy, .app_rd_data, .app_rd_data_valid
    );
    logic [3:0] por = '0;
    always_ff @(posedge ui_clk) if (!(&por)) por <= por + 4'd1;
    mig_ui_model #(.STALL_PCT (STALL_PCT), .PATTERN (1), .REF_INTERVAL (300),
                   .RD_LAT (60)) u_mig (           // longer than the bridge's DRAIN: a reset must wait for reads
        .ui_clk, .sys_rst_n (&por && mig_rst_n), .ui_clk_sync_rst (ui_rst), .init_calib_complete,
        .app_addr, .app_cmd, .app_en, .app_rdy, .app_wdf_data, .app_wdf_mask, .app_wdf_wren,
        .app_wdf_end, .app_wdf_rdy, .app_rd_data, .app_rd_data_valid,
        .n_reads, .n_writes, .n_row_miss, .n_refresh
    );
    // a command waiting for the MIG (a write is only offered once both readies are up)
    assign cmd_stalled = u_bridge.go && !app_rdy;
    assign wdf_stalled = u_bridge.go && u_bridge.q_we && !app_wdf_rdy;
endmodule
