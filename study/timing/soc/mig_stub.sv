// Estimation stand-in for the Xilinx MIG (mig_ddr2): NOT a memory controller.
// It makes an 81.25 MHz ui_clk from the 200 MHz sys clock like the real MIG does and
// loops the app interface back through flops, so ddr_bridge/async_fifo/wcache are kept
// and timed in the right clock domain. The MIG's own logic is not counted.
module mig_ddr2 (
    inout  wire [15:0] ddr2_dq, inout wire [1:0] ddr2_dqs_p, inout wire [1:0] ddr2_dqs_n,
    output logic [12:0] ddr2_addr, output logic [2:0] ddr2_ba,
    output logic ddr2_ras_n, ddr2_cas_n, ddr2_we_n,
    output logic [0:0] ddr2_ck_p, ddr2_ck_n, ddr2_cke, ddr2_cs_n, output logic [1:0] ddr2_dm,
    output logic [0:0] ddr2_odt,
    input  logic sys_clk_i, input logic sys_rst,
    input  logic [26:0] app_addr, input logic [2:0] app_cmd, input logic app_en,
    input  logic [127:0] app_wdf_data, input logic app_wdf_end, input logic [15:0] app_wdf_mask,
    input  logic app_wdf_wren,
    output logic [127:0] app_rd_data, output logic app_rd_data_end, output logic app_rd_data_valid,
    output logic app_rdy, output logic app_wdf_rdy,
    input  logic app_sr_req, app_ref_req, app_zq_req,
    output logic app_sr_active, app_ref_ack, app_zq_ack,
    output logic ui_clk, output logic ui_clk_sync_rst, output logic init_calib_complete);
    logic fb, c0, lk;
    MMCME2_BASE #(.CLKIN1_PERIOD(5), .DIVCLK_DIVIDE(4), .CLKFBOUT_MULT_F(13),
                  .CLKOUT0_DIVIDE_F(8)) u_mmcm (
        .CLKIN1(sys_clk_i), .CLKFBIN(fb), .CLKFBOUT(fb), .CLKOUT0(c0), .LOCKED(lk),
        .RST(!sys_rst), .PWRDWN(1'b0));
    BUFG u_bufg (.I(c0), .O(ui_clk));
    logic [127:0] d; logic [26:0] a; logic [3:0] v;
    always_ff @(posedge ui_clk) begin
        ui_clk_sync_rst <= !lk; init_calib_complete <= lk;
        a <= app_addr ^ {app_cmd, app_wdf_mask, 8'd0};
        if (app_wdf_wren) d <= app_wdf_data;
        v <= {v[2:0], app_en & app_rdy};
        app_rdy <= ~a[0]; app_wdf_rdy <= ~a[1];
        app_rd_data <= d ^ {101'd0, a}; app_rd_data_valid <= v[3]; app_rd_data_end <= v[3];
        ddr2_addr <= a[12:0]; ddr2_ba <= a[15:13]; {ddr2_ras_n, ddr2_cas_n, ddr2_we_n} <= a[18:16];
        ddr2_cke <= lk; ddr2_cs_n <= a[19]; ddr2_dm <= a[21:20]; ddr2_odt <= a[22];
    end
    assign ddr2_ck_p = 1'b0; assign ddr2_ck_n = 1'b1;
    assign ddr2_dq = 'z; assign ddr2_dqs_p = 'z; assign ddr2_dqs_n = 'z;
    assign {app_sr_active, app_ref_ack, app_zq_ack} = '0;
endmodule
