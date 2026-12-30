// The hardware video stabilizer, without its video source: frames in (vs_in's line-pair byte
// stream), stabilized video out on VGA. No CPU. One clock (50 MHz on the board).
//
//   vs_in      bytes -> the frame buffer being written
//   vs_bufctl  the three frame buffers' roles
//   vs_fbuf    the frame buffers
//   vs_me      motion estimation, fit, smoothing (-> the frame's correction)
//   vs_disp    warp + VGA
module vs_core import vs_pkg::*; (
    input  logic        clk,
    input  logic        rst_n,
    // video in (see vs_in)
    input  logic        vin_valid,
    input  logic [7:0]  vin_data,
    input  logic        vin_sop,
    input  logic [6:0]  vin_pair,
    input  logic        vin_newf,
    input  logic        vin_news,
    // settings
    input  logic [1:0]  ash_sel,      // smoothing: 0 = 1/16 (default), 1 = 1/8, 2 = 1/32, 3 = 1/4
    input  logic        bypass,       // no correction
    input  logic        zoom,         // crop 7/8 (1.14x) to hide the moving edges
    input  logic [1:0]  layout,
    // VGA
    output logic [3:0]  vga_r,
    output logic [3:0]  vga_g,
    output logic [3:0]  vga_b,
    output logic        vga_hs,
    output logic        vga_vs,
    // counters and the last frame's results
    output logic [31:0] n_frames,     // frames started
    output logic [31:0] n_fdrop,      // frames dropped: no free buffer
    output logic [31:0] n_plost,      // line pairs missing from frames
    output logic [31:0] n_proc,       // frames processed
    output logic [31:0] n_shown,      // frames put on the screen
    output logic [31:0] n_skip,       // processed / full frames replaced by newer ones unshown
    output logic [31:0] n_nofit,      // frames with no motion found
    output corr_t       last_motion,
    output corr_t       last_corr,
    output logic [5:0]  last_match,
    output logic [5:0]  last_inl,
    output logic [5:0]  last_feat,
    output logic [31:0] last_cycles,
    output logic [31:0] shown_id,     // which processed frame (n_proc numbering, from 1) is on the screen
    output logic        busy          // the estimator is working
);
    logic        wr_open, wr_news, wr_grant, wr_close;
    logic        wy_en, wc_en;
    logic [13:0] wy_addr;
    logic [63:0] wy_data;
    logic [14:0] wc_addr;
    logic [15:0] wc_data;
    vs_in u_in (.clk, .rst_n, .vin_valid, .vin_data, .vin_sop, .vin_pair, .vin_newf, .vin_news,
                .wr_open, .wr_news, .wr_grant, .wr_close, .wy_en, .wy_addr, .wy_data, .wc_en, .wc_addr, .wc_data,
                .n_frames, .n_fdrop, .n_plost);

    logic       me_idle, me_done, me_start, me_news, swap, swap_hit, dfull, ddone;
    logic [1:0] wr_buf, me_buf, ds_buf;
    /* verilator lint_off UNUSEDSIGNAL */
    logic       swapped;
    /* verilator lint_on UNUSEDSIGNAL */
    vs_bufctl u_ctl (.clk, .rst_n, .wr_open, .wr_news, .wr_grant, .wr_close, .me_idle, .me_done, .swap,
                     .wr_buf, .me_buf, .me_start, .me_news, .ds_buf, .swap_hit, .swapped,
                     .dropped_full (dfull), .dropped_done (ddone));

    logic [13:0] my_a, my_b, dy_a, dy_b;
    logic [63:0] my_qa, my_qb, dy_qa, dy_qb;
    logic [14:0] dc_a, dc_b;
    logic [15:0] dc_qa, dc_qb;
    vs_fbuf u_fb (.clk, .wr_buf, .me_buf, .ds_buf, .wy_en, .wy_addr, .wy_data, .wc_en, .wc_addr, .wc_data,
                  .my_a, .my_b, .my_qa, .my_qb, .dy_a, .dy_b, .dy_qa, .dy_qb, .dc_a, .dc_b, .dc_qa, .dc_qb);

    corr_t      motion, corr;
    logic       fit_ok;
    logic [5:0] n_match, n_inl, n_feat;
    logic [31:0] cycles;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [13:0] ml_px [NF], ml_py [NF], ml_qx [NF], ml_qy [NF];
    logic        fl_v [NF];
    logic [7:0]  fl_x [NF];
    logic [6:0]  fl_y [NF];
    /* verilator lint_on UNUSEDSIGNAL */
    vs_me u_me (.clk, .rst_n, .me_start, .me_news, .me_idle, .me_done, .ash_sel, .my_a, .my_b, .my_qa, .my_qb,
                .motion, .corr, .fit_ok, .n_match, .n_inl, .n_feat, .cycles,
                .ml_px, .ml_py, .ml_qx, .ml_qy, .fl_v, .fl_x, .fl_y);
    assign busy = !me_idle;

    // the corrections of the frame waiting for the screen and of the one on it
    corr_t       done_corr, shown_corr;
    logic [31:0] done_id;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            done_corr <= '0; shown_corr <= '0; done_id <= '0; shown_id <= '0;
            n_proc <= '0; n_shown <= '0; n_skip <= '0; n_nofit <= '0;
            last_motion <= '0; last_corr <= '0; last_match <= '0; last_inl <= '0; last_feat <= '0; last_cycles <= '0;
        end else begin
            if (swap_hit) begin shown_corr <= done_corr; shown_id <= done_id; n_shown <= n_shown + 1'b1; end
            if (me_done) begin
                done_corr <= corr; done_id <= n_proc + 1'b1; n_proc <= n_proc + 1'b1;
                last_motion <= motion; last_corr <= corr; last_match <= n_match; last_inl <= n_inl;
                last_feat <= n_feat; last_cycles <= cycles;
                if (!fit_ok) n_nofit <= n_nofit + 1'b1;
            end
            n_skip <= n_skip + 32'(dfull) + 32'(ddone);
        end
    end

    vs_disp u_disp (.clk, .rst_n, .layout_sw (layout), .zoom_sw (zoom), .bypass_sw (bypass), .shown_corr,
                    .shown_ok (ds_buf != 2'd3), .vsync_pulse (swap), .dy_a, .dy_b, .dy_qa, .dy_qb,
                    .dc_a, .dc_b, .dc_qa, .dc_qb, .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs);
endmodule
