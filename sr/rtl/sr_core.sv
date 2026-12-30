// The neural-network upscaler without its network interface: line pairs in, VGA out.
//   sr_in      line pairs into the frame buffer being written
//   vs_bufctl  the three frame buffers' roles (reused from stab/: FREE, WR, FULL, PROC, DONE,
//              SHOWN; newest frame wins; proven in formal/vs_bufctl)
//   sr_fbuf    the frame buffers (LR luma + chroma, the network's residuals)
//   sr_engine  the network (4 streaming 3x3 convolution layers)
//   sr_disp    bicubic on the fly, the network's picture (bicubic + residual), VGA
module sr_core import sr_pkg::*; #(
    parameter MEM = "../mem/"
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        vin_valid,
    input  logic [7:0]  vin_data,
    input  logic        vin_sop,
    input  logic [6:0]  vin_pair,
    input  logic        vin_newf,
    input  logic        vin_news,
    // settings
    input  logic [1:0]  layout,
    input  logic        nearest,
    input  logic        resview,
    input  logic [8:0]  div,
    output logic [3:0]  vga_r,
    output logic [3:0]  vga_g,
    output logic [3:0]  vga_b,
    output logic        vga_hs,
    output logic        vga_vs,
    // counters
    output logic [31:0] n_frames,     // frames opened by the input
    output logic [31:0] n_fdrop,      // frames dropped: no free buffer
    output logic [31:0] n_plost,      // line pairs missing
    output logic [31:0] n_proc,       // frames the network finished
    output logic [31:0] n_shown,      // frames put on the screen
    output logic [31:0] n_skip,       // finished or full frames replaced before being used
    output logic [31:0] last_cycles,  // the network's clocks for the last frame
    output logic        busy
);
    logic        wr_open, wr_news, wr_grant, wr_close;
    logic        wy_en, wc_en;
    logic [14:0] wy_addr;
    logic [7:0]  wy_data;
    logic [12:0] wc_addr;
    logic [15:0] wc_data;
    sr_in u_in (.clk, .rst_n, .vin_valid, .vin_data, .vin_sop, .vin_pair, .vin_newf, .vin_news,
                .wr_open, .wr_news, .wr_grant, .wr_close, .wy_en, .wy_addr, .wy_data, .wc_en, .wc_addr, .wc_data,
                .n_frames, .n_fdrop, .n_plost);

    logic       me_idle, me_done, me_start, swap, swap_hit, swapped, dfull, ddone;
    logic [1:0] wr_buf, me_buf, ds_buf;
    /* verilator lint_off UNUSEDSIGNAL */
    logic       me_news;
    /* verilator lint_on UNUSEDSIGNAL */
    vs_bufctl u_ctl (.clk, .rst_n, .wr_open, .wr_news, .wr_grant, .wr_close, .me_idle, .me_done, .swap,
                     .wr_buf, .me_buf, .me_start, .me_news, .ds_buf, .swap_hit, .swapped,
                     .dropped_full (dfull), .dropped_done (ddone));

    logic [14:0] ey_addr, dy_a, dy_b;
    logic [7:0]  ey_q, dy_qa, dy_qb;
    logic        er_en;
    logic [15:0] er_addr, dr_b;
    logic [17:0] er_data, dr_qb;
    logic [12:0] dc_a;
    logic [15:0] dc_qa;
    sr_fbuf u_fb (.clk, .wr_buf, .me_buf, .ds_buf, .wy_en, .wy_addr, .wy_data, .wc_en, .wc_addr, .wc_data,
                  .ey_addr, .ey_q, .er_en, .er_addr, .er_data, .dy_a, .dy_b, .dy_qa, .dy_qb, .dc_a, .dc_qa,
                  .dr_b, .dr_qb);

    logic [31:0] cycles;
    sr_engine #(.MEM (MEM)) u_eng (.clk, .rst_n, .me_start, .me_idle, .me_done, .ey_addr, .ey_q,
                                   .er_en, .er_addr, .er_data, .cycles);
    assign busy = !me_idle;

    sr_disp u_disp (.clk, .rst_n, .layout_sw (layout), .nearest_sw (nearest), .resview_sw (resview), .div_sw (div),
                    .shown_ok (ds_buf != 2'd3), .vsync_pulse (swap), .dy_a, .dy_b, .dy_qa, .dy_qb, .dc_a, .dc_qa,
                    .dr_b, .dr_qb, .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin n_proc <= '0; n_shown <= '0; n_skip <= '0; last_cycles <= '0; end
        else begin
            if (me_done) begin n_proc <= n_proc + 1'b1; last_cycles <= cycles; end
            if (swapped) n_shown <= n_shown + 1'b1;
            if (dfull || ddone) n_skip <= n_skip + 1'b1;
        end
    end
endmodule
