// The stereo depth camera without its network side: rows in (sd_in), the engine (sd_engine), the
// median and the writes (sd_post), 3 disparity buffers + the grey picture (sd_fbuf, roles by
// sd_bufctl, newest frame wins), the screen (sd_disp).
module sd_core import sd_pkg::*; #(
    parameter int TIMEOUT = 12_500_000
)(
    input  logic          clk,
    input  logic          rst_n,
    input  logic          vin_valid,
    input  logic [7:0]    vin_data,
    input  logic          vin_sop,
    input  logic [7:0]    vin_pair,
    input  logic          vin_newf,
    // settings
    input  logic [1:0]    view,
    input  logic          scale,
    input  logic [1:0]    preset,
    input  logic          lr_on,
    input  logic          med_on,
    output logic [3:0]    vga_r,
    output logic [3:0]    vga_g,
    output logic [3:0]    vga_b,
    output logic          vga_hs,
    output logic          vga_vs,
    // status
    output logic [31:0]   n_frames,     // frames that started coming in
    output logic [31:0]   n_rlost,      // rows that never came
    output logic [31:0]   n_rlate,      // rows dropped (late or repeated)
    output logic [31:0]   n_proc,       // frames the engine finished
    output logic [31:0]   n_shown,      // frames put on the screen
    output logic [31:0]   n_abort,      // frames the engine gave up
    output logic [31:0]   n_drop,       // finished frames replaced before they were shown
    output logic [31:0]   last_cycles,  // the engine's clocks for the last finished frame
    output logic          busy
);
    // ---- input ------------------------------------------------------------------------------------
    logic [7:0]    cur_seq, rb_en;
    logic          cur_any, prev_done, stale;
    logic [YB-1:0] cur_last;
    logic [9:0]    rb_addr [8];
    logic [7:0]    rl_q [8], rr_q [8];
    sd_in #(.TIMEOUT (TIMEOUT)) u_in (
        .clk, .rst_n, .vin_valid, .vin_data, .vin_sop, .vin_pair, .vin_newf,
        .cur_seq, .cur_any, .cur_last, .prev_done, .stale, .rb_en, .rb_addr, .rl_q, .rr_q,
        .n_frames, .n_rlost, .n_rlate
    );

    // ---- engine ------------------------------------------------------------------------------------
    logic          post_idle, f_start, f_med, f_end, f_abort, row_done, o_valid, o_ok, g_we;
    logic [XB-1:0] o_x;
    logic [YB-1:0] o_y;
    logic [7:0]    o_disp, g_wd, f_seq;
    logic [AB-1:0] g_addr;
    sd_engine u_eng (
        .clk, .rst_n, .preset, .lr_on_sw (lr_on), .med_on_sw (med_on),
        .cur_seq, .cur_any, .cur_last, .prev_done, .stale, .rb_en, .rb_addr, .rl_q, .rr_q,
        .post_idle, .f_start, .f_med, .f_end, .f_abort, .row_done, .o_valid, .o_x, .o_y, .o_disp, .o_ok,
        .g_we, .g_addr, .g_wd, .busy, .f_seq, .last_cycles, .n_abort
    );

    // ---- median, writes, buffers ----------------------------------------------------------------------
    logic          wr_open, wr_done, wr_abort, w_we, swap, swapped, dropped, r_en;
    logic [AB-1:0] w_addr, r_addr;
    logic [8:0]    w_wd, r_d;
    logic [7:0]    r_g;
    logic [1:0]    wr_buf, ds_buf;
    sd_post u_post (
        .clk, .rst_n, .f_start, .f_med, .f_end, .f_abort, .row_done,
        .i_valid (o_valid), .i_x (o_x), .i_y (o_y), .i_disp (o_disp), .i_ok (o_ok),
        .idle (post_idle), .wr_open, .wr_done, .wr_abort, .w_we, .w_addr, .w_wd
    );
    sd_bufctl u_bc (
        .clk, .rst_n, .wr_open, .wr_done, .wr_abort, .swap, .wr_buf, .ds_buf, .swapped, .dropped
    );
    sd_fbuf u_fb (
        .clk, .w_we, .w_buf (wr_buf), .w_addr, .w_wd, .g_we, .g_addr, .g_wd,
        .r_en, .r_buf (ds_buf), .r_addr, .r_d, .r_g
    );
    sd_disp u_disp (
        .clk, .rst_n, .view_sw (view), .scale_sw (scale), .shown_ok (ds_buf != 2'd3 || swapped),
        .vsync_pulse (swap), .r_en, .r_addr, .r_d, .r_g, .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs
    );

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin n_proc <= '0; n_shown <= '0; n_drop <= '0; end
        else begin
            if (wr_done) n_proc  <= n_proc + 1'b1;
            if (swapped) n_shown <= n_shown + 1'b1;
            if (dropped) n_drop  <= n_drop + 1'b1;
        end
    end

`ifndef SYNTHESIS
    // the engine's rows are far apart: a pass is never still owed when the next row ends
    always_ff @(posedge clk)
        if (rst_n && row_done && o_y >= 2 && u_post.req)
            $error("sd_core: a median pass was still owed when row %0d ended", o_y);
`endif
endmodule
