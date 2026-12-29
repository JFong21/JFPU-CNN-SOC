// The hardware MPEG-1 video decoder and player, no CPU: bytes (and gap marks) in from a FIFO,
// pictures out on VGA. mp_bits (bit reader) -> mp_vld (parser, dequantizer) -> mp_recon (IDCT,
// motion compensation) -> mp_fbuf (4 frame buffers) -> mp_disp (VGA); mp_bufctl says which buffer
// is which. The ev_* / dbg_* outputs are for the testbenches.
module mp_core import mp_pkg::*; (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        f_valid,
    input  logic [8:0]  f_data,
    output logic        f_pop,
    input  logic        fast,          // a new picture every vsync (60 a second)
    input  logic        pause,         // keep the picture on the screen
    input  logic        ext_en,        // (testbench) display ticks from ext_tick
    input  logic        ext_tick,
    output logic [3:0]  vga_r,
    output logic [3:0]  vga_g,
    output logic [3:0]  vga_b,
    output logic        vga_hs,
    output logic        vga_vs,
    output logic [31:0] n_bytes,
    output logic [31:0] n_pics,
    output logic [31:0] n_shown,
    output logic [31:0] n_err,
    output logic [31:0] n_skip,
    output logic [31:0] n_conc,
    output logic [8:0]  seq_w,
    output logic [7:0]  seq_h,
    output logic        busy,          // a picture is being decoded
    // testbench events
    output logic        ev_push,
    output logic [31:0] ev_push_no,
    output logic        ev_done,
    output logic [31:0] ev_done_no,
    output logic [1:0]  ev_done_buf,
    output logic        ev_show,
    output logic [31:0] ev_show_no,
    output logic        dbg_w_en,
    output logic [1:0]  dbg_w_buf,
    output logic [FB_AW-1:0] dbg_w_addr,
    output logic [7:0]  dbg_w_data,
    output logic        dbg_idle       // waiting for bytes in the start-code search, nothing in flight
);
    logic [31:0] win;
    logic [5:0]  nb;
    logic        gap, find, sc_valid, sc_take, searching;
    logic [4:0]  take;
    logic [7:0]  sc_code;
    mp_bits u_bits (
        .clk, .rst_n, .f_valid, .f_data, .f_pop, .win, .nb, .gap, .take, .find,
        .sc_valid, .sc_code, .sc_take, .searching, .n_bytes
    );

    logic        pic_req, pic_gnt, fref_ok, last_ok, prev_ok, pic_end, forget;
    logic [1:0]  pic_type, tgt, fref, bref;
    logic [4:0]  mbw;
    logic [3:0]  mbh;
    logic [5:0]  rate;
    rcmd_t       cmd;
    logic        cmd_valid, cmd_ready, recon_idle, cw_en, cw_sel, clr_en, clr_sel;
    logic [1:0]  cbusy;
    logic [5:0]  cw_pos;
    logic signed [11:0] cw_val;
    mp_vld u_vld (
        .clk, .rst_n, .win, .nb, .gap, .take, .find, .sc_valid, .sc_code, .sc_take,
        .pic_req, .pic_type, .pic_gnt, .fref_ok, .last_ok, .prev_ok, .pic_end, .forget,
        .seq_w, .seq_h, .mbw, .mbh, .seq_rate (rate),
        .cmd, .cmd_valid, .cmd_ready, .cbusy, .recon_idle, .cw_en, .cw_sel, .cw_pos, .cw_val,
        .clr_en, .clr_sel, .n_pics, .n_err, .n_skip, .n_conc, .hdr_active (busy)
    );

    logic        vsync, shown_ok;
    logic [1:0]  shown, dsel;
    logic [8:0]  shown_w;
    logic [7:0]  shown_h;
    mp_bufctl u_ctl (
        .clk, .rst_n, .pic_req, .pic_type, .seq_w, .seq_h, .pic_gnt, .fref_ok, .last_ok, .prev_ok,
        .pic_end, .forget, .tgt, .fref, .bref, .vsync, .rate, .fast, .pause, .ext_en, .ext_tick,
        .shown_ok, .shown, .shown_w, .shown_h, .n_shown,
        .ev_push, .ev_push_no, .ev_done, .ev_done_no, .ev_done_buf, .ev_show, .ev_show_no
    );

    logic [FB_AW-1:0] fa_addr, fb_addr, w_addr, d_addr;
    logic [7:0]       fa_data, fb_data, w_data, d_data;
    logic             w_en;
    mp_recon u_recon (
        .clk, .rst_n, .mbw, .mbh, .cmd, .cmd_valid, .cmd_ready, .cw_en, .cw_sel, .cw_pos, .cw_val,
        .clr_en, .clr_sel, .cbusy, .idle (recon_idle), .fa_addr, .fb_addr, .fa_data, .fb_data,
        .w_en, .w_addr, .w_data
    );
    mp_fbuf u_fbuf (
        .clk, .tgt, .fref, .bref, .fa_addr, .fb_addr, .fa_data, .fb_data, .w_en, .w_addr, .w_data,
        .dsel, .d_addr, .d_data
    );
    mp_disp u_disp (
        .clk, .rst_n, .shown_ok, .shown, .pw (shown_w), .ph (shown_h), .dsel, .d_addr, .d_data,
        .vsync_pulse (vsync), .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs
    );

    assign dbg_w_en   = w_en;
    assign dbg_w_buf  = tgt;
    assign dbg_w_addr = w_addr;
    assign dbg_w_data = w_data;
    assign dbg_idle   = searching && !sc_valid && !f_valid && !busy && recon_idle && !cmd_valid;
endmodule
