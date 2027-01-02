// The talking keyboard, everything but the pins: keys (USB keyboard through the board's PS/2 emulation,
// or the USB-UART) -> line editor -> front end (words -> phonemes) -> frame engine (durations, pitch,
// smoothed targets) -> coefficient engine -> sample engine -> x3 -> delta-sigma audio out; and the screen.
//
//   sw[0]    word mode: each word is spoken when it ends (else: a sentence at a time, on . ! ? Enter)
//   sw[1]    spell mode: each letter/digit key says its name
//   sw[3:2]  speed: 00 normal, 01 slower, 10 slowest, 11 faster     sw[5:4] pitch: 125 / 100 / 160 / 200 Hz
//   led[0]   speaking   led[1] a key arrived   led[2] a UART byte arrived   led[3] a sample saturated
//   led[4]   a key was lost (the editor's output was full)   led[15:8] phrase ring fill / 2
module tt_core import tt_pkg::*; #(
    parameter int UART_DIV = 868
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        ps2_clk,
    input  logic        ps2_dat,
    input  logic        uart_rx,
    input  logic [15:0] sw,
    output logic [15:0] led,
    output logic        aud,
    output logic [3:0]  vga_r,
    output logic [3:0]  vga_g,
    output logic [3:0]  vga_b,
    output logic        vga_hs,
    output logic        vga_vs,
    // (tests)
    output logic        px_de,
    output logic [9:0]  px_x,
    output logic [9:0]  px_y,
    output logic signed [15:0] smp,
    output logic        smp_v,
    output logic        tick,
    output logic signed [15:0] s48,
    output logic        fdone,
    output logic        ph_new,
    output logic        abort
);
    wire       word  = sw[0];
    wire       spell = sw[1];
    wire [3:0] spd   = (sw[3:2] == 2'd0) ? 4'd8 : (sw[3:2] == 2'd1) ? 4'd10 : (sw[3:2] == 2'd2) ? 4'd12 : 4'd6;
    wire [7:0] f0top = (sw[5:4] == 2'd0) ? 8'd125 : (sw[5:4] == 2'd1) ? 8'd100 : (sw[5:4] == 2'd2) ? 8'd160 : 8'd200;

    // ---- keys ----------------------------------------------------------------------------------
    logic       b_v, b_err, k_v, u_v, key_v;
    logic [7:0] b_d, k_d, u_d, key;
    logic       kh_v;                       // a keyboard key held while a UART byte goes first
    logic [7:0] kh_d;
    sy_ps2 u_ps2 (.clk, .rst_n, .ps2_clk, .ps2_dat, .byte_v (b_v), .byte_d (b_d), .err (b_err));
    tt_kbd u_kbd (.clk, .rst_n, .byte_v (b_v), .byte_d (b_d), .err (b_err), .key_v (k_v), .key (k_d));
    tt_uart_rx #(.DIV (UART_DIV)) u_rx (.clk, .rst_n, .rx (uart_rx), .v (u_v), .d (u_d));
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            kh_v <= 1'b0; kh_d <= '0; key_v <= 1'b0; key <= '0;
        end else begin
            key_v <= 1'b0;
            if (u_v) begin
                key_v <= 1'b1; key <= u_d;
                if (k_v) begin kh_v <= 1'b1; kh_d <= k_d; end
            end else if (kh_v) begin
                key_v <= 1'b1; key <= kh_d; kh_v <= k_v; kh_d <= k_d;
            end else if (k_v) begin
                key_v <= 1'b1; key <= k_d;
            end
        end
    end

    // ---- editor, front end, frame engine -------------------------------------------------------
    logic       o_v, o_take, c_v, c_rdy;
    logic [7:0] o_d, c_ch, lost;
    logic [1:0] c_op;
    tt_edit u_edit (.clk, .rst_n, .key_v, .key, .word, .spell, .abort, .o_v, .o_d, .o_take, .c_v, .c_op,
                    .c_ch, .c_rdy, .lost);

    logic        q_v, q_pop, rel, w_v, w_src, busy, abq, fstep, fstart;
    logic [8:0]  q_start, ra, ra2, ph_base;
    logic [7:0]  q_len, rel_len, ph_n, pi;
    logic [1:0]  q_bt;
    logic [10:0] rd, rd2;
    logic [15:0] n_words, n_rules, sat_cnt;
    logic [7:0]  late;
    tt_frame_t   fr;
    tt_front u_front (.clk, .rst_n, .in_v (o_v), .in_d (o_d), .in_take (o_take), .abort, .pros_busy (busy),
                      .pros_abq (abq), .ra, .rd, .ra2, .rd2, .q_v, .q_start, .q_len, .q_bt, .q_pop, .rel, .rel_len,
                      .w_v, .w_src, .n_words, .n_rules);
    tt_prosody u_pros (.clk, .rst_n, .fstep, .abort, .spd, .f0top, .q_v, .q_start, .q_len, .q_bt, .q_pop, .ra,
                       .rd, .rel, .rel_len, .fdone, .fr, .busy, .ph_base, .ph_n, .pi, .ph_new, .abq);

    // ---- synthesizer and the audio out ---------------------------------------------------------
    logic ds_stb;
    tt_synth u_synth (.clk, .rst_n, .fstep, .fdone, .fr, .smp, .smp_v, .tick, .s48, .ds_stb, .fstart,
                      .sat_cnt, .late);
    /* verilator lint_off PINCONNECTEMPTY */
    sy_out u_out (.clk, .rst_n, .tick, .ds_stb, .smp (s48), .aud, .x_dbg ());
    /* verilator lint_on PINCONNECTEMPTY */

    // ---- screen ----------------------------------------------------------------------------------
    logic [10:0] va, hl_lo, hl_hi;
    logic [9:0]  vq;
    tt_con u_con (.clk, .rst_n, .c_v, .c_op, .c_ch, .c_rdy, .ph_new, .ph_base, .ph_n, .busy, .pi, .ra2, .rd2,
                  .stat_go (fstart), .word, .spell, .spd, .f0top, .n_words, .n_rules, .va, .vq, .hl_lo, .hl_hi);
    // a chart column per frame (ui.chart_col)
    logic [27:0] cw_d;
    always_comb begin
        logic [8:0] f0;
        logic [4:0] p;
        f0   = fr.f0[12:4];
        p    = (f0 < 9'd70) ? 5'd0 : (f0 - 9'd70 > 9'd127) ? 5'd31 : 5'((f0 - 9'd70) >> 2);
        cw_d = {(fr.av != 0 || fr.af != 0 || fr.ah != 0), fr.av != 0, fr.f1[11:5], fr.f2[11:5], fr.f3[11:5], p};
    end
    tt_vga u_vga (.clk, .rst_n, .va, .vq, .hl_lo, .hl_hi, .cw_en (fdone), .cw_d, .vga_r, .vga_g, .vga_b,
                  .vga_hs, .vga_vs, .px_de, .px_x, .px_y);

    // ---- LEDs ----------------------------------------------------------------------------------
    logic k_seen, u_seen;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            k_seen <= 1'b0; u_seen <= 1'b0;
        end else begin
            if (k_v) k_seen <= ~k_seen;
            if (u_v) u_seen <= ~u_seen;
        end
    end
    assign led = {u_front.used[9:2], 3'b000, lost != 8'd0, sat_cnt != 16'd0, u_seen, k_seen, busy};
    wire unused = &{1'b0, w_v, w_src, late, ph_base};
endmodule
