// The LDPC decoder chip without its network: codeword bytes in (from ld_udp), the pictures on VGA
// and the counters out. ldpc/board/nexys_a7_ld_top.sv puts netstack and ld_udp in front.
//
//   ld_in  -> bank lp of ld_dec's APP memory (two banks: one loads while the other decodes)
//   ld_dec -> unloads the information bits into slot up of ld_out (two slots)
//   ld_out -> the pictures (ld_fbuf) or the test counters
//   ld_vga -> the screen
// ld_ctl hands the banks and slots round in turn.
module ld_core import ld_pkg::*; #(
    parameter int SEC_CYCLES = 50_000_000    // one second (the per-second counters)
)(
    input  logic        clk,
    input  logic        rst_n,
    // from ld_udp
    output logic        can_load,
    input  logic        vin_valid,
    input  logic [7:0]  vin_data,
    input  logic        vin_sop,
    input  logic [1:0]  vin_rate,
    input  logic [6:0]  vin_maxit,
    input  logic        vin_test,
    input  logic [15:0] vin_cw,
    input  logic [15:0] vin_seq,
    input  logic [31:0] n_bad,
    // VGA
    output logic [3:0]  vga_r, vga_g, vga_b,
    output logic        vga_hs, vga_vs,
    // counters
    output logic [31:0] n_cw, n_unconv, n_iters, n_fixed, n_tcw, n_raw_err, n_dec_err, n_cw_err,
    output logic [39:0] n_tbits,
    output logic [19:0] last_cycles,
    output logic [15:0] cw_sec,
    output logic        busy,
    // (tests: each codeword decoded)
    output logic        dbg_done,
    output logic [6:0]  dbg_iters,
    output logic        dbg_conv
);
    // ---- buffers' turns ---------------------------------------------------------------------------
    logic lp, dp, up, op, load_done, start, taken, dec_done, out_go, out_done;
    ld_ctl u_ctl (.clk, .rst_n, .can_load, .lp, .load_start (vin_valid && vin_sop), .load_done, .start, .dp, .taken, .dec_done, .up,
                  .out_go, .op, .out_done);

    // ---- the header of each bank's codeword ------------------------------------------------------------
    logic [1:0]  b_rate [2];
    logic [6:0]  b_maxit [2];
    logic        b_test [2];
    logic [15:0] b_cw [2], b_seq [2];
    always_ff @(posedge clk) if (vin_valid && vin_sop) begin
        b_rate[lp] <= vin_rate; b_maxit[lp] <= vin_maxit; b_test[lp] <= vin_test;
        b_cw[lp] <= vin_cw; b_seq[lp] <= vin_seq;
    end

    // ---- loader and decoder ------------------------------------------------------------------------
    logic            lw_en;
    logic [4:0]      lw_col;
    logic [Z*AB-1:0] lw_app;
    logic [Z-1:0]    lw_raw;
    ld_in u_in (.clk, .rst_n, .vin_valid, .vin_data, .vin_sop, .lw_en, .lw_col, .lw_app, .lw_raw,
                .done (load_done));
    logic            uo_we, d_conv;
    /* verilator lint_off UNUSEDSIGNAL */
    logic            d_bank;              // (always dp: ld_ctl keeps the turns)
    /* verilator lint_on UNUSEDSIGNAL */
    logic [4:0]      uo_col;
    logic [Z-1:0]    uo_dec, uo_raw;
    logic [6:0]      d_iters;
    logic [19:0]     d_cycles;
    ld_dec u_dec (.clk, .rst_n, .start, .s_bank (dp), .s_rate (b_rate[dp]), .s_maxit (b_maxit[dp]), .taken,
                  .lw_en, .lw_bank (lp), .lw_col, .lw_app, .lw_raw,
                  .uo_we, .uo_col, .uo_dec, .uo_raw, .done (dec_done), .d_bank, .d_iters, .d_conv, .d_cycles,
                  .busy);
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) last_cycles <= '0;
        else if (dec_done) last_cycles <= d_cycles;
    assign dbg_done = dec_done; assign dbg_iters = d_iters; assign dbg_conv = d_conv;

    // ---- output ------------------------------------------------------------------------------------
    logic        pw_en, pw_half;
    logic [16:0] pw_pix;
    logic [5:0]  pw_raw, pw_dec;
    logic [1:0]  last_rate;
    ld_out u_out (.clk, .rst_n, .uo_we, .up, .uo_col, .uo_dec, .uo_raw,
                  .sm_we (dec_done), .sm_rate (b_rate[dp]), .sm_test (b_test[dp]), .sm_cw (b_cw[dp]),
                  .sm_seq (b_seq[dp]), .sm_iters (d_iters), .sm_conv (d_conv),
                  .go (out_go), .op, .done (out_done), .pw_en, .pw_pix, .pw_half, .pw_raw, .pw_dec,
                  .n_cw, .n_unconv, .n_iters, .n_fixed, .n_tcw, .n_tbits, .n_raw_err, .n_dec_err, .n_cw_err,
                  .last_rate);
    logic [16:0] rd_pix;
    logic [11:0] rd_raw, rd_dec;
    ld_fbuf u_fb (.clk, .pw_en, .pw_pix, .pw_half, .pw_raw, .pw_dec, .rd_pix, .rd_raw, .rd_dec);

    // ---- per second: codewords, and iterations per codeword (tenths, a serial divider) ---------------
    localparam int SW_ = $clog2(SEC_CYCLES + 1);
    logic [SW_-1:0] sec;
    logic [31:0]    c0, i0;
    logic [31:0]    num;
    logic [31:0]    den;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [31:0]    quo;                  // (the top bits: the shown average is 16 bits)
    logic [32:0]    rem;
    /* verilator lint_on UNUSEDSIGNAL */
    logic [5:0]     dstep;
    logic [15:0]    avg10;
    logic [6:0]     maxit_shown;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sec <= '0; c0 <= '0; i0 <= '0; cw_sec <= '0; num <= '0; den <= '0; rem <= '0; quo <= '0; dstep <= '0;
            avg10 <= '0; maxit_shown <= '0;
        end else begin
            if (sec == SW_'(SEC_CYCLES - 1)) begin
                sec <= '0; c0 <= n_cw; i0 <= n_iters;
                cw_sec <= 16'(n_cw - c0);
                num <= (n_iters - i0) * 32'd10; den <= n_cw - c0; rem <= '0; quo <= '0; dstep <= 6'd32;
            end else sec <= sec + 1'b1;
            if (dstep != '0) begin
                automatic logic [32:0] r2 = {rem[31:0], num[31]};
                num <= {num[30:0], 1'b0};
                if (r2 >= {1'b0, den}) begin rem <= r2 - {1'b0, den}; quo <= {quo[30:0], 1'b1}; end
                else begin rem <= r2; quo <= {quo[30:0], 1'b0}; end
                dstep <= dstep - 1'b1;
                if (dstep == 6'd1) avg10 <= (den == '0) ? 16'd0 : 16'({quo[30:0], r2 >= {1'b0, den}});
            end
            if (vin_valid && vin_sop) maxit_shown <= vin_maxit;
        end
    end

    // ---- screen ------------------------------------------------------------------------------------
    logic pix_en;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) pix_en <= 1'b0;
        else        pix_en <= !pix_en;
    ld_vga u_vga (.clk, .rst_n, .pix_en, .rd_pix, .rd_raw, .rd_dec, .rate (last_rate),
                  .v_cw (40'(n_cw)), .v_cws (40'(cw_sec)), .v_avg (40'(avg10)), .v_maxit (40'(maxit_shown)),
                  .v_unconv (40'(n_unconv)), .v_fixed (40'(n_fixed)), .v_tbits (n_tbits), .v_raw (40'(n_raw_err)),
                  .v_dec (40'(n_dec_err)), .v_cwerr (40'(n_cw_err)), .v_bad (40'(n_bad)),
                  .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs);
endmodule
