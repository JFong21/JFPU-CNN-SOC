// The CT scanner (no CPU): views in from ct_udp -> ct_in (line integrals into the pair buffer, the
// sinogram row) -> ct_filt (the ramp filter, two views an FFT) -> ct_bp (backprojection into the
// image, the display) -> the screen (ct_vga, ct_text); a scan's done reply and the image read back
// go out through ct_udp.
//
// Memories: pair buffer 2 x (512 x 18) (two banks of a pair), sinogram 64K x 4 (VGA port), and in
// ct_bp the lanes' buffers 32 x (512 x 36), the accumulator 4096 x 432, the display 4096 x 64; in
// ct_filt the reorder memory 512 x 50 and the two FFTs' delay lines.
// The display settings in force are the host's ('C') or a preset (SW[9:8]); when they change the
// display is drawn again.
module ct_core import ct_pkg::*; #(
    parameter int SEC_CYCLES = 50_000_000
)(
    input  logic          clk,
    input  logic          rst_n,
    input  logic [31:0]   now,
    input  cfg_t          cfg,
    input  logic [1:0]    preset,        // SW[9:8]
    // from ct_udp
    input  logic          hdr_v,
    input  vhdr_t         hdr,
    output logic          go,
    input  logic          vin_valid,
    input  logic [7:0]    vin_data,
    // reading the image back
    input  logic          rb_req,
    output logic          rb_gnt,
    input  logic [15:0]   rb_addr,
    output logic signed [WA-1:0] rb_data,
    // a scan done
    output logic          done_v,
    output logic [15:0]   done_scan,
    output logic [15:0]   done_k,
    output logic [31:0]   done_cyc,
    output logic [31:0]   done_ip,
    output logic [15:0]   done_port,
    // VGA
    output logic [3:0]    vga_r, vga_g, vga_b,
    output logic          vga_hs, vga_vs,
    // counters
    output logic [31:0]   n_views,
    output logic [31:0]   n_air,
    output logic [31:0]   n_lost,
    output logic [31:0]   n_pairs,
    output logic [31:0]   n_scans,
    output logic [31:0]   last_cycles,
    output logic [15:0]   sps,
    output logic [11:0]   k,
    output logic          busy
);
    // ---- the display settings in force ---------------------------------------------------------------
`include "ct_tables.svh"
    logic [15:0]        e_g, e_w;
    logic signed [15:0] e_o, e_l;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin e_g <= CFG_DEF.g; e_o <= CFG_DEF.o; e_w <= CFG_DEF.w; e_l <= CFG_DEF.l; end
        else if (preset != 2'd0) {e_g, e_o, e_w, e_l} <= ct_preset(preset);
        else begin e_g <= cfg.g; e_o <= cfg.o; e_w <= cfg.w; e_l <= cfg.l; end
    end
    logic [15:0]        q_g;
    logic signed [15:0] q_o;
    logic               redisp;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin q_g <= CFG_DEF.g; q_o <= CFG_DEF.o; redisp <= 1'b0; end
        else begin
            q_g <= e_g; q_o <= e_o;
            redisp <= q_g != e_g || q_o != e_o;
        end
    end

    // ---- views in ------------------------------------------------------------------------------------
    logic        pb_we_re, pb_we_im, free_v, free_b, sg_we, in_idle;
    logic [8:0]  pb_wa, pb_ra;
    logic [17:0] pb_wd, pb_rd_re, pb_rd_im;
    logic [1:0]  full;
    pair_t       meta [2];
    logic [15:0] sg_wa, sg_ra;
    logic [3:0]  sg_wd, sg_rd;
    ct_in u_in (
        .clk, .rst_n, .now, .cfg, .hdr_v, .hdr, .go, .vin_valid, .vin_data,
        .pb_we_re, .pb_we_im, .pb_wa, .pb_wd, .full, .meta, .free_v, .free_b,
        .sg_we, .sg_wa, .sg_wd, .n_views, .n_air, .n_lost, .idle (in_idle)
    );
    ct_ram_sdp #(.AW (9), .DW (18)) u_pb_re (.clk, .we (pb_we_re), .wa (pb_wa), .wd (pb_wd), .ra (pb_ra), .rd (pb_rd_re));
    ct_ram_sdp #(.AW (9), .DW (18)) u_pb_im (.clk, .we (pb_we_im), .wa (pb_wa), .wd (pb_wd), .ra (pb_ra), .rd (pb_rd_im));
    ct_ram_sdp #(.AW (16), .DW (4), .INIT (1'b1)) u_sino (
        .clk, .we (sg_we), .wa (sg_wa), .wd (sg_wd), .ra (sg_ra), .rd (sg_rd)
    );

    // ---- the filter ------------------------------------------------------------------------------------
    logic [1:0]  lw_we, lfull;
    logic [8:0]  lw_wa;
    logic [17:0] lw_wd_a, lw_wd_b;
    pair_t       lmeta [2];
    logic        lfree_v, lfree_b, f_busy;
    ct_filt u_filt (
        .clk, .rst_n, .filt (cfg.filt), .full, .meta, .free_v, .free_b, .pb_ra, .pb_rd_re, .pb_rd_im,
        .lw_we, .lw_wa, .lw_wd_a, .lw_wd_b, .lfull, .lmeta, .lfree_v, .lfree_b, .busy (f_busy)
    );

    // ---- backprojection ----------------------------------------------------------------------------------
    logic [11:0] dv_ra;
    logic [63:0] dv_rd;
    logic        b_busy;
    /* verilator lint_off UNUSEDSIGNAL */
    logic        pass_done;
    /* verilator lint_on UNUSEDSIGNAL */
    ct_bp u_bp (
        .clk, .rst_n, .now, .G (e_g), .O (e_o), .redisp,
        .lw_we, .lw_wa, .lw_wd_a, .lw_wd_b, .lfull, .lmeta, .lfree_v, .lfree_b,
        .dv_ra, .dv_rd, .rb_req, .rb_gnt, .rb_addr, .rb_data,
        .done_v, .done_scan, .done_k, .done_cyc, .done_ip, .done_port, .k, .pass_done,
        .n_pairs, .n_scans, .busy (b_busy)
    );
    assign busy = !in_idle || full != 2'b00 || f_busy || lfull != 2'b00 || b_busy;

    // ---- counters ----------------------------------------------------------------------------------------
    localparam int SW_ = $clog2(SEC_CYCLES + 1);
    logic [SW_-1:0] sec;
    logic [15:0]    sps_n;
    logic [15:0]    cur_scan;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sec <= '0; sps_n <= '0; sps <= '0; last_cycles <= '0; cur_scan <= '0;
        end else begin
            if (sec == SW_'(SEC_CYCLES - 1)) begin
                sec <= '0; sps <= sps_n + 16'(done_v); sps_n <= '0;
            end else begin
                sec <= sec + 1'b1;
                if (done_v) sps_n <= sps_n + 1'b1;
            end
            if (done_v) last_cycles <= done_cyc;
            if (go && !hdr.flags[2]) cur_scan <= hdr.scan;
        end
    end

    // ---- the screen --------------------------------------------------------------------------------------
    logic       pix_en;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) pix_en <= 1'b0;
        else        pix_en <= !pix_en;
    logic       tw_we;
    logic [7:0] tw_addr;
    logic [5:0] tw_code;
    ct_text u_text (
        .clk, .rst_n, .scan (cur_scan), .views (k), .scans (n_scans), .sps, .lost (n_lost), .filt (cfg.filt),
        .win (e_w), .lev (e_l), .air (n_air), .tw_we, .tw_addr, .tw_code
    );
    ct_vga u_vga (
        .clk, .rst_n, .pix_en, .sg_ra, .sg_rd, .dv_ra, .dv_rd, .tw_we, .tw_addr, .tw_code,
        .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs
    );
endmodule
