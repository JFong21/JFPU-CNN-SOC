// The song recognizer without its network stack: the microphone path, the source switch, the
// engine, the title memory, the text writer and the VGA picture.
//
//   microphone  pdm_rx (PDM clock 1.5625 MHz at 50 MHz) -> cic_decim /16 -> fir_dc /4 (both mics,
//               beamformer/'s, 2-mic build) -> channel mic_ch -> si_dec3 -> 8.14 kHz samples;
//               clips of 256 (win + 1) samples (win frames), cut one after another
//   network     samples, cuts and library writes from si_udp (in_*, cut_*, lw_*)
// mic_sel picks the source; changing it cuts the clip under way without a result. Samples of the
// source not picked are dropped; microphone samples that find the ring full are counted (n_over).
module si_core import si_pkg::*; #(
    parameter TW_INIT   = "sp_twiddle.hex",
    parameter COEF_INIT = "fir_coef.hex"
)(
    input  logic               clk,
    input  logic               rst_n,
    input  logic               pix_en,
    input  logic               mic_sel,
    input  logic               mic_ch,
    output logic               pdm_clk,
    input  logic               pdm_dat,
    input  cfg_t               cfg,
    input  logic               u_in_v,
    input  logic signed [15:0] u_in_x,
    output logic               u_in_rdy,
    input  logic               u_cut_v,
    input  logic               u_cut_rep,
    input  logic [15:0]        u_cut_seq,
    output logic               u_cut_rdy,
    input  logic               lw_we,
    input  logic [1:0]         lw_region,
    input  logic [15:0]        lw_addr,
    input  logic [22:0]        lw_data,
    output logic               res_v,
    output logic               res_rep,
    output logic [15:0]        res_seq,
    output res_t               res,
    output logic [3:0]         vga_r, vga_g, vga_b,
    output logic               vga_hs, vga_vs,
    output logic [15:0]        level,        // the loudest microphone sample of the last 256
    output logic [31:0]        n_mic,
    output logic [31:0]        n_over,
    output logic [31:0]        n_clips,
    output logic [31:0]        n_match,
    output logic [31:0]        n_frames,
    output logic [31:0]        n_pairs,
    output logic               busy
);
    // ---- microphone -------------------------------------------------------------------------------
    logic                    p_stb, c_stb, f_v, d_v;
    logic [1:0]              p_bits;
    logic signed [17:0]      c_out [2];
    logic                    f_ch;
    logic signed [15:0]      f_y, d_y;
    pdm_rx u_pdm (.clk, .rst_n, .pdm_clk, .pdm_dat (pdm_dat), .stb (p_stb), .bits (p_bits));
    cic_decim u_cic (.clk, .rst_n, .in_stb (p_stb), .in_bits (p_bits), .out_stb (c_stb), .out (c_out));
    fir_dc #(.COEF_INIT (COEF_INIT)) u_fir (.clk, .rst_n, .in_stb (c_stb), .in (c_out), .out_v (f_v),
                                           .out_ch (f_ch), .out_y (f_y));
    si_dec3 u_dec (.clk, .rst_n, .in_v (f_v && f_ch == mic_ch), .in_x (f_y), .out_v (d_v), .out_y (d_y));

    // ---- source switch and microphone clips ---------------------------------------------------------
    logic        e_in_v, e_in_rdy, e_cut_v, e_cut_rep, e_cut_mic, e_cut_rdy;
    logic signed [15:0] e_in_x;
    logic [15:0] e_cut_seq;
    logic        sel_q, sw_pend;
    logic [21:0] mcnt, mlen;
    always_comb begin
        e_in_v    = mic_sel ? d_v : u_in_v;
        e_in_x    = mic_sel ? d_y : u_in_x;
        u_in_rdy  = !mic_sel && e_in_rdy;
        u_cut_rdy = !mic_sel && e_cut_rdy && !sw_pend;
        e_cut_v   = sw_pend ? e_cut_rdy : mic_sel ? (mcnt == mlen && mlen != '0 && e_cut_rdy) : u_cut_v;
        e_cut_rep = !sw_pend && !mic_sel && u_cut_rep;
        e_cut_mic = !sw_pend && mic_sel;
        e_cut_seq = u_cut_seq;
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sel_q <= 1'b0; sw_pend <= 1'b0; mcnt <= '0; mlen <= '0; n_mic <= '0; n_over <= '0; level <= '0;
        end else begin
            sel_q <= mic_sel;
            if (sel_q != mic_sel) begin sw_pend <= 1'b1; mcnt <= '0; end
            else if (sw_pend && e_cut_rdy) sw_pend <= 1'b0;
            if (mic_sel && !sw_pend && sel_q == mic_sel) begin
                if (e_cut_v) mcnt <= '0;
                else if (d_v) begin
                    if (mcnt == '0) mlen <= 22'({cfg.win, 8'd0}) + 22'd256;   // 256 (win + 1)
                    mcnt <= mcnt + 1'b1;
                end
            end
            if (d_v && mic_sel) begin
                n_mic <= n_mic + 1'b1;
                if (!e_in_rdy) n_over <= n_over + 1'b1;
            end
        end
    end
    // level meter: the loudest sample of each 256
    logic [7:0]  lcnt;
    logic [15:0] lpk;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin lcnt <= '0; lpk <= '0; end
        else if (d_v) begin
            automatic logic [15:0] a = d_y[15] ? 16'(-d_y) : 16'(d_y);
            automatic logic [15:0] m = (a > lpk) ? a : lpk;
            lcnt <= lcnt + 1'b1;
            if (&lcnt) begin level <= m; lpk <= '0; end
            else lpk <= m;
        end
    end

    // ---- engine ------------------------------------------------------------------------------------
    logic        sp_we, frame_v, res_any;
    logic [16:0] sp_wa;
    logic [3:0]  sp_wd;
    logic [8:0]  dcol;
    logic [7:0]  bars [SI_SONGS];
    logic [12:0] t;
    cfg_t        ccfg;
    si_engine #(.TW_INIT (TW_INIT)) u_eng (
        .clk, .rst_n, .cfg_in (cfg), .in_v (e_in_v), .in_x (e_in_x), .in_rdy (e_in_rdy),
        .cut_v (e_cut_v), .cut_rep (e_cut_rep), .cut_mic (e_cut_mic), .cut_seq (e_cut_seq), .cut_rdy (e_cut_rdy),
        .lw_we, .lw_region, .lw_addr, .lw_data, .dsp_we (sp_we), .dsp_wa (sp_wa), .dsp_wd (sp_wd), .dcol,
        .res_v, .res_rep, .res_seq, .res, .res_any, .bars, .frame_v, .t, .ccfg, .n_clips, .n_match, .n_frames,
        .n_pairs, .busy);

    // ---- titles, text, picture ---------------------------------------------------------------------
    logic [8:0] ti_addr;
    logic [5:0] ti_q;
    sp_ram #(.AW (9), .DW (6)) u_titles (
        .clk, .we (lw_we && lw_region == 2'd2), .wa (lw_addr[8:0]), .wd (lw_data[5:0]), .re (1'b1),
        .ra (ti_addr), .rq (ti_q));
    logic       tw_we, tx_busy;
    logic [7:0] tw_addr, tw_data;
    si_text u_text (
        .clk, .rst_n, .ev_live (frame_v || sel_q != mic_sel), .ev_res (res_v), .mic (mic_sel), .frame (t),
        .nsongs (ccfg.nsongs), .res, .ti_addr, .ti_q, .tw_we, .tw_addr, .tw_data, .busy (tx_busy));
    si_vga u_vga (
        .clk, .rst_n, .pix_en, .sp_we, .sp_wa, .sp_wd, .dcol, .bars, .ok_v (res_any && res.match), .ok_s (res.s1),
        .tw_we, .tw_addr, .tw_data, .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs);
endmodule
