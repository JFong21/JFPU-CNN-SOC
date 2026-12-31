// The radar processor (no CPU): chirps in from rd_udp, the range FFT per chirp into the corner-turn
// memory, after the frame's last chirp the Doppler pass into the log map, the detector, the
// targets out (rd_udp) and on the screen.
//
// Frame control. Each chirp done by rd_range counts as received; a chirp number that skips ahead
// counts the skipped ones as lost. Chirp 127 done ends a frame: no chirp is taken (can_load low)
// until the Doppler pass has read the corner-turn memory (0.66 ms), so the PC waits for the
// targets (or ~1 ms) before the next frame. The detector reads the log map while the next frame's
// chirps come in; the next Doppler pass waits for it if it hasn't finished.
// Memories: corner turn 32K x 36 (32 RAMB36), log map 32K x 16 (16, its port B for the screen),
// candidates 32K x 1 (1), targets 256 x 43 (two halves, a frame each).
module rd_core import rd_pkg::*; #(
    parameter int SEC_CYCLES = 50_000_000
)(
    input  logic        clk,
    input  logic        rst_n,
    // from rd_udp
    input  logic        vin_valid,
    input  logic [7:0]  vin_data,
    input  logic        vin_sop,
    input  logic [6:0]  vin_chirp,
    input  logic [15:0] vin_frame,
    output logic        can_load,
    input  cfg_t        cfg,
    // to rd_udp: a frame's targets
    output logic        rep_go,
    output logic        rep_bank,
    output logic [7:0]  rep_n,
    output logic [15:0] rep_frame,
    output logic [15:0] rep_total,
    output logic [31:0] rep_cycles,
    input  logic [7:0]  tl_raddr,
    output det_t        tl_rd,
    // VGA
    output logic [3:0]  vga_r, vga_g, vga_b,
    output logic        vga_hs, vga_vs,
    // counters
    output logic [31:0] n_frames,
    output logic [31:0] n_targets,       // over all frames
    output logic [31:0] n_cut,           // targets found but not listed (over MAXDET)
    output logic [31:0] n_lost,          // chirps
    output logic [31:0] last_cycles,
    output logic [15:0] fps,
    output logic        busy
);
    // ---- range --------------------------------------------------------------------------------------
    logic        r_idle, r_done, ct_we_r;
    logic [6:0]  r_chirp;
    logic [14:0] ct_wa;
    logic [35:0] ct_wd, ct_rd;
    rd_range u_range (
        .clk, .rst_n, .vin_valid, .vin_data, .vin_sop, .vin_chirp, .idle (r_idle), .done (r_done),
        .done_chirp (r_chirp), .ct_we (ct_we_r), .ct_addr (ct_wa), .ct_wd
    );
    logic [15:0] cur_frame;              // the frame number of the chirp being taken
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)                             cur_frame <= '0;
        else if (r_idle && vin_valid && vin_sop) cur_frame <= vin_frame;

    // ---- frame control -------------------------------------------------------------------------------
    logic        d_start, d_busy, d_done, c_start, c_busy, c_done;
    logic        f_req;                  // a frame's chirps are all in, its Doppler pass not started
    logic [6:0]  exp_chirp;
    logic [15:0] f_frame, d_frame;
    logic [31:0] cyc, d_cyc0;
    logic        wbank;
    cfg_t        f_cfg;
    assign can_load = r_idle && !f_req && !d_busy;
    assign d_start  = f_req && !d_busy && !c_busy && !c_start;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            f_req <= 1'b0; exp_chirp <= '0; f_frame <= '0; d_frame <= '0; cyc <= '0; d_cyc0 <= '0;
            n_lost <= '0; f_cfg <= CFG_DEF; c_start <= 1'b0;
        end else begin
            cyc <= cyc + 1'b1;
            c_start <= d_done;
            if (r_done) begin
                if (r_chirp != exp_chirp) n_lost <= n_lost + 32'(7'(r_chirp - exp_chirp));
                exp_chirp <= r_chirp + 1'b1;
                if (r_chirp == 7'd127) begin f_req <= 1'b1; f_frame <= cur_frame; end
            end
            if (d_start) begin
                f_req <= 1'b0; d_frame <= f_frame; d_cyc0 <= cyc; f_cfg <= cfg;
            end
        end
    end

    logic [14:0] ct_ra;
    rd_ram_sp #(.AW (15), .DW (36)) u_ct (
        .clk, .we (ct_we_r), .addr (d_busy ? ct_ra : ct_wa), .wd (ct_wd), .rd (ct_rd)
    );
    logic        lm_we_d, lm_we_c;
    logic [14:0] lm_a_d, lm_a_c, lm_b;
    logic [15:0] lm_wd_d, lm_wd_c, lm_rd_a, lm_rd_b;
    rd_doppler u_dop (
        .clk, .rst_n, .start (d_start), .busy (d_busy), .done (d_done), .ct_addr (ct_ra), .ct_rd,
        .lm_we (lm_we_d), .lm_addr (lm_a_d), .lm_wd (lm_wd_d)
    );
    rd_ram_dp #(.AW (15), .DW (16)) u_lm (
        .clk, .a_we (d_busy ? lm_we_d : lm_we_c), .a_addr (d_busy ? lm_a_d : lm_a_c),
        .a_wd (d_busy ? lm_wd_d : lm_wd_c), .a_rd (lm_rd_a), .b_addr (lm_b), .b_rd (lm_rd_b)
    );

    // ---- detector ------------------------------------------------------------------------------------
    logic        tl_we;
    logic [7:0]  tl_wa;
    det_t        tl_wd;
    logic [15:0] n_det;
    logic [7:0]  n_list;
    logic        top_v [TOPN];
    det_t        top_t [TOPN];
    rd_cfar u_cfar (
        .clk, .rst_n, .start (c_start), .cfg (f_cfg), .bank (wbank), .busy (c_busy), .done (c_done),
        .lm_we (lm_we_c), .lm_addr (lm_a_c), .lm_wd (lm_wd_c), .lm_rd (lm_rd_a),
        .tl_we, .tl_addr (tl_wa), .tl_wd, .n_det, .n_list, .top_v, .top_t
    );
    rd_ram_dp #(.AW (8), .DW (43)) u_tl (
        .clk, .a_we (tl_we), .a_addr (tl_wa), .a_wd (tl_wd), .a_rd (), .b_addr (tl_raddr), .b_rd (tl_rd)
    );

    // ---- a frame done -------------------------------------------------------------------------------
    logic [31:0] sec_cnt;
    logic        tick;
    logic [15:0] fcount;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wbank <= 1'b0; rep_go <= 1'b0; rep_bank <= 1'b0; rep_n <= '0; rep_frame <= '0; rep_total <= '0;
            rep_cycles <= '0; n_frames <= '0; n_targets <= '0; n_cut <= '0; last_cycles <= '0;
            sec_cnt <= '0; tick <= 1'b0; fcount <= '0; fps <= '0;
        end else begin
            rep_go <= 1'b0;
            tick <= 1'b0;
            if (c_done) begin
                rep_go <= 1'b1; rep_bank <= wbank; rep_n <= n_list; rep_frame <= d_frame; rep_total <= n_det;
                rep_cycles <= cyc - d_cyc0; last_cycles <= cyc - d_cyc0;
                wbank <= !wbank;
                n_frames <= n_frames + 1'b1;
                n_targets <= n_targets + 32'(n_det);
                n_cut <= n_cut + 32'(n_det - 16'(n_list));
            end
            if (sec_cnt == 32'(SEC_CYCLES - 1)) begin
                sec_cnt <= '0; tick <= 1'b1; fps <= fcount + (c_done ? 16'd1 : 16'd0); fcount <= '0;
            end else begin
                sec_cnt <= sec_cnt + 1'b1;
                if (c_done) fcount <= fcount + 1'b1;
            end
        end
    end
    assign busy = d_busy || c_busy || c_start;

`ifndef SYNTHESIS
    // the turns (checked in every simulation): the Doppler pass and the detector never share the
    // log map's port, nothing writes the corner-turn memory while the Doppler pass reads it, and a
    // Doppler pass starts only with the range side idle
    always_ff @(posedge clk) if (rst_n) begin
        assert (!(d_busy && c_busy)) else $error("Doppler pass and detector at once");
        assert (!(ct_we_r && d_busy)) else $error("corner-turn write during the Doppler pass");
        assert (!d_start || r_idle) else $error("Doppler pass started with a chirp in the FFT");
        assert (!(can_load && f_req)) else $error("a chirp taken with a frame waiting");
    end
`endif

    // ---- screen -------------------------------------------------------------------------------------
    logic       tw_we, pix_en, t_busy;
    logic [8:0] tw_addr;
    logic [5:0] tw_code;
    logic       t_go;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) t_go <= 1'b0;
        else        t_go <= rep_go || tick;
    rd_text u_text (
        .clk, .rst_n, .go (t_go), .frames (n_frames), .fps, .targets (rep_total), .lost (n_lost),
        .mode_go (f_cfg.go), .notch (f_cfg.notch), .top_v, .top_t, .tw_we, .tw_addr, .tw_code, .busy (t_busy)
    );
    /* verilator lint_off UNUSEDSIGNAL */
    logic t_busy_unused;
    assign t_busy_unused = t_busy;
    /* verilator lint_on UNUSEDSIGNAL */
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) pix_en <= 1'b0;
        else        pix_en <= !pix_en;
    rd_vga u_vga (
        .clk, .rst_n, .pix_en, .dfloor (cfg.dfloor), .dshift (cfg.dshift), .lm_addr (lm_b), .lm_rd (lm_rd_b),
        .tw_we, .tw_addr, .tw_code, .vga_r, .vga_g, .vga_b, .vga_hs, .vga_vs
    );
endmodule
