// The song recognizer's engine: the sample ring, one frame at a time through si_front, si_pair and
// si_match, the decision at the end of each clip, and the clear before the next (si_model.Engine).
//
// Samples come in (in_v/in_x, in_rdy = room in the 1024-sample ring) from the network or the
// microphone. A cut (cut_v when cut_rdy) ends the clip after the samples already in: frames keep
// being made while 512 samples of the clip are left from rp (a frame every 256), then the decision,
// then the clear (65,536 clocks) and the next clip starts at the cut. The configuration is taken at
// each clear; every frame's column goes into the spectrogram memory (port A of dsp_*) at dcol, and
// the frame's peaks are marked (15) in the column PT frames back.
//
// Decision: s1 = the song with the most votes (lowest number on a tie), s2 the best of the rest;
// a match when c1 >= minv and c1 >= c2 + margin.
module si_engine import si_pkg::*; #(
    parameter TW_INIT = "sp_twiddle.hex"
)(
    input  logic               clk,
    input  logic               rst_n,
    input  cfg_t               cfg_in,
    input  logic               in_v,
    input  logic signed [15:0] in_x,
    output logic               in_rdy,
    input  logic               cut_v,
    input  logic               cut_rep,      // answer with the result
    input  logic               cut_mic,      // the clip came from the microphone
    input  logic [15:0]        cut_seq,
    output logic               cut_rdy,
    input  logic               lw_we,        // library writes (regions 0, 1)
    input  logic [1:0]         lw_region,
    input  logic [15:0]        lw_addr,
    input  logic [22:0]        lw_data,
    // the spectrogram memory's write port
    output logic               dsp_we,
    output logic [16:0]        dsp_wa,
    output logic [3:0]         dsp_wd,
    output logic [8:0]         dcol,         // the column the next frame goes to
    // results
    output logic               res_v,        // a clip's result is ready in res (one clock)
    output logic               res_rep,
    output logic [15:0]        res_seq,
    output res_t               res,
    output logic               res_any,      // a result has been made since reset
    output logic [7:0]         bars [SI_SONGS],
    output logic               frame_v,      // a frame is done (and after each clear)
    output logic [12:0]        t,            // frames in the current clip
    output cfg_t               ccfg,         // the clip's configuration
    output logic [31:0]        n_clips,
    output logic [31:0]        n_match,
    output logic [31:0]        n_frames,
    output logic [31:0]        n_pairs,
    output logic               busy          // not waiting for samples
);
    localparam int PT = SI_PT;

    // ---- sample ring ----------------------------------------------------------------------------
    logic [10:0]        wp, rp, bnd;
    logic               bnd_v, bnd_rep, bnd_mic;
    logic [15:0]        bnd_seq;
    logic [9:0]         ring_ra;
    logic signed [15:0] ring_q;
    wire  [10:0]        fill  = wp - rp;
    wire  [10:0]        left  = bnd - rp;
    assign in_rdy  = fill[10] == 1'b0;           // < 1024
    assign cut_rdy = !bnd_v;
    sp_ram #(.AW (10), .DW (16)) u_ring (
        .clk, .we (in_v && in_rdy), .wa (wp[9:0]), .wd (in_x), .re (1'b1), .ra (ring_ra), .rq (ring_q));
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wp <= '0; bnd <= '0; bnd_v <= 1'b0; bnd_rep <= 1'b0; bnd_mic <= 1'b0; bnd_seq <= '0;
        end else begin
            if (in_v && in_rdy) wp <= wp + 1'b1;
            if (cut_v && cut_rdy) begin
                bnd_v <= 1'b1; bnd <= wp; bnd_rep <= cut_rep; bnd_mic <= cut_mic; bnd_seq <= cut_seq;
            end
            if (st == E_RES) bnd_v <= 1'b0;
        end
    end

    // ---- blocks ------------------------------------------------------------------------------------
    typedef enum logic [3:0] {E_RST, E_CLR, E_IDLE, E_FR, E_MK, E_PR, E_NX, E_WAIT, E_DEC1, E_DEC1B, E_DEC2, E_RES} st_t;
    st_t st;
    logic        f_go, f_done, do_pk, f_dw_we;
    logic [7:0]  f_dw_bin;
    logic [3:0]  f_dw_pix;
    logic [1:0]  pk_n;
    logic [7:0]  pk_b [SI_K];
    si_front #(.TW_INIT (TW_INIT)) u_front (
        .clk, .rst_n, .go (f_go), .t, .rp (rp[9:0]), .do_pk, .thr (ccfg.thr), .dfloor (ccfg.dfloor),
        .dshift (ccfg.dshift), .ring_ra, .ring_q, .dw_we (f_dw_we), .dw_bin (f_dw_bin), .dw_pix (f_dw_pix),
        .done (f_done), .pk_n, .pk_b);
    logic               pr_go, pr_done, pv, prdy, m_clr, m_busy;
    logic [SI_KEYB-1:0] pkey;
    logic [12:0]        pt1;
    logic [7:0]         best_c [SI_SONGS];
    logic [OBW-1:0]     best_b [SI_SONGS];
    logic [31:0]        hits, votes;
    si_pair u_pair (
        .clk, .rst_n, .clr (m_clr), .go (pr_go), .c (t - 13'(PT)), .n (pk_n), .b (pk_b), .done (pr_done),
        .p_v (pv), .p_rdy (prdy), .p_key (pkey), .p_t1 (pt1));
    si_match u_match (
        .clk, .rst_n, .p_v (pv), .p_rdy (prdy), .p_key (pkey), .p_t1 (pt1), .clr (m_clr), .busy (m_busy),
        .lw_we, .lw_region, .lw_addr, .lw_data, .best_c, .best_b, .hits, .votes);

    // ---- sequencing ----------------------------------------------------------------------------------
    logic [1:0]  mk;
    logic [4:0]  si;
    logic [4:0]  s1, s2;
    logic [7:0]  c1, c2;
    logic [15:0] c_peaks, c_pairs;
    logic [31:0] c_cyc;
    wire  [8:0]  colc = (dcol >= 9'(PT)) ? dcol - 9'(PT) : dcol + 9'(SI_NCOL - PT);
    assign do_pk = t >= 13'(2 * PT);
    assign busy  = st != E_IDLE;

    always_comb begin
        f_go   = st == E_IDLE && !(bnd_v && left < 11'd512) && (bnd_v ? left >= 11'd512 : fill >= 11'd512);
        pr_go  = st == E_PR && mk == 2'd0;
        m_clr  = st == E_RST;
        dsp_we = f_dw_we || (st == E_MK && mk != 2'd0);
        dsp_wa = {dcol, f_dw_bin};
        dsp_wd = f_dw_pix;
        if (st == E_MK) begin
            dsp_wa = {colc, pk_b[mk - 2'd1]};
            dsp_wd = 4'd15;
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= E_RST; t <= '0; rp <= '0; dcol <= '0; mk <= '0; si <= '0; s1 <= '0; s2 <= '0; c1 <= '0; c2 <= '0;
            c_peaks <= '0; c_pairs <= '0; c_cyc <= '0; ccfg <= CFG_DEF;
            res_v <= 1'b0; res_rep <= 1'b0; res_seq <= '0; res <= '0; res_any <= 1'b0; frame_v <= 1'b0;
            n_clips <= '0; n_match <= '0; n_frames <= '0; n_pairs <= '0;
            for (int s = 0; s < SI_SONGS; s++) bars[s] <= '0;
        end else begin
            res_v <= 1'b0; frame_v <= 1'b0;
            if (pv && prdy) begin c_pairs <= c_pairs + 1'b1; n_pairs <= n_pairs + 1'b1; end
            if (st != E_IDLE && st != E_RST && st != E_CLR) c_cyc <= c_cyc + 1'b1;
            case (st)
                E_RST: st <= E_CLR;
                E_CLR: if (!m_busy) begin
                    ccfg <= cfg_in; t <= '0; c_peaks <= '0; c_pairs <= '0; c_cyc <= '0;
                    frame_v <= 1'b1;
                    st <= E_IDLE;
                end
                E_IDLE: begin
                    if (f_go) st <= E_FR;
                    else if (bnd_v && left < 11'd512) st <= E_WAIT;
                end
                E_FR: if (f_done) begin st <= E_MK; mk <= '0; end
                E_MK: begin
                    // mk = 1 .. n: the peak marks (dsp_* above); then the pairs
                    if (mk == pk_n) begin mk <= '0; st <= (pk_n == 2'd0) ? E_NX : E_PR; end
                    else mk <= mk + 1'b1;
                end
                E_PR: begin
                    if (mk == 2'd0) mk <= 2'd1;          // (go given)
                    else if (pr_done) begin mk <= '0; st <= E_NX; end
                end
                E_NX: begin
                    rp <= rp + 11'd256; t <= t + 1'b1;
                    dcol <= (dcol == 9'(SI_NCOL - 1)) ? 9'd0 : dcol + 1'b1;
                    c_peaks <= c_peaks + 16'(pk_n);
                    n_frames <= n_frames + 1'b1;
                    frame_v <= 1'b1;
                    st <= E_IDLE;
                end
                E_WAIT: if (!pv && !m_busy) begin st <= E_DEC1; si <= '0; s1 <= '0; c1 <= '0; end
                E_DEC1: begin
                    if (best_c[si] > c1) begin c1 <= best_c[si]; s1 <= si; end
                    si <= si + 1'b1;
                    if (si == 5'(SI_SONGS - 1)) st <= E_DEC1B;
                end
                E_DEC1B: begin
                    s2 <= (s1 == 5'd0) ? 5'd1 : 5'd0; c2 <= '0; si <= '0;
                    st <= E_DEC2;
                end
                E_DEC2: begin
                    if (si != s1 && best_c[si] > c2) begin c2 <= best_c[si]; s2 <= si; end
                    si <= si + 1'b1;
                    if (si == 5'(SI_SONGS - 1)) st <= E_RES;
                end
                E_RES: begin
                    automatic logic        ok = c1 >= ccfg.minv && 9'(c1) >= 9'(c2) + 9'(ccfg.margin);
                    automatic logic [12:0] off = 13'(best_b[s1]) << SI_OBIN;
                    res.match <= ok; res.mic <= bnd_mic; res.s1 <= s1; res.c1 <= c1; res.s2 <= s2; res.c2 <= c2;
                    res.off <= off; res.secs <= 9'((27'(off) * 27'(SI_SECK)) >> 16);
                    res.frames <= 16'(t); res.peaks <= c_peaks; res.pairs <= c_pairs; res.hits <= hits;
                    res.votes <= votes; res.cycles <= c_cyc;
                    res_v <= 1'b1; res_rep <= bnd_rep; res_seq <= bnd_seq; res_any <= 1'b1;
                    for (int s = 0; s < SI_SONGS; s++) bars[s] <= best_c[s];
                    n_clips <= n_clips + 1'b1;
                    if (ok) n_match <= n_match + 1'b1;
                    rp <= bnd;
                    st <= E_RST;
                end
                default: st <= E_RST;
            endcase
        end
    end
endmodule
