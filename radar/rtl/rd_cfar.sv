// The detector (rd_model.cfar + marks + top): two streaming passes over the log map, then the
// listed targets' marks into it.
//
//   P1  along Doppler: for each range column r, d runs -6..133 (wrapping: the window goes round),
//       140 reads; a 13-word shift register holds d-6..d+6 of the centre d. Candidate bit ->
//       the bitmap at {d, r}. 256 x 140 = 35,840 clocks.
//   P2  along range: for each row d, r runs -10..265 (276 clocks, reads only inside 0..255); a
//       21-word shift register holds r-10..r+10, a 21-bit one the candidate bits. A target ->
//       counted, listed (first MAXDET, into the target list memory at {bank, n}), and put in the
//       TOPN by SNR. 128 x 276 = 35,328 clocks.
//   MK  for each listed target, its cell |= bit 15 and the 8 round it |= bit 14 (read, then write
//       the next clock: 2 clocks a cell, 18 a target).
// Each pass's pipeline: address; t0 data (shifted in); t1 the window; t3 sums; t4 test; t5 count/list/write.
module rd_cfar import rd_pkg::*; (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        start,
    input  cfg_t        cfg,             // held from start to done
    input  logic        bank,            // which half of the target list this frame writes
    output logic        busy,
    output logic        done,
    // the log map's port A (read; MK also writes)
    output logic        lm_we,
    output logic [14:0] lm_addr,
    output logic [15:0] lm_wd,
    input  logic [15:0] lm_rd,
    // the target list
    output logic        tl_we,
    output logic [7:0]  tl_addr,         // {bank, index}
    output det_t        tl_wd,
    // results (held after done until the next start)
    output logic [15:0] n_det,           // targets this frame
    output logic [7:0]  n_list,          // listed (n_det, at most MAXDET)
    output logic        top_v   [TOPN],
    output det_t        top_t   [TOPN]
);
    typedef enum logic [2:0] {S_IDLE, S_P1, S_P1W, S_P2, S_P2W, S_MK, S_DONE} st_t;
    st_t st;

    // ---- pass address generators -----------------------------------------------------------------
    logic [7:0] col;                     // P1: r; P2: d (7 bits)
    logic [8:0] i;                       // position along the pass
    logic       t0v;
    logic [8:0] t0i;
    logic [7:0] t0c;
    logic [14:0] p_addr;
    // P1: d = (i - 6) mod 128. P2: r = i - 10 (outside 0..255 the word read is junk: the shift
    // register still moves, the tests never use it)
    assign p_addr = (st == S_P1) ? {7'(i + 9'd122), col} : {col[6:0], 8'(i - 9'd10)};

    // the bitmap (candidates): written in P1 at t5, read in P2 with the log map
    logic        bm_we, bm_wd, bm_rd;
    logic [14:0] bm_wa;
    logic        bm_mem [32768];
    always_ff @(posedge clk) begin
        if (bm_we) bm_mem[bm_wa] <= bm_wd;
        bm_rd <= bm_mem[p_addr];
    end

    // ---- the marks (MK) --------------------------------------------------------------------------
    logic [14:0] mk_rd_list [MAXDET];    // (r, d) of each listed target
    logic [7:0]  mk_n;                   // target being marked
    logic [3:0]  mk_j;                   // cell 0..8
    logic        mk_w;                   // 0: read the cell, 1: write it
    logic [7:0]  mk_r;
    logic [6:0]  mk_d;
    logic [8:0]  mk_rr;
    logic [6:0]  mk_dd;
    logic [1:0]  mk_jr, mk_jd;
    always_comb begin
        {mk_r, mk_d} = mk_rd_list[mk_n[6:0]];
        mk_jr = (mk_j < 4'd3) ? 2'(mk_j) : (mk_j < 4'd6) ? 2'(mk_j - 4'd3) : 2'(mk_j - 4'd6);
        mk_jd = (mk_j < 4'd3) ? 2'd0 : (mk_j < 4'd6) ? 2'd1 : 2'd2;
        mk_rr = 9'(mk_r) + 9'(mk_jr) - 9'd1;
        mk_dd = mk_d + 7'(mk_jd) - 7'd1;
    end
    wire mk_ok   = !mk_rr[8];                // 0..255 (-1 and 256 have bit 8 set)
    wire mk_ctr  = mk_j == 4'd4;

    assign lm_addr = (st == S_MK) ? {mk_dd, mk_rr[7:0]} : p_addr;
    assign lm_we   = st == S_MK && mk_w && mk_ok;
    assign lm_wd   = lm_rd | (mk_ctr ? 16'h8000 : 16'h4000);

    // ---- state ----------------------------------------------------------------------------------
    logic [3:0] drain;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; col <= '0; i <= '0; t0v <= 1'b0; t0i <= '0; t0c <= '0; drain <= '0;
            mk_n <= '0; mk_j <= '0; mk_w <= 1'b0; done <= 1'b0;
        end else begin
            done <= 1'b0;
            t0v <= 1'b0;
            case (st)
                S_IDLE: if (start) begin st <= S_P1; col <= '0; i <= '0; end
                S_P1, S_P2: begin
                    t0v <= 1'b1; t0i <= i; t0c <= col;
                    if (i == ((st == S_P1) ? 9'd139 : 9'd275)) begin
                        i <= '0;
                        col <= col + 1'b1;
                        if (col == ((st == S_P1) ? 8'd255 : 8'd127)) begin
                            st <= (st == S_P1) ? S_P1W : S_P2W; drain <= '0;
                        end
                    end else i <= i + 1'b1;
                end
                S_P1W, S_P2W: begin               // let the pipeline empty
                    drain <= drain + 1'b1;
                    if (drain == 4'd8) begin
                        if (st == S_P1W) begin st <= S_P2; col <= '0; i <= '0; end
                        else begin st <= S_MK; mk_n <= '0; mk_j <= '0; mk_w <= 1'b0; end
                    end
                end
                S_MK: begin
                    if (mk_n == n_list) st <= S_DONE;
                    else begin
                        mk_w <= !mk_w;
                        if (mk_w) begin
                            if (mk_j == 4'd8) begin mk_j <= '0; mk_n <= mk_n + 1'b1; end
                            else mk_j <= mk_j + 1'b1;
                        end
                    end
                end
                default: begin st <= S_IDLE; done <= 1'b1; end
            endcase
        end
    end
    assign busy = st != S_IDLE;
    wire pass2 = st == S_P2 || st == S_P2W;

    // ---- the pipeline -------------------------------------------------------------------------------
    logic        t1v;
    logic [8:0]  t1i;
    logic [7:0]  t1c;
    logic [13:0] sh [21];                // newest first
    logic [20:0] cb;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) t1v <= 1'b0;
        else        t1v <= t0v;
    end
    always_ff @(posedge clk) begin
        t1i <= t0i; t1c <= t0c;
        if (t0v) begin                   // (the memory answers t0's address while t0 is valid)
            sh[0] <= lm_rd[13:0];
            for (int k = 1; k < 21; k++) sh[k] <= sh[k-1];
            cb <= {cb[19:0], bm_rd};
        end
    end

    // t3: sums. P1: centre sh[6], training sh[0..3] (d+6..d+3) and sh[9..12] (d-3..d-6).
    //     P2: centre sh[10], right sh[0..7] (r+10..r+3), left sh[13..20] (r-3..r-10).
    logic        t3v, t3p2, t3cand;
    logic [13:0] t3cut, t3lo, t3hi;      // centre, the lower neighbour (d-1 / r-1), the higher (d+1 / r+1)
    logic [16:0] t3sa, t3sb;             // P1: the two halves of the training; P2: left, right
    logic [7:0]  t3c;
    logic [8:0]  t3x;                    // P1: d; P2: r
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) t3v <= 1'b0;
        else        t3v <= t1v && (pass2 ? t1i >= 9'd20 : t1i >= 9'd12);
    end
    always_ff @(posedge clk) begin
        t3p2 <= pass2; t3c <= t1c;
        if (!pass2) begin
            t3x   <= t1i - 9'd12;
            t3cut <= sh[6]; t3lo <= sh[7]; t3hi <= sh[5];
            t3sa  <= 17'(sh[0]) + 17'(sh[1]) + 17'(sh[2]) + 17'(sh[3]);
            t3sb  <= 17'(sh[9]) + 17'(sh[10]) + 17'(sh[11]) + 17'(sh[12]);
            t3cand <= 1'b0;
        end else begin
            t3x   <= t1i - 9'd20;
            t3cut <= sh[10]; t3lo <= sh[11]; t3hi <= sh[9];
            t3sa  <= 17'(sh[13]) + 17'(sh[14]) + 17'(sh[15]) + 17'(sh[16]) +
                     17'(sh[17]) + 17'(sh[18]) + 17'(sh[19]) + 17'(sh[20]);
            t3sb  <= 17'(sh[0]) + 17'(sh[1]) + 17'(sh[2]) + 17'(sh[3]) +
                     17'(sh[4]) + 17'(sh[5]) + 17'(sh[6]) + 17'(sh[7]);
            t3cand <= cb[10];
        end
    end

    // t4: the test
    logic        t4v, t4hit, t4p2;
    logic [13:0] t4cut, t4snr;
    logic [7:0]  t4r;
    logic [6:0]  t4d;
    always_ff @(posedge clk) begin
        logic [16:0] nd, nr, thr;
        logic        lok, rok, pk, pass;
        logic [7:0]  dfar;
        t4p2 <= t3p2; t4cut <= t3cut;
        if (!t3p2) begin
            // P1: t3x = d, t3c = r
            nd   = 17'((18'(t3sa) + 18'(t3sb)) >> 3);
            thr  = nd + 17'(cfg.thr_d);
            dfar = (t3x[6:0] >= 7'd64) ? 8'(t3x[6:0] - 7'd64) : 8'(7'd64 - t3x[6:0]);
            pk   = t3cut > t3lo && t3cut >= t3hi;
            pass = 17'(t3cut) > thr && pk && dfar >= cfg.notch;
            t4hit <= pass;
            t4r <= t3c; t4d <= t3x[6:0]; t4snr <= '0;
        end else begin
            // P2: t3x = r, t3c = d
            lok = t3x >= 9'd10;
            rok = t3x <= 9'd245;
            if (lok && rok) nr = cfg.go ? ((t3sa > t3sb ? t3sa : t3sb) >> 3) : 17'((18'(t3sa) + 18'(t3sb)) >> 4);
            else if (lok)   nr = t3sa >> 3;
            else            nr = t3sb >> 3;
            thr  = nr + 17'(cfg.thr_r);
            pk   = (t3x == 9'd0 || t3cut > t3lo) && (t3x == 9'd255 || t3cut >= t3hi);
            pass = t3cand && 17'(t3cut) > thr && pk && t3x[7:0] >= cfg.rmin;
            t4hit <= pass;
            t4r <= t3x[7:0]; t4d <= t3c[6:0]; t4snr <= 14'(17'(t3cut) - nr);
        end
    end
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) t4v <= 1'b0;
        else        t4v <= t3v;

    // t5: P1 writes the bitmap; P2 counts, lists, ranks
    det_t nt;
    assign nt = '{r: t4r, d: t4d, l: t4cut, snr: t4snr};
    logic gt [TOPN];
    always_comb for (int k = 0; k < TOPN; k++) gt[k] = !top_v[k] || t4snr > top_t[k].snr;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bm_we <= 1'b0; tl_we <= 1'b0; n_det <= '0; n_list <= '0;
            for (int k = 0; k < TOPN; k++) top_v[k] <= 1'b0;
        end else begin
            bm_we <= t4v && !t4p2;
            tl_we <= 1'b0;
            if (st == S_IDLE && start) begin
                n_det <= '0; n_list <= '0;
                for (int k = 0; k < TOPN; k++) top_v[k] <= 1'b0;
            end
            if (t4v && t4p2 && t4hit) begin
                if (n_det != 16'hFFFF) n_det <= n_det + 1'b1;
                if (n_list != 8'(MAXDET)) begin
                    tl_we <= 1'b1;
                    n_list <= n_list + 1'b1;
                end
                for (int k = 0; k < TOPN; k++)          // (the valid bits shift with the entries)
                    if (gt[k]) top_v[k] <= (k == 0) ? 1'b1 : (gt[k == 0 ? 0 : k - 1] ? top_v[k == 0 ? 0 : k - 1] : 1'b1);
            end
        end
    end
    always_ff @(posedge clk) begin
        bm_wa <= {t4d, t4r};
        bm_wd <= t4hit;
        tl_addr <= {bank, n_list[6:0]};
        tl_wd   <= nt;
        if (t4v && t4p2 && t4hit && n_list != 8'(MAXDET)) mk_rd_list[n_list[6:0]] <= {t4r, t4d};
        if (t4v && t4p2 && t4hit)
            for (int k = 0; k < TOPN; k++)
                if (gt[k]) top_t[k] <= (k == 0) ? nt : (gt[k == 0 ? 0 : k - 1] ? top_t[k == 0 ? 0 : k - 1] : nt);
    end
endmodule
