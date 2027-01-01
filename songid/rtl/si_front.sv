// One frame of the song recognizer's front end (si_model.spectra, peaks): from the sample ring to
// the frame's peaks. States:
//   LOAD  samples rp .. rp+511 of the ring x the Hann window (Q15, rounded) into spectro's sp_fft
//   FFT   wait for it (~4,700 clocks)
//   POW   bins 0..255: L = log2q(re^2 + im^2) into the L memory, and the pixel
//         min(14, max(0, L - dfloor) >> dshift) out to the spectrogram column (dw_*)
//   FMX   bins BLO..BHI: the largest L within +-PF bins (clipped to 0..255) and whether bin b is
//         that largest (lower bins win ties), into the FM ring at slot t mod 32: one L read a clock,
//         b first, then b-PF .. b+PF (~5,400 clocks)
//   PKT   when do_pk (t >= 2 PT): the centre frame c = t - PT. Bin b is a peak when FM[c][b] says b
//         is its row's largest, its L >= thr, every earlier frame's FM value at b is smaller and
//         every later one's is not larger (+-PT frames). Peaks go into a top-K list, largest L
//         first, lower bin on a tie (~6,100 clocks)
//   SORT  the list in rising bin order: done, pk_n peaks in pk_b
module si_front import si_pkg::*; #(
    parameter TW_INIT = "sp_twiddle.hex"
)(
    input  logic               clk,
    input  logic               rst_n,
    input  logic               go,
    input  logic [12:0]        t,
    input  logic [9:0]         rp,
    input  logic               do_pk,
    input  logic [8:0]         thr,
    input  logic [8:0]         dfloor,
    input  logic [2:0]         dshift,
    output logic [9:0]         ring_ra,      // the sample ring's read port: data a clock later
    input  logic signed [15:0] ring_q,
    output logic               dw_we,        // a spectrogram pixel of this frame's column
    output logic [7:0]         dw_bin,
    output logic [3:0]         dw_pix,
    output logic               done,
    output logic [1:0]         pk_n,
    output logic [7:0]         pk_b [SI_K]
);
`include "si_tables.svh"
    localparam int PT = SI_PT;
    localparam int PF = SI_PF;

    typedef enum logic [2:0] {S_IDLE, S_LOAD, S_FFT, S_POW, S_FMX, S_PKT, S_SORT} st_t;
    st_t st;

    // ---- FFT ------------------------------------------------------------------------------------
    logic               f_in_v, f_done;
    /* verilator lint_off UNUSEDSIGNAL */
    logic               f_busy;
    logic [12:0]        tf;
    /* verilator lint_on UNUSEDSIGNAL */
    logic signed [15:0] f_in_x;
    logic [8:0]         f_ra;
    logic signed [25:0] f_re, f_im;
    sp_fft #(.TW_INIT (TW_INIT)) u_fft (
        .clk, .rst_n, .in_v (f_in_v), .in_x (f_in_x), .busy (f_busy), .done (f_done),
        .rd_addr (f_ra), .rd_re (f_re), .rd_im (f_im));

    // ---- L memory (256 x 9) and the FM ring (32 frames x 256 bins x {ok, L}) --------------------
    logic       l_we;
    logic [7:0] l_wa, l_ra;
    logic [8:0] l_wd, l_q;
    sp_ram #(.AW (8), .DW (9)) u_l (.clk, .we (l_we), .wa (l_wa), .wd (l_wd), .re (1'b1), .ra (l_ra), .rq (l_q));
    logic        fm_we;
    logic [12:0] fm_wa, fm_ra;
    logic [9:0]  fm_wd, fm_q;
    sp_ram #(.AW (13), .DW (10)) u_fm (.clk, .we (fm_we), .wa (fm_wa), .wd (fm_wd), .re (1'b1), .ra (fm_ra), .rq (fm_q));

    // ---- counters ----------------------------------------------------------------------------------
    logic [9:0]  ci;                     // LOAD sample / POW bin issue counter
    logic [7:0]  fb;                     // FMX / PKT bin
    logic [7:0]  fj;                     // FMX: the bin compared
    logic        fown;                   // FMX / PKT: the next issue is b's own
    logic [5:0]  fd;                     // PKT: issue index 0 .. 2PT-1 (the others, in time order)
    logic [3:0]  drain;
    logic [4:0]  tslot;
    logic [12:0] c_fr;
    assign tslot = t[4:0];
    assign c_fr  = t - 13'(PT);

    wire [7:0] lo = (fb > 8'(PF)) ? fb - 8'(PF) : 8'd0;
    wire [8:0] hi9 = 9'(fb) + 9'(PF);
    wire [7:0] hi = (hi9 > 9'd255) ? 8'd255 : hi9[7:0];

    // ---- LOAD pipeline: ring address -> q + window -> product -> rounded sample ----------------
    logic        l1_v, l2_v;
    logic [8:0]  l1_i;
    logic signed [15:0] l2_w;
    logic signed [15:0] l2_x;
    logic signed [31:0] l3_p;
    logic        l3_v;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin l1_v <= 1'b0; l2_v <= 1'b0; l3_v <= 1'b0; end
        else begin
            l1_v <= st == S_LOAD && !ci[9];
            l2_v <= l1_v;
            l3_v <= l2_v;
        end
    end
    always_ff @(posedge clk) begin
        l1_i <= ci[8:0];
        l2_x <= ring_q;
        l2_w <= si_hann(l1_i);
        l3_p <= l2_x * l2_w;
    end
    always_comb begin
        logic signed [32:0] r;
        r = (33'(l3_p) + 33'sd16384) >>> 15;
        f_in_v = l3_v;
        f_in_x = (r > 33'sd32767) ? 16'sd32767 : (r < -33'sd32768) ? -16'sd32768 : 16'(r);
    end
    assign ring_ra = rp + ci;

    // ---- POW pipeline: address -> re/im -> registered -> squares -> sum -> log ---------------------
    logic        p1_v, p2_v, p3_v, p4_v, p5_v;
    logic [7:0]  p1_b, p2_b, p3_b, p4_b, p5_b;
    logic signed [25:0] p2_re, p2_im;
    logic [49:0] p3_rr, p3_ii;
    logic [50:0] p4_p;
    logic [8:0]  p5_l;
    function automatic logic [8:0] log2q(input logic [50:0] p);
        logic [5:0] m;
        logic [2:0] f;
        m = '0;
        for (int i = 0; i < 51; i++) if (p[i]) m = 6'(i);
        if (m >= 6'd3) f = 3'(p >> (m - 6'd3));
        else           f = 3'(p << (6'd3 - m));
        return (p == '0) ? 9'd0 : {m, f};
    endfunction
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin p1_v <= 1'b0; p2_v <= 1'b0; p3_v <= 1'b0; p4_v <= 1'b0; p5_v <= 1'b0; end
        else begin
            p1_v <= st == S_POW && !ci[8];
            p2_v <= p1_v; p3_v <= p2_v; p4_v <= p3_v; p5_v <= p4_v;
        end
    end
    always_ff @(posedge clk) begin
        p1_b <= ci[7:0];
        p2_b <= p1_b; p2_re <= f_re; p2_im <= f_im;
        p3_b <= p2_b; p3_rr <= 50'(p2_re * p2_re); p3_ii <= 50'(p2_im * p2_im);
        p4_b <= p3_b; p4_p <= 51'(p3_rr) + 51'(p3_ii);
        p5_b <= p4_b; p5_l <= log2q(p4_p);
    end
    assign f_ra   = ci[8:0];
    assign l_we   = p5_v;
    assign l_wa   = p5_b;
    assign l_wd   = p5_l;
    always_comb begin
        logic [8:0] over;
        logic [8:0] lv;
        over   = (p5_l > dfloor) ? p5_l - dfloor : 9'd0;
        lv     = over >> dshift;
        dw_we  = p5_v;
        dw_bin = p5_b;
        dw_pix = (lv > 9'd14) ? 4'd14 : lv[3:0];
    end

    // ---- FMX / PKT issue --------------------------------------------------------------------------
    logic       iss_v, iss_own, iss_lt, iss_gt, iss_last;
    logic [7:0] iss_b;
    logic       q_v, q_own, q_lt, q_gt, q_last;   // the issue whose data arrives now
    logic [7:0] q_b;
    wire        fmx_issue = st == S_FMX && !drain[3];
    wire        pkt_issue = st == S_PKT && !drain[3];
    always_comb begin
        iss_v = fmx_issue || pkt_issue;
        tf = c_fr;
        iss_own = fown;
        iss_b = fb;
        iss_lt = 1'b0; iss_gt = 1'b0; iss_last = 1'b0;
        l_ra = fown ? fb : fj;
        fm_ra = {tslot, fb};
        if (st == S_FMX) begin
            iss_lt = !fown && fj < fb;
            iss_gt = !fown && fj > fb;
            iss_last = !fown && fj == hi;
        end else begin
            // own: frame c; others: c - PT .. c - 1 (before), c + 1 .. c + PT (after)
            tf = fown ? c_fr : (fd < 6'(PT)) ? c_fr - 13'(PT) + 13'(fd) : c_fr - 13'(PT - 1) + 13'(fd);
            fm_ra = {tf[4:0], fb};
            iss_lt = !fown && fd < 6'(PT);
            iss_gt = !fown && fd >= 6'(PT);
            iss_last = !fown && fd == 6'(2 * PT - 1);
        end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) q_v <= 1'b0;
        else        q_v <= iss_v;
    end
    always_ff @(posedge clk) begin
        q_own <= iss_own; q_lt <= iss_lt; q_gt <= iss_gt; q_last <= iss_last; q_b <= iss_b;
    end

    // ---- FMX / PKT processing --------------------------------------------------------------------------
    logic [8:0] own_l, mx;
    logic       ok, own_ok, fail;
    logic       kv [SI_K];
    logic [8:0] kl [SI_K];
    logic [7:0] kb [SI_K];
    wire  [8:0] qd   = (st == S_FMX) ? l_q : fm_q[8:0];
    logic       ok_n, fail_n;
    logic [8:0] mx_n;
    always_comb begin
        ok_n   = ok && !(q_lt && qd >= own_l) && !(q_gt && qd > own_l);
        mx_n   = (qd > mx) ? qd : mx;
        fail_n = fail || (q_lt && qd >= own_l) || (q_gt && qd > own_l);
        fm_we  = st == S_FMX && q_v && !q_own && q_last;
        fm_wa  = {tslot, q_b};
        fm_wd  = {ok_n, mx_n};
    end

    // ---- sequencing ------------------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; ci <= '0; fb <= '0; fj <= '0; fown <= 1'b0; fd <= '0; drain <= '0; done <= 1'b0;
            own_l <= '0; mx <= '0; ok <= 1'b0; own_ok <= 1'b0; fail <= 1'b0; pk_n <= '0;
            for (int i = 0; i < SI_K; i++) begin kv[i] <= 1'b0; kl[i] <= '0; kb[i] <= '0; pk_b[i] <= '0; end
        end else begin
            done <= 1'b0;
            // processing (FMX and PKT share the registers)
            if (q_v) begin
                if (q_own) begin
                    own_l <= qd; mx <= qd; ok <= 1'b1; fail <= 1'b0;
                    own_ok <= (st == S_FMX) ? 1'b1 : (fm_q[9] && fm_q[8:0] >= thr);
                end else begin
                    ok <= ok_n; mx <= mx_n; fail <= fail_n;
                    if (st == S_PKT && q_last && own_ok && !fail_n) begin
                        // insert (own_l, q_b) into the top-K list: after every entry with L >= own_l
                        logic       nv [SI_K];
                        logic [8:0] nl [SI_K];
                        logic [7:0] nb [SI_K];
                        logic       placed;
                        placed = 1'b0;
                        for (int i = 0; i < SI_K; i++) begin
                            nv[i] = kv[i]; nl[i] = kl[i]; nb[i] = kb[i];
                        end
                        for (int i = 0; i < SI_K; i++) begin
                            if (!placed && (!kv[i] || kl[i] < own_l)) begin
                                placed = 1'b1;
                                nv[i] = 1'b1; nl[i] = own_l; nb[i] = q_b;
                                for (int k = i + 1; k < SI_K; k++) begin
                                    nv[k] = kv[k-1]; nl[k] = kl[k-1]; nb[k] = kb[k-1];
                                end
                            end
                        end
                        for (int i = 0; i < SI_K; i++) begin kv[i] <= nv[i]; kl[i] <= nl[i]; kb[i] <= nb[i]; end
                    end
                end
            end
            case (st)
                S_IDLE: if (go) begin st <= S_LOAD; ci <= '0; end
                S_LOAD: begin
                    if (!ci[9]) ci <= ci + 1'b1;
                    if (f_done) begin st <= S_POW; ci <= '0; end
                end
                S_POW: begin
                    if (!ci[8]) ci <= ci + 1'b1;
                    else if (!p1_v && !p2_v && !p3_v && !p4_v && !p5_v) begin
                        st <= S_FMX; fb <= 8'(SI_BLO); fown <= 1'b1; drain <= '0;
                    end
                end
                S_FMX, S_PKT: begin
                    if (drain[3]) begin
                        drain <= drain + 1'b1;
                        if (&drain[1:0]) begin
                            drain <= '0;
                            fb <= 8'(SI_BLO); fown <= 1'b1; fd <= '0;
                            if (st == S_FMX && do_pk) st <= S_PKT;
                            else                      st <= S_SORT;
                        end
                    end else if (fown) begin
                        fown <= 1'b0; fj <= lo; fd <= '0;
                    end else if ((st == S_FMX) ? (fj == hi) : (fd == 6'(2 * PT - 1))) begin
                        fown <= 1'b1;
                        if (fb == 8'(SI_BHI)) drain <= 4'b1000;
                        else                  fb <= fb + 1'b1;
                    end else begin
                        fj <= fj + 1'b1; fd <= fd + 1'b1;
                    end
                end
                S_SORT: begin
                    // rising bin order (K is small: a full compare-exchange network)
                    logic       sv [SI_K];
                    logic [7:0] sb [SI_K];
                    logic [1:0] n;
                    n = '0;
                    for (int i = 0; i < SI_K; i++) begin
                        sv[i] = kv[i]; sb[i] = kb[i];
                        if (kv[i]) n = n + 1'b1;
                    end
                    for (int a = 0; a < SI_K; a++)
                        for (int b = 0; b < SI_K - 1; b++)
                            if (sv[b + 1] && sb[b + 1] < sb[b]) begin
                                logic [7:0] tmp;
                                tmp = sb[b]; sb[b] = sb[b + 1]; sb[b + 1] = tmp;
                            end
                    for (int i = 0; i < SI_K; i++) begin pk_b[i] <= sb[i]; kv[i] <= 1'b0; end
                    pk_n <= n;
                    done <= 1'b1;
                    st <= S_IDLE;
                end
                default: st <= S_IDLE;
            endcase
        end
    end
endmodule
