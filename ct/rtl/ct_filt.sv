// The ramp filter, two views at a time (ct_model.filt_pair): view a as the real part and view b as
// the imaginary part of one 512-point FFT (the filter is real and even, so the two come back apart:
// IFFT(FFT(a + j b) H) = a * h + j (b * h)).
//
//   pass 1  1024 samples into the forward FFT (radar/rtl/rd_fft.sv, F1SCALE): the pair (256), 256
//           zeros (the padding that makes the circular convolution a linear one), 512 zeros (they
//           push the block's outputs out). Each output X[k] (bit-reversed order) times H[k] (the
//           filter's table, ct_tables.svh) goes into the reorder memory at k, real and imaginary
//           swapped.
//   pass 2  the reorder memory in natural order (512) and 512 zeros into the second FFT (F2SCALE):
//           FFT of the swapped spectrum, swapped back, is the inverse FFT. Outputs n < 256 are the
//           filtered views: q_a = its imaginary part, q_b = its real part (saturated to 18 bits).
//           Each goes to every lane's buffer twice: as the high half of word n and the low half of
//           word n - 1 (word i holds {q[i], q[i+1]}, one read for the interpolation; word 255's low
//           half is 0, written with sample 0's second write). Outputs n < 256 come every second
//           clock, so the two writes fit.
// The FFTs move only on their inputs, and each pass feeds exactly 1024, so their output counters
// stay aligned to the blocks: output j is block position (j - 511) mod 1024 (as in rd_range).
// The pair buffer bank is freed once pass 1 has read it; the lane bank fills after pass 2.
module ct_filt import ct_pkg::*; (
    input  logic          clk,
    input  logic          rst_n,
    input  logic [1:0]    filt,          // the window (cfg), taken at the start of a pair
    // the pair buffer
    input  logic [1:0]    full,
    input  pair_t         meta [2],
    output logic          free_v,
    output logic          free_b,
    output logic [8:0]    pb_ra,
    input  logic [17:0]   pb_rd_re,      // a clock later
    input  logic [17:0]   pb_rd_im,
    // the lanes' buffers (one write port to all)
    output logic [1:0]    lw_we,
    output logic [8:0]    lw_wa,         // {bank, word}
    output logic [17:0]   lw_wd_a,
    output logic [17:0]   lw_wd_b,
    output logic [1:0]    lfull,
    output pair_t         lmeta [2],
    input  logic          lfree_v,
    input  logic          lfree_b,
    output logic          busy
);
`include "ct_tables.svh"
    typedef enum logic [2:0] {S_IDLE, S_P1, S_D1, S_P2, S_D2} st_t;
    st_t         st;
    logic        rb, lb, two;
    logic [1:0]  sel;
    pair_t       pm;
    logic [10:0] n;
    logic        p1_done, p2_done;
    assign busy = st != S_IDLE;

    // ---- feeding the FFTs: the read is issued at n, its data goes in a clock later ----------------
    logic        rd1, rd1z, rd2, rd2z;          // a pass-1 / pass-2 input this clock (z: a zero)
    logic        in1_v, in2_v;
    logic signed [WF-1:0] in1_re, in1_im, in2_re, in2_im;
    logic [2*WF-1:0] ro_rd;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin rd1 <= 1'b0; rd1z <= 1'b0; rd2 <= 1'b0; rd2z <= 1'b0; end
        else begin
            rd1  <= st == S_P1;
            rd1z <= st == S_P1 && n >= 11'd256;
            rd2  <= st == S_P2;
            rd2z <= st == S_P2 && n >= 11'd512;
        end
    end
    assign in1_v  = rd1;
    assign in1_re = rd1z ? '0 : WF'($signed(pb_rd_re));
    assign in1_im = (rd1z || !two) ? '0 : WF'($signed(pb_rd_im));
    assign in2_v  = rd2;
    assign in2_re = rd2z ? '0 : $signed(ro_rd[2*WF-1:WF]);
    assign in2_im = rd2z ? '0 : $signed(ro_rd[WF-1:0]);
    assign pb_ra  = {rb, n[7:0]};

    logic                 o1_v, o2_v;
    logic signed [WF-1:0] o1_re, o1_im, o2_re, o2_im;
    rd_fft #(.LOG2N (9), .W (WF), .SCALE (F1SCALE)) u_fft1 (
        .clk, .rst_n, .in_v (in1_v), .in_re (in1_re), .in_im (in1_im),
        .out_v (o1_v), .out_re (o1_re), .out_im (o1_im)
    );
    rd_fft #(.LOG2N (9), .W (WF), .SCALE (F2SCALE)) u_fft2 (
        .clk, .rst_n, .in_v (in2_v), .in_re (in2_re), .in_im (in2_im),
        .out_v (o2_v), .out_re (o2_re), .out_im (o2_im)
    );
    function automatic logic [8:0] rev9(input logic [8:0] x);
        for (int i = 0; i < 9; i++) rev9[i] = x[8 - i];
    endfunction
    function automatic logic [7:0] rev8(input logic [7:0] x);
        for (int i = 0; i < 8; i++) rev8[i] = x[7 - i];
    endfunction
    localparam logic signed [WF-1:0] MAXF = WF'((1 << (WF - 1)) - 1);
    function automatic logic signed [WF-1:0] satf(input logic signed [WF+17:0] x);
        if (x > (WF+18)'(MAXF)) return MAXF;
        if (x < -(WF+18)'(MAXF) - 1) return -MAXF - 1;
        return WF'(x);
    endfunction
    function automatic logic signed [17:0] satq(input logic signed [WF-1:0] x);
        if (x > WF'(131071)) return 18'sd131071;
        if (x < -WF'(131072)) return -18'sd131072;
        return 18'(x);
    endfunction

    // ---- pass 1 outputs: X[k] H[k] -> reorder memory[k] (swapped) ---------------------------------
    logic [9:0]  oc1, oc2;                   // (j - 511) mod 1024
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin oc1 <= 10'd513; oc2 <= 10'd513; end
        else begin
            if (o1_v) oc1 <= oc1 + 1'b1;
            if (o2_v) oc2 <= oc2 + 1'b1;
        end
    end
    logic                 h0_v, h1_v, h2_v, h0_last, h1_last, h2_last;
    logic [8:0]           h0_k, h1_k, h2_k;
    logic [8:0]           h0_i;
    logic signed [WF-1:0] h0_re, h0_im, h1_re, h1_im;
    logic signed [17:0]   h1_h;
    logic signed [WF+17:0] h2_pr, h2_pi;
    logic                 ro_we;
    logic [8:0]           ro_wa;
    logic [2*WF-1:0]      ro_wd;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin h0_v <= 1'b0; h1_v <= 1'b0; h2_v <= 1'b0; ro_we <= 1'b0; end
        else begin
            h0_v <= o1_v && !oc1[9];
            h1_v <= h0_v; h2_v <= h1_v; ro_we <= h2_v;
        end
    end
    always_ff @(posedge clk) begin
        automatic logic [8:0] k = rev9(oc1[8:0]);
        h0_k <= k; h0_re <= o1_re; h0_im <= o1_im; h0_last <= oc1 == 10'd511;
        h0_i <= (k > 9'd256) ? 9'd0 - k : k;          // H[k] = H[512 - k]
        h1_k <= h0_k; h1_re <= h0_re; h1_im <= h0_im; h1_last <= h0_last;
        h1_h <= $signed({1'b0, ct_h(sel, h0_i)});
        h2_k <= h1_k; h2_last <= h1_last;
        h2_pr <= h1_re * h1_h;
        h2_pi <= h1_im * h1_h;
        ro_wa <= h2_k;
        ro_wd <= {satf((h2_pi + (WF+18)'(32768)) >>> 16), satf((h2_pr + (WF+18)'(32768)) >>> 16)};
    end
    logic ro_last;
    always_ff @(posedge clk) ro_last <= h2_v && h2_last;
    ct_ram_sdp #(.AW (9), .DW (2 * WF)) u_reorder (
        .clk, .we (ro_we), .wa (ro_wa), .wd (ro_wd), .ra (n[8:0]), .rd (ro_rd)
    );

    // ---- pass 2 outputs: q -> every lane's buffer, twice ----------------------------------------------
    logic        w2nd;
    logic [7:0]  wn;
    logic [17:0] qa_s, qb_s;
    logic        wlast;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            lw_we <= '0; lw_wa <= '0; lw_wd_a <= '0; lw_wd_b <= '0; w2nd <= 1'b0; wn <= '0;
            qa_s <= '0; qb_s <= '0; wlast <= 1'b0;
        end else begin
            lw_we <= '0;
            w2nd <= 1'b0;
            if (o2_v && !oc2[9] && !oc2[0]) begin
                automatic logic [7:0]  nn = rev8(oc2[8:1]);
                automatic logic [17:0] qa = satq(o2_im), qb = satq(o2_re);
                lw_we <= 2'b10; lw_wa <= {lb, nn}; lw_wd_a <= qa; lw_wd_b <= qb;
                w2nd <= 1'b1; wn <= nn; qa_s <= qa; qb_s <= qb;
                wlast <= oc2 == 10'd510;
            end else if (w2nd) begin
                lw_we <= 2'b01;
                lw_wa <= {lb, wn - 8'd1};
                lw_wd_a <= (wn == 8'd0) ? 18'd0 : qa_s;
                lw_wd_b <= (wn == 8'd0) ? 18'd0 : qb_s;
            end
        end
    end

    // ---- control ---------------------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; rb <= 1'b0; lb <= 1'b0; two <= 1'b0; sel <= '0; pm <= '0; n <= '0;
            p1_done <= 1'b0; p2_done <= 1'b0; free_v <= 1'b0; free_b <= 1'b0; lfull <= '0;
            lmeta[0] <= '0; lmeta[1] <= '0;
        end else begin
            free_v <= 1'b0;
            if (lfree_v) lfull[lfree_b] <= 1'b0;
            if (ro_last) p1_done <= 1'b1;
            if (w2nd && wlast) p2_done <= 1'b1;
            case (st)
                S_IDLE: if (full[rb] && !lfull[lb]) begin
                    pm <= meta[rb]; two <= meta[rb].two; sel <= filt;
                    n <= '0; p1_done <= 1'b0; st <= S_P1;
                end
                S_P1: begin
                    n <= n + 1'b1;
                    if (n == 11'd257) begin free_v <= 1'b1; free_b <= rb; end   // (its last read is in)
                    if (n == 11'd1023) st <= S_D1;
                end
                S_D1: if (p1_done || ro_last) begin n <= '0; p2_done <= 1'b0; st <= S_P2; end
                S_P2: begin
                    n <= n + 1'b1;
                    if (n == 11'd1023) st <= S_D2;
                end
                default: if (p2_done) begin                        // S_D2
                    lfull[lb] <= 1'b1;
                    lmeta[lb] <= pm;
                    lb <= !lb;
                    rb <= !rb;
                    st <= S_IDLE;
                end
            endcase
        end
    end
endmodule
