// The screen's two spectra (fm_screen.Spectrum): one 512-point complex FFT, used in turn for the band
// (raw I/Q at 2.048 Msps, 4 kHz a bin) and the multiplex (256 kHz, 500 Hz a bin, bins 0..255 kept).
//
//   LOAD  the next 512 samples of the source (band: x = (2u - 255) << 6, multiplex as it is), times
//         the Hann window w = 16384 - cos (Q14, from the shared sine table) >> 15, written to address
//         bitrev(n) of the FFT RAM (imaginary part 0 for the multiplex)
//   FFT   9 radix-2 decimation-in-time stages in place, one butterfly every 6 clocks (~14k clocks):
//         t = b W^k (W^k = cos - j sin of 2 pi k / 512, Q14, rounded), a' = a + t, b' = a - t
//   POST  per bin: p = re^2 + im^2, L = log2q(p) (Mitchell, 1/16 octave), a += ((L << 3) - a) >> 3
//         in the level RAM (band at 0..511, multiplex at 512..767); 5 clocks a bin
// then LOAD the other source. After reset the level RAM is cleared first (768 clocks; a block RAM keeps
// its contents through a reset), as the model's averages start at 0. A frame takes the first sample that arrives once LOAD has begun
// (fr_v marks it, for the test). Nothing waits for the screen: samples that come while the FFT runs
// are simply not used.
//
// The level RAM's port A belongs to POST, and to the seek (sk_*) while POST is idle; port B is the
// display's (data a clock after the address).
module fm_spec (
    input  logic               clk,
    input  logic               rst_n,
    input  logic               bv,              // a band sample (fm_core's take)
    input  logic [7:0]         bi,
    input  logic [7:0]         bq,
    input  logic               mv,              // a multiplex sample
    input  logic signed [15:0] mx,
    // display read port
    input  logic [9:0]         rd_a,
    output logic [12:0]        rd_d,
    // seek read port
    input  logic               sk_req,
    input  logic [8:0]         sk_bin,
    output logic               sk_ack,
    output logic [12:0]        sk_d,
    // test
    output logic               fr_v,            // the first sample of a frame was taken
    output logic               fr_sel,          // 0 band, 1 multiplex
    output logic [15:0]        n_frames
);
    `include "fm_tables.svh"
    localparam int W = 27;

    function automatic logic [8:0] bitrev(input logic [8:0] x);
        for (int i = 0; i < 9; i++) bitrev[i] = x[8 - i];
    endfunction

    function automatic logic [9:0] log2q(input logic [53:0] p);
        logic [5:0]  m;
        logic [57:0] s;
        m = '0;
        for (int i = 0; i < 54; i++) if (p[i]) m = 6'(i);
        s = (58'(p) << 4) >> m;
        return (p == '0) ? 10'd0 : {m, s[3:0]};
    endfunction

    // ---- FFT RAM: 512 x {re, im}, one write port, one registered read port -------------------------
    logic [2*W-1:0] fm_ram [512];
    logic           f_we;
    logic [8:0]     f_wa, f_ra;
    logic [2*W-1:0] f_wd, f_rq;
    always_ff @(posedge clk) begin
        if (f_we) fm_ram[f_wa] <= f_wd;
        f_rq <= fm_ram[f_ra];
    end
    wire signed [W-1:0] q_re = f_rq[2*W-1:W], q_im = f_rq[W-1:0];

    // ---- level RAM: 768 x 13, port A read/write (one address), port B read ---------------------------
    logic [12:0] lv_ram [768];
    logic        l_we;
    logic [9:0]  l_aa;
    logic [12:0] l_wd, l_qa;
    always_ff @(posedge clk) begin
        if (l_we) lv_ram[l_aa] <= l_wd;
        l_qa <= lv_ram[l_aa];
    end
    always_ff @(posedge clk) rd_d <= lv_ram[rd_a];

    // ---- the sequencer --------------------------------------------------------------------------------
    typedef enum logic [1:0] {S_CLR, S_LOAD, S_FFT, S_POST} st_t;
    st_t         st;
    logic        sel;                       // 0 band, 1 multiplex
    logic [9:0]  n;                         // samples loaded / bins done
    // load pipeline
    logic        l1, l2;
    logic [8:0]  ln1, ln2;
    logic signed [16:0] lx1, ly1;           // the sample (band: I, Q, 15 bits; multiplex: 16 bits, 0)
    logic [16:0] lw2;                       // window, 0..32768
    logic signed [16:0] lx2, ly2;
    // FFT
    logic [3:0]  s;                         // stage
    logic [7:0]  bf;                        // butterfly
    logic [2:0]  ph;                        // clock within a butterfly
    logic signed [W-1:0] ar, ai, br, bi_, tr, ti;
    logic signed [15:0] wr, wi;
    logic signed [W+15:0] p_rr, p_ii, p_ri, p_ir;
    wire  [8:0]  half = 9'(1) << s;
    wire  [7:0]  jj = 8'({1'b0, bf} & (half - 9'd1));
    wire  [8:0]  ia = 9'(({1'b0, bf} >> s) << (s + 4'd1)) | 9'(jj);
    wire  [8:0]  ib = ia + half;
    wire  [7:0]  kk = 8'(jj << (4'd8 - s));
    // POST
    logic [2:0]  pp;
    logic [53:0] pw;
    logic [9:0]  lq;
    // seek
    logic [1:0]  sk_busy;                 // 1: address out, 2: RAM read, answer

    wire signed [W+17:0] t_re = 45'(p_rr) - 45'(p_ii) + 45'sd8192;
    wire signed [W+17:0] t_im = 45'(p_ri) + 45'(p_ir) + 45'sd8192;
    wire signed [13:0]   a_df = 14'({lq, 3'b000}) - 14'({1'b0, l_qa});

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_CLR; sel <= 1'b0; n <= '0; l1 <= 1'b0; l2 <= 1'b0; ln1 <= '0; ln2 <= '0; lx1 <= '0; lx2 <= '0; ly1 <= '0; ly2 <= '0;
            lw2 <= '0; s <= '0; bf <= '0; ph <= '0; ar <= '0; ai <= '0; br <= '0; bi_ <= '0; tr <= '0; ti <= '0;
            wr <= '0; wi <= '0; p_rr <= '0; p_ii <= '0; p_ri <= '0; p_ir <= '0; pp <= '0; pw <= '0;
            f_we <= 1'b0; f_wa <= '0; f_ra <= '0; f_wd <= '0; l_we <= 1'b0; l_aa <= '0; l_wd <= '0;
            fr_v <= 1'b0; fr_sel <= 1'b0; n_frames <= '0; sk_busy <= '0; sk_ack <= 1'b0; sk_d <= '0;
        end else begin
            f_we <= 1'b0; l_we <= 1'b0; fr_v <= 1'b0; l1 <= 1'b0; l2 <= 1'b0; sk_ack <= 1'b0;
            // load pipeline: capture -> window -> product, written at bitrev(n)
            if (l1) begin
                l2  <= 1'b1; ln2 <= ln1; lx2 <= lx1; ly2 <= ly1;
                lw2 <= 17'($signed(17'sd16384) - 17'(fm_sin(12'({ln1, 3'b000}) + 12'd1024)));
            end
            if (l2) begin
                automatic logic signed [34:0] pr = 35'(lx2) * $signed({18'd0, lw2});
                automatic logic signed [34:0] pq = 35'(ly2) * $signed({18'd0, lw2});
                f_we <= 1'b1; f_wa <= bitrev(ln2); f_wd <= {W'(pr >>> 15), W'(pq >>> 15)};
            end
            case (st)
                S_CLR: begin                                     // after reset: the levels start at 0
                    l_we <= 1'b1; l_aa <= n; l_wd <= '0;
                    n <= n + 1'b1;
                    if (n == 10'd767) begin st <= S_LOAD; n <= '0; end
                end
                S_LOAD: begin
                    if ((sel ? mv : bv) && n != 10'd512) begin
                        l1  <= 1'b1; ln1 <= n[8:0]; n <= n + 1'b1;
                        lx1 <= sel ? 17'(mx) : 17'($signed({1'b0, bi, 1'b0} - 10'd255)) <<< 6;
                        ly1 <= sel ? 17'sd0  : 17'($signed({1'b0, bq, 1'b0} - 10'd255)) <<< 6;
                        if (n == '0) begin fr_v <= 1'b1; fr_sel <= sel; end
                    end
                    if (n == 10'd512 && !l1 && !l2) begin
                        st <= S_FFT; s <= '0; bf <= '0; ph <= '0; sk_busy <= '0;
                    end
                    // the seek's read: port A is free while loading
                    if (sk_busy == 2'd2) begin sk_ack <= 1'b1; sk_d <= l_qa; sk_busy <= '0; end
                    else if (sk_busy == 2'd1) sk_busy <= 2'd2;
                    else if (sk_req && !sk_ack) begin l_aa <= {1'b0, sk_bin}; sk_busy <= 2'd1; end
                end
                S_FFT: begin
                    ph <= ph + 1'b1;
                    case (ph)
                        3'd0: f_ra <= ia;
                        3'd1: begin
                            f_ra <= ib;
                            wr <= fm_sin(12'({kk, 3'b000}) + 12'd1024);
                            wi <= -fm_sin(12'({kk, 3'b000}));
                        end
                        3'd2: begin ar <= q_re; ai <= q_im; end
                        3'd3: begin
                            br <= q_re; bi_ <= q_im;
                            p_rr <= q_re * wr; p_ii <= q_im * wi; p_ri <= q_re * wi; p_ir <= q_im * wr;
                        end
                        3'd4: begin
                            tr <= W'(t_re >>> 14); ti <= W'(t_im >>> 14);
                        end
                        default: begin                           // 5: write a', then b' next clock (ph 6 -> 0)
                            f_we <= 1'b1; f_wa <= ia; f_wd <= {W'(ar + tr), W'(ai + ti)};
                            ph <= 3'd6;
                            if (ph == 3'd6) begin
                                f_wa <= ib; f_wd <= {W'(ar - tr), W'(ai - ti)};
                                ph <= '0;
                                bf <= bf + 1'b1;
                                if (bf == 8'd255) begin
                                    s <= s + 1'b1;
                                    if (s == 4'd8) begin st <= S_POST; n <= '0; pp <= '0; end
                                end
                            end
                        end
                    endcase
                end
                default: begin                                   // S_POST: 5 clocks a bin
                    pp <= pp + 1'b1;
                    case (pp)
                        3'd0: begin f_ra <= n[8:0]; l_aa <= sel ? {2'b10, n[7:0]} : n; end
                        3'd1: ;                                  // both RAMs read
                        3'd2: pw <= 54'(54'(q_re) * 54'(q_re) + 54'(q_im) * 54'(q_im));
                        3'd3: ;                                  // lq <= log2q(pw)
                        default: begin
                            pp <= '0;
                            l_we <= 1'b1;
                            l_wd <= 13'($signed({1'b0, l_qa}) + 14'(a_df >>> FM_SC_AV_SH));
                            n <= n + 1'b1;
                            if (n == (sel ? 10'd255 : 10'd511)) begin
                                st <= S_LOAD; sel <= !sel; n <= '0; n_frames <= n_frames + 1'b1;
                            end
                        end
                    endcase
                end
            endcase
        end
    end
    // L a clock after the power, ready for pp = 4
    always_ff @(posedge clk) lq <= log2q(pw);
endmodule
