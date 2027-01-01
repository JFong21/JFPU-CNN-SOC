// The preamble detector (ab_model.candidates) and the sample ring's writer.
//
// Each sample shifts into a 20-sample window and goes into the ring; then the five positions
// p = 5 nb + ph (nb = the window's first sample) are weighed, one a clock:
//   H = sum ab_wh(ph, k) m[k]   (the four 0.5 us pulses)   T = sum ab_wt(ph, k) m[k]  (all 8 us)
//   pass = H >= hmin && 24 H >= ratio (T - H)      D = 4 H - T
// and go into a 17-position window; the middle one is a candidate if it passes and its D is
// greater than the 8 before it and at least the 8 after it (the window starts full of D_MIN).
//
// A sample is taken only when the candidate FIFO has room for two (one from the positions still in
// the pipeline, one from this sample's) and the ring wouldn't overwrite a sample the engine may
// still read (lo_n: the oldest it needs, when lo_valid).
module ab_pre import ab_pkg::*; #(
    parameter int N0M = 0                     // the sample count after reset, in 2^20s (tests only: the wrap)
)(
    input  logic          clk,
    input  logic          rst_n,
    input  logic          m_valid,
    output logic          m_ready,
    input  logic [8:0]    m,
    input  logic [7:0]    ratio,
    input  logic [15:0]   hmin,
    input  logic          lo_valid,
    input  logic [NW-1:0] lo_n,
    output logic          rw_en,
    output logic [10:0]   rw_addr,
    output logic [8:0]    rw_data,
    output logic [NW-1:0] wcount,
    output logic          c_valid,
    output cand_t         c_data,
    input  logic [8:0]    c_free
);
`include "ab_tables.svh"
    localparam int PW = 20;
    localparam logic signed [17:0] D_MIN = -18'sd131072;

    logic [8:0]    win [PW];
    logic [2:0]    ph;                        // 5: idle
    logic [NW-1:0] nb;                        // the window's first sample
    logic          room;
    logic [4:0]    nfill;                     // samples since reset, up to PW - 1 (the window is full)
    assign room    = !lo_valid || (wcount - lo_n) < NW'(RING - 8);
    assign m_ready = ph == 3'd5 && c_free >= 9'd2 && room;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ph <= 3'd5; nb <= '0; wcount <= NW'(N0M) << 20; nfill <= '0; rw_en <= 1'b0; rw_addr <= '0; rw_data <= '0;
            for (int k = 0; k < PW; k++) win[k] <= '0;
        end else begin
            rw_en <= 1'b0;
            if (m_valid && m_ready) begin
                for (int k = 0; k < PW - 1; k++) win[k] <= win[k + 1];
                win[PW - 1] <= m;
                rw_en <= 1'b1; rw_addr <= wcount[10:0]; rw_data <= m;
                wcount <= wcount + 1'b1;
                if (nfill != 5'(PW - 1)) nfill <= nfill + 1'b1;
                if (nfill == 5'(PW - 1)) begin
                    ph <= 3'd0;
                    nb <= wcount - NW'(PW - 1);
                end
            end else if (ph != 3'd5) begin
                ph <= (ph == 3'd4) ? 3'd5 : ph + 1'b1;
            end
        end
    end

    // ---- stage 1: the sums --------------------------------------------------------------------
    logic          v1;
    logic [NW-1:0] n1;
    logic [2:0]    ph1;
    logic [13:0]   h1;
    logic [15:0]   t1;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin v1 <= 1'b0; n1 <= '0; ph1 <= '0; h1 <= '0; t1 <= '0; end
        else begin
            v1 <= ph != 3'd5;
            if (ph != 3'd5) begin
                automatic logic [13:0] hs = '0;
                automatic logic [15:0] ts = '0;
                for (int k = 0; k < PW; k++) begin
                    automatic logic [6:0] a = 7'(ph) * 7'd20 + 7'(k);
                    hs = hs + 14'(win[k]) * 14'(ab_wh(a));
                    ts = ts + 16'(win[k]) * 16'(ab_wt(a));
                end
                h1 <= hs; t1 <= ts; n1 <= nb; ph1 <= ph;
            end
        end
    end

    // ---- stage 2: pass, D -----------------------------------------------------------------------
    logic                v2, p2;
    logic [NW-1:0]       n2;
    logic [2:0]          ph2;
    logic [13:0]         h2;
    logic signed [17:0]  d2;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin v2 <= 1'b0; p2 <= 1'b0; n2 <= '0; ph2 <= '0; h2 <= '0; d2 <= '0; end
        else begin
            v2 <= v1;
            if (v1) begin
                automatic logic [15:0] l = t1 - 16'(h1);
                p2  <= {2'b0, h1} >= hmin && 24'(h1) * 24'd24 >= 24'(ratio) * 24'(l);
                d2  <= $signed(18'({h1, 2'b00})) - $signed({2'b00, t1});
                n2  <= n1; ph2 <= ph1; h2 <= h1;
            end
        end
    end

    // ---- stage 3: the peak window ------------------------------------------------------------------
    localparam int PWN = 2 * W + 1;
    logic signed [17:0] dq [PWN];
    logic               pq [PWN];
    logic [13:0]        hq [PWN];
    logic [NW-1:0]      nq [PWN];
    logic [2:0]         phq [PWN];
    logic               peak, judge;
    always_comb begin
        peak = pq[W];
        for (int k = 1; k <= W; k++) begin
            if (!(dq[W] > dq[W - k]))  peak = 1'b0;
            if (!(dq[W] >= dq[W + k])) peak = 1'b0;
        end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int k = 0; k < PWN; k++) begin dq[k] <= D_MIN; pq[k] <= 1'b0; hq[k] <= '0; nq[k] <= '0; phq[k] <= '0; end
            c_valid <= 1'b0; c_data <= '0; judge <= 1'b0;
        end else begin
            c_valid <= 1'b0;
            judge   <= v2;
            if (v2) begin
                for (int k = 0; k < PWN - 1; k++) begin
                    dq[k] <= dq[k + 1]; pq[k] <= pq[k + 1]; hq[k] <= hq[k + 1]; nq[k] <= nq[k + 1]; phq[k] <= phq[k + 1];
                end
                dq[PWN - 1] <= d2; pq[PWN - 1] <= p2; hq[PWN - 1] <= h2; nq[PWN - 1] <= n2; phq[PWN - 1] <= ph2;
            end
            // the middle is judged the clock after each shift (its last neighbour just came in)
            if (judge && peak) begin
                c_valid <= 1'b1;
                c_data  <= '{n: nq[W], ph: phq[W], h: hq[W]};
            end
        end
    end
endmodule
