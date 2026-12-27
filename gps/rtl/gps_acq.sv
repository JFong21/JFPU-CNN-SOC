// Acquisition engine: finds a satellite's code delay and Doppler in a snapshot of the input.
//
// gps_core captures 16 ms of samples into the snapshot RAM. A search for one PRN then tries
// nbins carrier frequencies (fstart, fstart + fstep, ...) and, for each, nblk blocks of
// LANES code delays. One pass = one frequency x one block: the snapshot is read once, wiped
// by the carrier NCO, and every lane correlates it with the reference code at its own delay
// (lane j: d0 + j samples):
//
//   snapshot ──x e^-j(NCO)──► I',Q' ─┬─► lane 0   acc += ±I', ±Q'   (code r[n - d0])
//                                    ├─► lane 1                     (code r[n - d0 - 1])
//                                    ...            a shift register delays the code
//                                    └─► lane 127
//
// The reference code r[m] (m = 0..2047, one code period at 2.048 MHz) is chip (m*1023)>>11,
// written into a small RAM by the C/A generator before the passes start. At the end of each
// millisecond the lanes' sums move to a shift register that a serializer empties (one lane a
// clock) into the non-coherent sums ncoh[j] += (I^2 + Q^2) >> 4, so k_ms milliseconds add up
// without phase. After the last millisecond each cell is compared with the best so far
// (strictly greater: the first maximum in scan order wins) and added to a 48-bit total, for the
// firmware's peak-to-mean test.
//
// A pass takes 2048 * k_ms + LANES clocks; the serializer runs alongside the next pass.
// Bit exact with gps/model/gpshw.py acq_search().
module gps_acq
    import gps_pkg::*;
(
    input  logic               clk,
    input  logic               rst_n,
    // snapshot RAM write port (gps_core's capture)
    input  logic               snap_we,
    input  logic [14:0]        snap_wa,
    input  logic [3:0]         snap_wd,
    // search
    input  logic               go,
    input  logic [5:0]         prn,
    input  logic [4:0]         k_ms,      // 1..16
    input  logic [31:0]        fstart,
    input  logic [31:0]        fstep,
    input  logic [5:0]         nbins,     // 1..63
    input  logic [10:0]        dstart,
    input  logic [4:0]         nblk,      // 1..16
    output logic               busy,
    output logic [31:0]        peak,
    output logic [10:0]        peak_d,
    output logic [5:0]         peak_b,
    output logic [47:0]        total
);
    localparam int LB = $clog2(LANES);

    // ---- memories
    logic [3:0] snap [32768];
    logic [3:0] snap_q;
    logic [14:0] snap_ra;
    always_ff @(posedge clk) begin
        if (snap_we) snap[snap_wa] <= snap_wd;
        snap_q <= snap[snap_ra];
    end

    logic       code [2048];
    logic       code_q, code_we, code_wd;
    logic [10:0] code_wa, code_ra;
    always_ff @(posedge clk) begin
        if (code_we) code[code_wa] <= code_wd;
        code_q <= code[code_ra];
    end

    logic [31:0] ncoh [LANES];

    // ---- control
    typedef enum logic [2:0] {IDLE, FILL, SETTLE, PASS, DRAIN} st_t;
    st_t st;
    logic [5:0]  b;
    logic [4:0]  blk;
    logic [31:0] fcw, th;
    logic [10:0] d0;
    logic [10:0] fill_frac;
    logic signed [15:0] pos;        // -(LANES-1) .. 2048*k_ms - 1 (stage A)
    logic        gen_chip;

    logic [11:0] fill_sum;
    logic [10:0] fill_m;
    assign fill_sum = {1'b0, fill_frac} + 12'd1023;
    gps_ca u_ca (.clk, .init (go && st == IDLE), .step (st == FILL && fill_sum[11]), .mask (g2_mask(prn)),
                 .chip (gen_chip));

    logic [15:0] npos;              // samples in a pass
    assign npos = {k_ms, 11'd0};

    // stage B: the read data of stage A's addresses
    logic              vb;          // a code chip is arriving
    logic signed [15:0] posb;
    logic [2:0]        thb;
    logic [LANES-1:0]  sr;           // sr[j]: lane j's code chip
    logic signed [15:0] sh_i [LANES], sh_q [LANES];

    // serializer
    logic [LB:0]       s_n;          // lanes left to serialize
    logic [LB-1:0]     s_j;
    logic              s_first, s_last;
    logic [10:0]       s_d0;
    logic [5:0]        s_b;
    logic              p1_v, p2_v;
    logic [31:0]       p1_ii, p1_qq;
    logic [LB-1:0]     p1_j, p2_j;
    logic              p1_first, p1_last, p2_first, p2_last;
    logic [10:0]       p1_d0, p2_d0;
    logic [5:0]        p1_b, p2_b;
    logic [31:0]       p2_p;
    logic              have;

    assign busy = (st != IDLE);
    assign code_ra = 11'(pos) - d0;
    assign snap_ra = 15'(pos);

    logic signed [2:0] xi, xq;
    logic signed [4:0] wi, wq;
    assign xi = smag(snap_q[3], snap_q[2]);
    assign xq = smag(snap_q[1], snap_q[0]);
    assign wi = wipe_i(xi, xq, thb);
    assign wq = wipe_q(xi, xq, thb);

    // the pass (d0, bin) that stage B's samples belong to
    logic [10:0] d0_b;
    logic [5:0]  b_b;
    always_ff @(posedge clk) begin
        if (st == PASS) begin
            d0_b <= d0;
            b_b  <= b;
        end
    end

    // ---- stage C: the RAM outputs wiped and registered, so the 128 lane adders start from
    // flops (RAM clock-to-out + wipe + a 16-bit add was the engine's slowest path)
    logic              vc, codec;
    logic signed [15:0] posc;
    logic signed [4:0] wic, wqc;
    logic [10:0]       d0_c;
    logic [5:0]        b_c;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            vc <= 1'b0; posc <= '0; wic <= '0; wqc <= '0; codec <= 1'b0; d0_c <= '0; b_c <= '0;
        end else begin
            vc <= vb; posc <= posb; wic <= wi; wqc <= wq; codec <= code_q; d0_c <= d0_b; b_c <= b_b;
        end
    end

    logic sample_b, boundary;
    assign sample_b = vc && (posc >= 0);
    assign boundary = sample_b && (posc[10:0] == 11'h7FF);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= IDLE; b <= '0; blk <= '0; fcw <= '0; th <= '0; d0 <= '0; fill_frac <= '0;
            pos <= '0; code_we <= 1'b0; code_wa <= '0; code_wd <= 1'b0;
            fill_m <= '0; vb <= 1'b0; posb <= '0; thb <= '0;
            peak <= '0; peak_d <= '0; peak_b <= '0; total <= '0; have <= 1'b0;
            s_n <= '0; s_j <= '0; s_first <= 1'b0; s_last <= 1'b0; s_d0 <= '0; s_b <= '0;
            p1_v <= 1'b0; p2_v <= 1'b0; p1_ii <= '0; p1_qq <= '0; p2_p <= '0;
            p1_j <= '0; p2_j <= '0; p1_first <= 1'b0; p1_last <= 1'b0; p2_first <= 1'b0;
            p2_last <= 1'b0; p1_d0 <= '0; p2_d0 <= '0; p1_b <= '0; p2_b <= '0;
            sr <= '0;
        end else begin
            code_we <= 1'b0;
            vb      <= 1'b0;
            case (st)
            IDLE: if (go) begin
                fill_frac <= '0;
                fill_m    <= '0;
                peak <= '0; peak_d <= '0; peak_b <= '0; total <= '0; have <= 1'b0;
                b <= '0; blk <= '0;
                st <= FILL;
            end
            FILL: begin
                // r[m] = chip (m * 1023) >> 11: the generator steps when the fraction wraps
                code_we   <= 1'b1;
                code_wd   <= gen_chip;
                code_wa   <= fill_m;
                fill_m    <= fill_m + 11'd1;
                fill_frac <= fill_sum[10:0];
                if (fill_m == 11'd2047) st <= SETTLE;
            end
            SETTLE: begin
                // the last code bit is written this clock
                st  <= PASS;
                fcw <= fstart;
                th  <= '0;
                d0  <= dstart;
                pos <= -16'(LANES - 1);
            end
            PASS: begin
                // stage A: position pos (the RAM addresses come from it, below)
                vb      <= 1'b1;
                posb    <= pos;
                thb     <= th[31:29];
                if (pos >= 0) th <= th + fcw;
                if (pos == $signed(npos) - 16'sd1) begin
                    // next pass
                    pos <= -16'(LANES - 1);
                    th  <= '0;
                    if (blk == nblk - 5'd1) begin
                        blk <= '0;
                        d0  <= dstart;
                        if (b == nbins - 6'd1) st <= DRAIN;
                        else begin
                            b   <= b + 6'd1;
                            fcw <= fcw + fstep;
                        end
                    end else begin
                        blk <= blk + 5'd1;
                        d0  <= d0 + 11'(LANES);
                    end
                end else
                    pos <= pos + 16'sd1;
            end
            DRAIN: if (!vb && !vc && s_n == 0 && !p1_v && !p2_v) st <= IDLE;
            default: st <= IDLE;
            endcase

            // ---- stage C: the code shift register (the lanes are below)
            if (vc) sr <= {sr[LANES-2:0], codec};
            // ---- serializer: one lane a clock out of the shift register
            if (boundary) begin
                s_n     <= (LB + 1)'(LANES);
                s_j     <= '0;
                s_first <= (posc[15:11] == 5'd0);
                s_last  <= (posc[15:11] == k_ms - 5'd1);
                s_d0    <= d0_c;
                s_b     <= b_c;
            end else if (s_n != 0) begin
                s_n <= s_n - 1'b1;
                s_j <= s_j + 1'b1;
            end
            p1_v <= (s_n != 0) && !boundary;
            p1_ii <= 32'($signed(sh_i[0]) * $signed(sh_i[0]));
            p1_qq <= 32'($signed(sh_q[0]) * $signed(sh_q[0]));
            p1_j <= s_j; p1_first <= s_first; p1_last <= s_last; p1_d0 <= s_d0; p1_b <= s_b;
            p2_v <= p1_v;
            p2_p <= (p1_first ? 32'd0 : ncoh[p1_j]) + ((p1_ii + p1_qq) >> 4);
            p2_j <= p1_j; p2_first <= p1_first; p2_last <= p1_last; p2_d0 <= p1_d0; p2_b <= p1_b;
            if (p2_v) begin
                ncoh[p2_j] <= p2_p;
                if (p2_last) begin
                    total <= total + 48'(p2_p);
                    if (!have || p2_p > peak) begin
                        have   <= 1'b1;
                        peak   <= p2_p;
                        peak_d <= p2_d0 + 11'(p2_j);
                        peak_b <= p2_b;
                    end
                end
            end
        end
    end

    // ---- the lanes: lane j correlates with the code delayed j more samples
    logic [LANES-1:0] lane_c;
    assign lane_c = {sr[LANES-2:0], codec};      // the shift register after this sample's push
    logic shift;
    assign shift = !boundary && (s_n != 0);
    for (genvar j = 0; j < LANES; j++) begin : g_lane
        logic signed [15:0] acc_i, acc_q, ni, nq;
        assign ni = lane_c[j] ? acc_i - 16'(wic) : acc_i + 16'(wic);
        assign nq = lane_c[j] ? acc_q - 16'(wqc) : acc_q + 16'(wqc);
        always_ff @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin
                acc_i <= '0; acc_q <= '0;
            end else if (sample_b) begin
                acc_i <= boundary ? 16'sd0 : ni;
                acc_q <= boundary ? 16'sd0 : nq;
            end
        end
        // the shift register the serializer empties from lane 0
        always_ff @(posedge clk) begin
            if (boundary) begin
                sh_i[j] <= ni;
                sh_q[j] <= nq;
            end else if (shift) begin
                sh_i[j] <= (j == LANES - 1) ? 16'sd0 : sh_i[(j + 1) % LANES];
                sh_q[j] <= (j == LANES - 1) ? 16'sd0 : sh_q[(j + 1) % LANES];
            end
        end
    end

endmodule
