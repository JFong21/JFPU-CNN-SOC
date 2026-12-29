// Delay-and-sum beamformer, beam power and direction of arrival.
//
// For every new set of NMIC samples, compute all NBEAM beams. Beam b points at
// BF_ANG0 + b*BF_ANG_STEP degrees: each mic is delayed by the time a sound from that direction
// reaches it early (a fractional number of samples from delay_tab.hex), and the eight delayed
// signals are averaged. Sound from the beam's direction adds up in phase; from elsewhere it
// partly cancels. The beam with the most power over a block is the direction of arrival.
//
// Fractional delays use linear interpolation between the two neighbouring samples:
//   x(n - k - f) ~ x0 + f * (x1 - x0),  x0 = x[n-k], x1 = x[n-k-1], f in [0, 1)
// Good enough here because our audio (< 5 kHz) is slow compared with the 48.8 kHz sample rate.
//
// One term per clock: NBEAM * NMIC = 296 (line) or 576 (ring) clocks per sample, of 2048.
// Pipeline: c0 delay ROM -> c1 two history reads -> c2 x1-x0 -> c3 (x1-x0)*f -> c4 accumulate
//           -> c5 beam sample, square, audio tap -> c6 power accumulate -> c7 argmax
module beamformer import bf_pkg::*; #(
    parameter     DELAY_INIT = "delay_tab.hex",
    parameter int BLOCK_LOG2 = 11,
    parameter int NBEAM      = BF_NBEAM,   // 37 for the line, 72 for the ring (rtl/snd_track.sv)
    localparam int BW        = $clog2(NBEAM)  // beam index width: 6 for 37, 7 for 72
)(
    input  logic                         clk,
    input  logic                         rst_n,
    input  logic                         in_v,
    input  logic [$clog2(BF_NMIC)-1:0]   in_ch,
    input  logic signed [15:0]           in_y,
    input  logic [BW-1:0]                   audio_sel,    // which beam to tap for audio
    output logic                         audio_v,
    output logic signed [15:0]           audio_y,
    output logic [BW-1:0]                   audio_beam,
    output logic                         pass_done,    // all beams of one sample done
    output logic                         block_done,   // with pass_done: a block finished
    output logic [BW-1:0]                   doa,          // beam with the most power, last block
    output logic [31:0]                  doa_pow,      // its mean power
    input  logic [BW-1:0]                   pow_idx,      // read port into the last block's powers
    output logic [31:0]                  pow_q,        // one clock later
    // every beam sample, for the testbench
    output logic                         beam_v,
    output logic [BW-1:0]                   beam_b,
    output logic signed [15:0]           beam_y
);
    localparam int CHW = $clog2(BF_NMIC);
    localparam int HW  = $clog2(BF_HIST);
    localparam int DW  = HW + BF_DLY_FRAC;        // 13-bit Q5.8 delays

    // ---- history: two copies so both interpolation taps read in one clock ------------
    logic signed [15:0] hist0 [2 ** (CHW + HW)];
    logic signed [15:0] hist1 [2 ** (CHW + HW)];
    logic [DW-1:0]      dtab  [2 ** (BW + CHW)];
    initial begin
        for (int i = 0; i < 2 ** (CHW + HW); i++) begin
            hist0[i] = '0;
            hist1[i] = '0;
        end
        $readmemh(DELAY_INIT, dtab);
    end

    logic [HW-1:0] wptr, newest;
    logic          go;
    always_ff @(posedge clk) begin
        if (in_v) begin
            hist0[{in_ch, wptr}] <= in_y;
            hist1[{in_ch, wptr}] <= in_y;
        end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wptr <= '0; newest <= '0; go <= 1'b0;
        end else begin
            go <= 1'b0;
            if (in_v && &in_ch) begin
                newest <= wptr;
                wptr   <= wptr + 1'b1;
                go     <= 1'b1;
            end
        end
    end

    // ---- c0: issue (beam, mic) and read the delay ROM ---------------------------------
    logic           iss;
    logic [BW-1:0]     ib;
    logic [CHW-1:0] im;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            iss <= 1'b0; ib <= '0; im <= '0;
        end else if (go) begin
            iss <= 1'b1; ib <= '0; im <= '0;
        end else if (iss) begin
            im <= im + 1'b1;
            if (&im) begin
                ib <= ib + 1'b1;
                if (ib == BW'(NBEAM - 1)) iss <= 1'b0;
            end
        end
    end

    logic [DW-1:0] d_q;
    always_ff @(posedge clk) d_q <= dtab[{ib, im}];

    // tags for stages 1..4
    logic [4:1]     v, first, last;
    logic [BW-1:0]     tb [4:1];
    logic [CHW-1:0] tm [4:1];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            v <= '0; first <= '0; last <= '0;
            for (int i = 1; i <= 4; i++) begin tb[i] <= '0; tm[i] <= '0; end
        end else begin
            v     <= {v[3:1], iss};
            first <= {first[3:1], im == '0};
            last  <= {last[3:1], &im};
            tb[1] <= ib; tb[2] <= tb[1]; tb[3] <= tb[2]; tb[4] <= tb[3];
            tm[1] <= im; tm[2] <= tm[1]; tm[3] <= tm[2]; tm[4] <= tm[3];
        end
    end

    // ---- c1: read x[n-k] and x[n-k-1] ------------------------------------------------
    logic [HW-1:0]          k1;
    logic signed [15:0]     x0_q, x1_q;
    logic [BF_DLY_FRAC-1:0] f2;
    assign k1 = d_q[DW-1:BF_DLY_FRAC];
    always_ff @(posedge clk) begin
        x0_q <= hist0[{tm[1], newest - k1}];
        x1_q <= hist1[{tm[1], newest - k1 - 1'b1}];
        f2   <= d_q[BF_DLY_FRAC-1:0];
    end

    // ---- c2: x1 - x0 ------------------------------------------------------------------
    // its own clock: the history RAM's clock-to-out, the 17-bit subtract and the multiplier's
    // input setup were too much for one 10 ns clock in the detector board build (Vivado:
    // hist0 -> p3's A input, -0.38 ns, guide 68)
    logic signed [16:0]               dx_q;
    logic signed [15:0]               x0_2;
    logic [BF_DLY_FRAC-1:0]           f3;
    always_ff @(posedge clk) begin
        dx_q <= {x1_q[15], x1_q} - {x0_q[15], x0_q};
        x0_2 <= x0_q;
        f3   <= f2;
    end

    // ---- c3: (x1 - x0) * f -----------------------------------------------------------
    logic signed [16+BF_DLY_FRAC+1:0] p3;
    logic signed [15:0]               x0_3;
    always_ff @(posedge clk) begin
        p3   <= dx_q * $signed({1'b0, f3});
        x0_3 <= x0_2;
    end

    // ---- c4: interpolated term, sum over mics ----------------------------------------
    logic signed [19:0] sum;
    logic               bv;
    logic [BW-1:0]         bb;
    logic signed [15:0] by;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sum <= '0; bv <= 1'b0; bb <= '0; by <= '0;
        end else begin
            logic signed [19:0] term, s;
            bv <= 1'b0;
            if (v[4]) begin
                term = 20'(x0_3) + 20'(p3 >>> BF_DLY_FRAC);
                s    = (first[4] ? 20'sd0 : sum) + term;
                sum <= s;
                if (last[4]) begin
                    bv <= 1'b1;
                    bb <= tb[4];
                    by <= 16'(s >>> 3);
                end
            end
        end
    end
    assign beam_v = bv;
    assign beam_b = bb;
    assign beam_y = by;

    // ---- c5: square, audio tap -------------------------------------------------------
    logic        sv;
    logic [BW-1:0]  sb;
    logic [31:0] sq;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sv <= 1'b0; sb <= '0; sq <= '0;
            audio_v <= 1'b0; audio_y <= '0; audio_beam <= '0;
        end else begin
            sv      <= bv;
            sb      <= bb;
            sq      <= 32'(by) * 32'(by);        // sign-extend first, then square
            audio_v <= bv && bb == audio_sel;
            if (bv && bb == audio_sel) begin
                audio_y    <= by;
                audio_beam <= bb;
            end
        end
    end

    // ---- c6: power per beam over a block; c7: argmax at the block's last sample ---------
    // The accumulator read (an NBEAM-way mux) happens in c5, the add and the mean in c6, the
    // compare against the best so far in c7: three short paths instead of one long one.
    localparam int PW = 32 + BLOCK_LOG2;
    logic [PW-1:0]          pacc [NBEAM];
    logic [PW-1:0]          prd;           // c5: this beam's running sum (0 at a block start)
    logic [31:0]            pres [NBEAM];
    logic [BLOCK_LOG2-1:0]  scnt;
    logic                   v6, blk6, last6;
    logic [BW-1:0]             b6;
    logic [31:0]            r6;
    logic [BW-1:0]             best;
    logic [31:0]            bestv;

    always_ff @(posedge clk) prd <= (scnt == '0) ? PW'(0) : pacc[bb];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            scnt <= '0; v6 <= 1'b0; blk6 <= 1'b0; last6 <= 1'b0; b6 <= '0; r6 <= '0;
            pacc <= '{default: '0};
        end else begin
            logic [PW-1:0] a;
            v6 <= sv;
            if (sv) begin
                a = prd + PW'(sq);
                pacc[sb] <= a;
                r6    <= (a >> BLOCK_LOG2) > PW'(32'hFFFF_FFFF) ? 32'hFFFF_FFFF : 32'(a >> BLOCK_LOG2);
                b6    <= sb;
                blk6  <= &scnt;
                last6 <= sb == BW'(NBEAM - 1);
                if (sb == BW'(NBEAM - 1)) scnt <= scnt + 1'b1;
            end
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            best <= '0; bestv <= '0;
            doa <= BW'(NBEAM / 2); doa_pow <= '0;
            pass_done <= 1'b0; block_done <= 1'b0;
            pres <= '{default: '0};
        end else begin
            logic [BW-1:0]  nb;
            logic [31:0] nbv;
            nb  = best;
            nbv = bestv;
            pass_done  <= 1'b0;
            block_done <= 1'b0;
            if (v6) begin
                if (blk6) begin
                    pres[b6] <= r6;
                    if (b6 == '0 || r6 > bestv) begin
                        nb  = b6;
                        nbv = r6;
                    end
                    best  <= nb;
                    bestv <= nbv;
                end
                if (last6) begin
                    pass_done <= 1'b1;
                    if (blk6) begin
                        block_done <= 1'b1;
                        doa        <= nb;
                        doa_pow    <= nbv;
                    end
                end
            end
        end
    end

    always_ff @(posedge clk) pow_q <= pres[pow_idx < BW'(NBEAM) ? pow_idx : '0];
endmodule
