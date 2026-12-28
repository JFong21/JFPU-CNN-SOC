// The on-device learning engine of the learning build (LEARN = 1, guide 50): a Wishbone slave in
// slot 8 (0x1800_0000, 64 KB window) that trains the digit network's last layer (fc, 400 int8
// features -> 10 scores) on the chip, so the SoC can adapt to one person's handwriting from a
// few labelled digits. The accelerator still runs conv1 and conv2; the firmware copies the
// 400 pooled features of each digit into a sample slot here, and this engine does the rest:
// the forward pass, the softmax, the cross-entropy gradient and the weight update, all in
// integers, bit for bit learn/model/odl_ref.py (the spec of its arithmetic, read it first).
//
//   CPU --400 feature bytes--> sample RAM (NSLOT slots x 512 B)
//                                    |  one byte a clock
//                                    v
//   weight RAMs, one per class --> 10 lanes: x * W (forward) or gs[k] * x (update) --> acc[k]
//   (int16, 400 deep)   ^                                                               |
//                       +--- W - ((gs[k] * x + 64) >> 7), written back two clocks later
//                                                                                       v
//      softmax sequencer: max, 2^-u from a 256-entry table, one division, p[k], g[k], gs[k], bias
//
// One training step is a forward pass (400 clocks: every lane does its class's multiply-add on
// the same feature), the softmax (~90 clocks, one class at a time, sharing a few multipliers),
// then the update pass (400 clocks: every lane rewrites its class's weight for the same
// feature). That is 879 clocks a sample, against ~135,000 for the same arithmetic on the core
// (fw/odl_sw.h, guide 50).
//
// Registers (byte offsets in the window; everything acks the next clock):
//   0x0000-0x4FFF RW W[k][i] at k*0x800 + i*4 (k < 10, i < 400): int16 master weights,
//                 sign-extended on read; a write takes bits 15:0
//   0x7000 W CTRL    bit 0 FWD: forward + softmax on slot SLOT, no update
//                    bit 1 TRAIN: EPOCHS passes over slots SLOT .. SLOT+COUNT-1, in order, one
//                    training step each (label from LABEL[slot]); ignored while BUSY
//   0x7000 R STATUS  0 BUSY, 1 DONE (the last command finished; cleared by the next one)
//   0x7004 RW SLOT   [5:0] first slot          0x7008 RW COUNT  [6:0] slots, 1..64
//   0x700C RW EPOCHS [15:0] passes, >= 1
//   0x7010 RW KM [15:0]   0x7014 RW KS [4:0]     softmax: u = (d * KM) >> KS (log2 units, Q8)
//   0x7018 RW LRM [15:0]  0x701C RW LRS [4:0]    weight learning rate: gs = g * LRM >> LRS
//   0x7020 RW BLRM [15:0] 0x7024 RW BLRS [4:0]   bias learning rate
//   0x7028 R  PRED   [3:0] the last sample's prediction (before its update)
//   0x702C R  RIGHT  samples predicted right (before their update) in the last epoch
//   0x7030 R  STEPS  samples the last command processed
//   0x7034 R  CYCLES clocks the last command was busy
//   0x7038 R  ID     0x4F44_4C31 ("ODL1")
//   0x7040-0x7064 R  SCORE[k]  the last sample's scores, sat32(acc >> 7)
//   0x7080-0x70A4 R  PROB[k]   its probabilities, Q15 (32768 = 1.0)
//   0x70C0-0x70E4 RW BIAS[k]   int32 master biases
//   0x7100-0x71FC RW LABEL[s]  [3:0] each slot's label
//   0x8000-0xFFFF RW sample RAM: slot s at 0x8000 + s*0x200, feature i at byte i (any width)
// The weight and sample RAMs belong to the engine while BUSY: CPU reads of them return
// garbage and writes are dropped, so firmware waits for BUSY to drop first. Register writes
// are dropped while BUSY too (LABEL and BIAS included).
// formal/odl defines ODL_ALTOPS: every product becomes an XOR. No control decision in the engine
// depends on a product (phases, counts, slots, write enables are all data-independent), and the
// solver gets nowhere with ten multipliers; the numbers are the block tests' job.
`ifdef ODL_ALTOPS
`define ODL_MUL(a, b) ((a) ^ (b))
`else
`define ODL_MUL(a, b) ((a) * (b))
`endif

module odl #(
    parameter bit RD_REG = 0,           // reads answered from a flop, acked on the second cycle (guide 58)
    parameter int NSLOT = 64,           // sample slots (a power of 2, at most 64)
    parameter int NIN   = 400           // features (400; formal/odl uses 4 to keep steps short)
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        stb,
    input  logic        we,
    input  logic [31:0] adr,
    input  logic [31:0] dat_w,
    input  logic [3:0]  sel,
    output logic        ack,
    output logic [31:0] dat_r,
    output logic        busy
);
    localparam int NOUT = 10;
    localparam int SB = $clog2(NSLOT);
    // RAM depths: 512 weights a class and 128 words a slot at NIN = 400 (smaller NIN, smaller
    // RAMs: the bus addresses above them alias)
    localparam int WAW = $clog2(NIN);
    localparam int XWB = (NIN <= 8) ? 1 : $clog2((NIN + 3) / 4);
    localparam int XAW = SB + XWB;      // sample RAM word address: {slot, word}
    localparam logic [31:0] ID = 32'h4F44_4C31;

    initial if (NSLOT < 2 || NSLOT > 64 || (NSLOT & (NSLOT - 1)) != 0 || NIN < 2 || NIN > 512)
        $fatal(1, "odl: NSLOT must be a power of 2, 2..64, and NIN 2..512");

    // ---- the 2^-f/256 table, Q15: odl_ref.EXP2, round(32768 * 2^(-f/256)) (dv/test_odl.py checks
    //      every entry against it) ---------------------------------------------------------------
    localparam logic [15:0] EXP2 [256] = '{
        16'd32768, 16'd32679, 16'd32591, 16'd32503, 16'd32415, 16'd32327, 16'd32240, 16'd32153,
        16'd32066, 16'd31979, 16'd31893, 16'd31806, 16'd31720, 16'd31635, 16'd31549, 16'd31464,
        16'd31379, 16'd31294, 16'd31209, 16'd31125, 16'd31041, 16'd30957, 16'd30873, 16'd30790,
        16'd30706, 16'd30623, 16'd30541, 16'd30458, 16'd30376, 16'd30293, 16'd30212, 16'd30130,
        16'd30048, 16'd29967, 16'd29886, 16'd29805, 16'd29725, 16'd29644, 16'd29564, 16'd29484,
        16'd29405, 16'd29325, 16'd29246, 16'd29167, 16'd29088, 16'd29009, 16'd28931, 16'd28852,
        16'd28774, 16'd28697, 16'd28619, 16'd28542, 16'd28464, 16'd28388, 16'd28311, 16'd28234,
        16'd28158, 16'd28082, 16'd28006, 16'd27930, 16'd27855, 16'd27779, 16'd27704, 16'd27629,
        16'd27554, 16'd27480, 16'd27406, 16'd27332, 16'd27258, 16'd27184, 16'd27110, 16'd27037,
        16'd26964, 16'd26891, 16'd26818, 16'd26746, 16'd26674, 16'd26601, 16'd26530, 16'd26458,
        16'd26386, 16'd26315, 16'd26244, 16'd26173, 16'd26102, 16'd26031, 16'd25961, 16'd25891,
        16'd25821, 16'd25751, 16'd25681, 16'd25612, 16'd25543, 16'd25474, 16'd25405, 16'd25336,
        16'd25268, 16'd25199, 16'd25131, 16'd25063, 16'd24995, 16'd24928, 16'd24860, 16'd24793,
        16'd24726, 16'd24659, 16'd24593, 16'd24526, 16'd24460, 16'd24394, 16'd24328, 16'd24262,
        16'd24196, 16'd24131, 16'd24066, 16'd24001, 16'd23936, 16'd23871, 16'd23806, 16'd23742,
        16'd23678, 16'd23614, 16'd23550, 16'd23486, 16'd23423, 16'd23359, 16'd23296, 16'd23233,
        16'd23170, 16'd23108, 16'd23045, 16'd22983, 16'd22921, 16'd22859, 16'd22797, 16'd22735,
        16'd22674, 16'd22613, 16'd22552, 16'd22491, 16'd22430, 16'd22369, 16'd22309, 16'd22248,
        16'd22188, 16'd22128, 16'd22068, 16'd22009, 16'd21949, 16'd21890, 16'd21831, 16'd21772,
        16'd21713, 16'd21654, 16'd21595, 16'd21537, 16'd21479, 16'd21421, 16'd21363, 16'd21305,
        16'd21247, 16'd21190, 16'd21133, 16'd21076, 16'd21019, 16'd20962, 16'd20905, 16'd20849,
        16'd20792, 16'd20736, 16'd20680, 16'd20624, 16'd20568, 16'd20513, 16'd20457, 16'd20402,
        16'd20347, 16'd20292, 16'd20237, 16'd20182, 16'd20127, 16'd20073, 16'd20019, 16'd19965,
        16'd19911, 16'd19857, 16'd19803, 16'd19750, 16'd19696, 16'd19643, 16'd19590, 16'd19537,
        16'd19484, 16'd19431, 16'd19379, 16'd19326, 16'd19274, 16'd19222, 16'd19170, 16'd19118,
        16'd19066, 16'd19015, 16'd18963, 16'd18912, 16'd18861, 16'd18810, 16'd18759, 16'd18708,
        16'd18658, 16'd18607, 16'd18557, 16'd18507, 16'd18457, 16'd18407, 16'd18357, 16'd18308,
        16'd18258, 16'd18209, 16'd18160, 16'd18110, 16'd18061, 16'd18013, 16'd17964, 16'd17915,
        16'd17867, 16'd17819, 16'd17770, 16'd17722, 16'd17674, 16'd17627, 16'd17579, 16'd17531,
        16'd17484, 16'd17437, 16'd17390, 16'd17343, 16'd17296, 16'd17249, 16'd17202, 16'd17156,
        16'd17109, 16'd17063, 16'd17017, 16'd16971, 16'd16925, 16'd16879, 16'd16834, 16'd16788,
        16'd16743, 16'd16697, 16'd16652, 16'd16607, 16'd16562, 16'd16518, 16'd16473, 16'd16428
    };

    // ---- bus decode ------------------------------------------------------------------------
    logic        a_w, a_x, a_r;          // weight RAMs, sample RAM, registers
    logic [3:0]  a_k;
    assign a_x = adr[15];
    assign a_w = !adr[15] && adr[14:11] < 4'd10;
    assign a_k = adr[14:11];
    assign a_r = adr[15:12] == 4'h7;

    // ---- registers -------------------------------------------------------------------------
    logic [SB-1:0]  r_slot;
    logic [6:0]     r_count;
    logic [15:0]    r_epochs;
    logic [15:0]    r_km, r_lrm, r_blrm;
    logic [4:0]     r_ks, r_lrs, r_blrs;
    logic [3:0]     label [NSLOT];
    logic signed [31:0] bias [NOUT];
    logic signed [31:0] score [NOUT];
    logic [15:0]    prob [NOUT];
    logic [3:0]     pred;
    logic [15:0]    right, right_ep;
    logic [31:0]    steps, cycles;
    logic           done;

    // ---- engine state ----------------------------------------------------------------------
    typedef enum logic [3:0] {
        IDLE, FWD, FWD_DRAIN, MAXS, EXPS, DIVS, PROBS, UPD, UPD_DRAIN, NEXT
    } st_t;
    st_t st;
    logic           train;              // the command is TRAIN (else FWD)
    logic [SB-1:0]  cur;                // the slot being processed
    logic [6:0]     left;               // slots left in this epoch, counting this one
    logic [15:0]    ep_left;            // epochs left, counting this one
    logic [8:0]     i;                  // feature index the RAMs are being asked for
    logic [5:0]     n;                  // sub-step counter (softmax phases, divider bits)
    logic [3:0]     y;                  // the current sample's label

    // a command waiting a clock to start (go_q, see "the engine") counts as busy already
    logic go_q, go_tr_q;
    assign busy = st != IDLE || go_q;

    // ---- sample RAM: NSLOT x 128 words, one port (the engine's while busy) ------------------
    logic [31:0]    xram [NSLOT << XWB];
    logic [XAW-1:0] x_a;
    logic [31:0]    x_q;
    logic           x_we;
    assign x_a  = busy ? {cur, i[XWB+1:2]} : {adr[SB+8:9], adr[XWB+1:2]};
    assign x_we = stb && we && a_x && !busy;
    always_ff @(posedge clk) begin
        if (x_we) begin
            for (int b = 0; b < 4; b++)
                if (sel[b]) xram[x_a][8*b +: 8] <= dat_w[8*b +: 8];
        end
        x_q <= xram[x_a];
    end

    // the feature byte arriving this clock (the RAM answers one clock after i)
    logic [1:0]          i_lo_q;
    logic signed [7:0]   xb;
    always_ff @(posedge clk) i_lo_q <= i[1:0];
    assign xb = x_q[8*i_lo_q +: 8];

    // ---- weight RAMs: one per class, 512 x 16; port A reads (engine) or the CPU, port B
    //      writes the updated weights back --------------------------------------------------
    logic [8:0]          wa_a, wb_a;
    logic                wb_we;
    logic signed [15:0]  w_q [NOUT];
    logic signed [15:0]  w_new [NOUT];
    assign wa_a = busy ? i : adr[10:2];

    for (genvar k = 0; k < NOUT; k++) begin : g_wram
        logic signed [15:0] wram [1 << WAW];
        logic signed [15:0] q;          // a plain register (not an element of w_q), so synthesis
        logic               a_we;       // sees the RAM's output register and maps it to block RAM
        assign a_we = stb && we && a_w && a_k == 4'(k) && !busy;
        always_ff @(posedge clk) begin
            if (a_we) wram[wa_a[WAW-1:0]] <= dat_w[15:0];
            q <= wram[wa_a[WAW-1:0]];
        end
        assign w_q[k] = q;
        always_ff @(posedge clk)
            if (wb_we) wram[wb_a[WAW-1:0]] <= w_new[k];
    end

    // ---- the lanes: one multiplier each, shared by the forward and the update pass ----------
    //   forward: prod = x * W            update: prod = gs[k] * x
    logic signed [17:0]  gs [NOUT];
    logic signed [25:0]  prod [NOUT];
    logic signed [15:0]  w_d [NOUT];     // the weight that went into prod, for the write-back
    logic signed [35:0]  acc [NOUT];
    logic                v1, v2;         // RAM data valid / product valid (and written back)
    logic [8:0]          i1, i2;         // the feature index travelling with them
    logic                upd_pass;       // the pipeline holds an update pass (else forward)

    always_ff @(posedge clk) begin
        for (int k = 0; k < NOUT; k++) begin
            prod[k] <= upd_pass ? 26'(`ODL_MUL(gs[k], xb)) : 26'(`ODL_MUL(xb, w_q[k]));
            w_d[k]  <= w_q[k];
        end
    end

    // (gs * x + 64) >> 7, then W - that, saturated to int16
    function automatic logic signed [15:0] wupd(input logic signed [15:0] w, input logic signed [25:0] p);
        logic signed [26:0] dw, r;
        dw = (27'(p) + 27'sd64) >>> 7;
        r  = 27'(w) - dw;
        if (r > 27'sd32767)       return 16'sh7FFF;
        else if (r < -27'sd32768) return 16'sh8000;
        else                      return r[15:0];
    endfunction

    always_comb for (int k = 0; k < NOUT; k++) w_new[k] = wupd(w_d[k], prod[k]);
    assign wb_we = v2 && upd_pass;
    assign wb_a  = i2;

    // ---- softmax sequencer state -------------------------------------------------------------
    logic signed [35:0]  amax;
    logic [3:0]          amax_k;
    logic [15:0]         e [NOUT];
    logic [19:0]         ssum;           // sum of e, 32768 .. 327680
    logic [34:0]         rem;            // divider
    logic [19:0]         rcp;            // 2^34 / ssum
    // EXPS pipeline: k0 issues, then d (24 bits), d * KM, u, e
    logic [3:0]          k1, k2, k3;
    logic                ev1, ev2, ev3;
    logic [23:0]         d1;
    logic [39:0]         dm2;
    logic [12:0]         u3;             // 4096 = "16.0 or more": e = 0
    // PROBS pipeline: e * R, p and g, g * rates, gs and the bias step
    logic [3:0]          q1, q2, q3;
    logic                pv1, pv2, pv3;
    logic [35:0]         er1;
    logic signed [17:0]  g2;
    logic signed [33:0]  gl3, gb3;
    // ... then the rate shifts (rounded), and gs and the bias written a clock later. That last
    // stage of class 9 falls in the first clock of the update pass (or NEXT, for a FWD); gs is
    // first used a clock after that, the bias only at the next sample.
    logic [3:0]          q4;
    logic                pv4;
    logic signed [33:0]  gl4, gb4;

    function automatic logic signed [35:0] acc_k(input logic [3:0] k);
        return (k < 4'(NOUT)) ? acc[k] : '0;
    endfunction

    // round half up, arithmetic shift by s (s = 0: unchanged)
    function automatic logic signed [33:0] rsh(input logic signed [33:0] v, input logic [4:0] s);
        logic signed [34:0] t;
        t = (s == 0) ? 35'(v) : (35'(v) + (35'sd1 <<< (s - 5'd1))) >>> s;
        return t[33:0];
    endfunction

    function automatic logic signed [17:0] sat18(input logic signed [33:0] v);
        if (v > 34'sd131071)       return 18'sh1FFFF;
        else if (v < -34'sd131072) return 18'sh20000;
        else                       return v[17:0];
    endfunction

    function automatic logic signed [31:0] bsub(input logic signed [31:0] b, input logic signed [33:0] d);
        logic signed [34:0] r;
        r = 35'(b) - 35'(d);
        if (r > 35'sd2147483647)       return 32'sh7FFF_FFFF;
        else if (r < -35'sd2147483648) return 32'sh8000_0000;
        else                           return r[31:0];
    endfunction

    function automatic logic signed [31:0] sat32(input logic signed [35:0] v);
        if (v > 36'sd2147483647)       return 32'sh7FFF_FFFF;
        else if (v < -36'sd2147483648) return 32'sh8000_0000;
        else                           return v[31:0];
    endfunction

    // the softmax sequencer's combinational steps
    logic signed [36:0]  d_c;
    logic [39:0]         u_c;
    logic [15:0]         ek_c;
    logic [35:0]         r2_c;
    logic [16:0]         p_c;
    logic [15:0]         ep_c;
    always_comb begin
        ep_c = (n < 6'(NOUT)) ? e[n[3:0]] : 16'd0;
        d_c  = 37'(amax) - 37'(acc_k(n[3:0]));
        u_c  = dm2 >> r_ks;
        ek_c = u3[12] ? 16'd0 : (EXP2[u3[7:0]] >> u3[11:8]);
        r2_c = {rem, (n == 6'd0) ? 1'b1 : 1'b0};    // the dividend 2^34's only 1 is its bit 34
        p_c  = 17'((er1 + 36'd262144) >> 19);
    end

    // ---- the engine --------------------------------------------------------------------------
    // A CTRL write is caught in go_q and the engine starts from it a clock later: decoded
    // straight from the bus (address, data bit, write strobe) into the enables of the ~360
    // flops a start loads, it was the learning board's longest path (about 11-12 ns estimated,
    // guide 58). busy covers the waiting clock, so STATUS reads BUSY right away and writes that
    // BUSY drops are dropped then too; DONE clears with the write itself, as before. One more
    // clock per command
    logic go_fwd, go_train;
    assign go_fwd   = stb && we && a_r && adr[11:2] == 10'h000 && dat_w[0] && !busy;
    assign go_train = stb && we && a_r && adr[11:2] == 10'h000 && dat_w[1] && !dat_w[0] && !busy;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            go_q    <= 1'b0;
            go_tr_q <= 1'b0;
        end else begin
            go_q    <= go_fwd || go_train;
            go_tr_q <= go_train;
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= IDLE;
            train <= 1'b0;
            cur <= '0; left <= '0; ep_left <= '0; i <= '0; n <= '0; y <= '0;
            v1 <= 1'b0; v2 <= 1'b0; i1 <= '0; i2 <= '0; upd_pass <= 1'b0;
            for (int k = 0; k < NOUT; k++) begin
                acc[k] <= '0; e[k] <= '0; gs[k] <= '0; score[k] <= '0; prob[k] <= '0;
            end
            amax <= '0; amax_k <= '0; ssum <= '0; rem <= '0; rcp <= '0;
            {ev1, ev2, ev3, pv1, pv2, pv3, pv4} <= '0;
            k1 <= '0; k2 <= '0; k3 <= '0; q1 <= '0; q2 <= '0; q3 <= '0; q4 <= '0;
            gl4 <= '0; gb4 <= '0;
            d1 <= '0; dm2 <= '0; u3 <= '0; er1 <= '0; g2 <= '0; gl3 <= '0; gb3 <= '0;
            pred <= '0; right <= '0; right_ep <= '0; steps <= '0; cycles <= '0; done <= 1'b0;
        end else begin
            if (busy) cycles <= cycles + 32'd1;
            if (go_fwd || go_train) done <= 1'b0;   // DONE clears with the CTRL write (go_q)
            // the lane pipeline: issue (i) -> RAM data (v1, i1) -> product (v2, i2): added to acc
            // (forward) or written back (update) as v2's clock ends
            v2 <= v1;
            i2 <= i1;
            // the PROBS pipeline's last stage (see q4)
            pv4 <= pv3 && st == PROBS;
            q4  <= q3;
            gl4 <= rsh(gl3, r_lrs);
            gb4 <= rsh(gb3, r_blrs);
            if (pv4) gs[q4] <= sat18(gl4);
            if (v2 && !upd_pass)
                for (int k = 0; k < NOUT; k++) acc[k] <= acc[k] + 36'(prod[k]);

            case (st)
            IDLE: begin
                v1 <= 1'b0;
                if (go_q) begin
                    train    <= go_tr_q;
                    cur      <= r_slot;
                    left     <= r_count;
                    ep_left  <= r_epochs;
                    steps    <= '0;
                    cycles   <= '0;
                    right_ep <= '0;
                    done     <= 1'b0;
                    st       <= (go_tr_q && (r_count == 0 || r_epochs == 0)) ? NEXT : FWD;
                    i        <= '0;
                    upd_pass <= 1'b0;
                    y        <= label[r_slot];
                    for (int k = 0; k < NOUT; k++) acc[k] <= 36'(bias[k]);
                    if (go_tr_q && (r_count == 0 || r_epochs == 0)) begin   // nothing to do
                        left    <= '0;
                        ep_left <= '0;
                    end
                end
            end
            // ask for features 0..399, one a clock; the products land in acc three clocks later
            FWD: begin
                v1 <= 1'b1;
                i1 <= i;
                if (i == 9'(NIN - 1)) st <= FWD_DRAIN;
                else                  i  <= i + 9'd1;
            end
            FWD_DRAIN: begin
                v1 <= 1'b0;
                if (!v1 && !v2) begin             // the last product has been added
                    st <= MAXS;
                    n  <= '0;
                end
            end
            // the largest acc (the first on ties: the prediction), and the scores
            MAXS: begin
                if (n == 0 || acc_k(n[3:0]) > amax) begin
                    amax   <= acc_k(n[3:0]);
                    amax_k <= n[3:0];
                end
                score[n[3:0]] <= sat32(acc_k(n[3:0]) >>> 7);
                if (n == 6'(NOUT - 1)) begin
                    st   <= EXPS;
                    n    <= '0;
                    ssum <= '0;
                end else n <= n + 6'd1;
            end
            // e[k] = 2^-u, u = (min(amax - acc[k], 2^24 - 1) * KM) >> KS, one class a clock
            EXPS: begin
                ev1 <= n < 6'(NOUT);
                k1  <= n[3:0];
                d1  <= (d_c > 37'sd16777215) ? 24'hFF_FFFF : d_c[23:0];
                ev2 <= ev1; k2 <= k1;
                dm2 <= `ODL_MUL(40'(d1), 40'(r_km));
                ev3 <= ev2; k3 <= k2;
                u3  <= (u_c >= 40'd4096) ? 13'd4096 : u_c[12:0];
                if (ev3) begin
                    e[k3] <= ek_c;
                    ssum  <= ssum + 20'(ek_c);
                end
                if (n == 6'(NOUT + 3)) begin
                    st  <= DIVS;
                    n   <= 6'd0;
                    rem <= '0;
                end else n <= n + 6'd1;
            end
            // R = 2^34 / S, restoring division, one quotient bit a clock (bits 34..0)
            DIVS: begin
                if (r2_c >= 36'(ssum)) begin
                    rem <= 35'(r2_c - 36'(ssum));
                    if (n >= 6'd15) rcp[34 - n] <= 1'b1;        // quotient bits 19..0
                end else begin
                    rem <= r2_c[34:0];
                    if (n >= 6'd15) rcp[34 - n] <= 1'b0;
                end
                if (n == 6'd34) begin
                    st <= PROBS;
                    n  <= '0;
                end else n <= n + 6'd1;
            end
            // p[k] = (e[k] * R + 2^18) >> 19, g = p - (k == y) * 32768, gs = g * LRM >> LRS,
            // B[k] -= g * BLRM >> BLRS (TRAIN only)
            PROBS: begin
                pv1 <= n < 6'(NOUT);
                q1  <= n[3:0];
                er1 <= `ODL_MUL(36'(ep_c), 36'(rcp));  // e <= 32768, R <= 2^19
                pv2 <= pv1; q2 <= q1;
                if (pv1) prob[q1] <= p_c[15:0];                 // p <= 32768: fits 16 bits
                g2  <= $signed(18'(p_c)) - ((q1 == y) ? 18'sd32768 : 18'sd0);
                pv3 <= pv2; q3 <= q2;
                gl3 <= `ODL_MUL(34'(g2), $signed({18'd0, r_lrm}));
                gb3 <= `ODL_MUL(34'(g2), $signed({18'd0, r_blrm}));
                if (n == 6'(NOUT + 2)) begin
                    pred  <= amax_k;
                    steps <= steps + 32'd1;
                    if (amax_k == y) right_ep <= right_ep + 16'd1;
                    if (train) begin
                        st       <= UPD;
                        i        <= '0;
                        upd_pass <= 1'b1;
                    end else begin
                        st <= NEXT;
                    end
                end else n <= n + 6'd1;
            end
            UPD: begin
                v1 <= 1'b1;
                i1 <= i;
                if (i == 9'(NIN - 1)) st <= UPD_DRAIN;
                else                  i  <= i + 9'd1;
            end
            UPD_DRAIN: begin
                v1 <= 1'b0;
                if (!v1 && !v2) st <= NEXT;       // the last weight has been written back
            end
            // the next sample, the next epoch, or done
            NEXT: begin
                upd_pass <= 1'b0;
                i        <= '0;
                for (int k = 0; k < NOUT; k++) acc[k] <= 36'(bias[k]);
                if (train && left > 7'd1) begin
                    left <= left - 7'd1;
                    cur  <= cur + SB'(1);
                    y    <= label[cur + SB'(1)];
                    st   <= FWD;
                end else if (train && ep_left > 16'd1) begin
                    ep_left  <= ep_left - 16'd1;
                    left     <= r_count;
                    cur      <= r_slot;
                    y        <= label[r_slot];
                    right    <= right_ep;
                    right_ep <= '0;
                    st       <= FWD;
                end else begin
                    right <= right_ep;
                    done  <= 1'b1;
                    st    <= IDLE;
                end
            end
            default: st <= IDLE;
            endcase
        end
    end

    // the bias update, as the PROBS pipeline produces each class's g * BLRM; and the CPU's writes
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int k = 0; k < NOUT; k++) bias[k] <= '0;
        end else if (pv4 && train) begin
            bias[q4] <= bsub(bias[q4], gb4);
        end else if (stb && we && a_r && !busy && adr[11:6] == 6'b000011 && adr[5:2] < 4'd10) begin
            bias[adr[5:2]] <= dat_w;
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            r_slot <= '0; r_count <= 7'd1; r_epochs <= 16'd1;
            r_km <= '0; r_ks <= '0; r_lrm <= '0; r_lrs <= '0; r_blrm <= '0; r_blrs <= '0;
            for (int s = 0; s < NSLOT; s++) label[s] <= '0;
        end else if (stb && we && a_r && !busy) begin
            case (adr[11:2])
                10'h001: r_slot   <= dat_w[SB-1:0];
                10'h002: r_count  <= dat_w[6:0];
                10'h003: r_epochs <= dat_w[15:0];
                10'h004: r_km     <= dat_w[15:0];
                10'h005: r_ks     <= dat_w[4:0];
                10'h006: r_lrm    <= dat_w[15:0];
                10'h007: r_lrs    <= dat_w[4:0];
                10'h008: r_blrm   <= dat_w[15:0];
                10'h009: r_blrs   <= dat_w[4:0];
                default: ;
            endcase
            if (adr[11:8] == 4'h1 && 7'(adr[7:2]) < 7'(NSLOT)) label[adr[7:2]] <= dat_w[3:0];
        end
    end

    // ---- reads: registers now, RAMs from their output the next clock -------------------------
    logic [31:0] reg_q;
    logic        rd_w, rd_x;
    logic [3:0]  rd_k;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            reg_q <= '0; rd_w <= 1'b0; rd_x <= 1'b0; rd_k <= '0;
        end else begin
            rd_w <= stb && !we && a_w;
            rd_x <= stb && !we && a_x;
            rd_k <= a_k;
            reg_q <= '0;
            if (stb && !we && a_r) begin
                casez (adr[11:2])
                    10'h000: reg_q <= {30'd0, done, busy};
                    10'h001: reg_q <= 32'(r_slot);
                    10'h002: reg_q <= 32'(r_count);
                    10'h003: reg_q <= 32'(r_epochs);
                    10'h004: reg_q <= 32'(r_km);
                    10'h005: reg_q <= 32'(r_ks);
                    10'h006: reg_q <= 32'(r_lrm);
                    10'h007: reg_q <= 32'(r_lrs);
                    10'h008: reg_q <= 32'(r_blrm);
                    10'h009: reg_q <= 32'(r_blrs);
                    10'h00A: reg_q <= 32'(pred);
                    10'h00B: reg_q <= 32'(right);
                    10'h00C: reg_q <= steps;
                    10'h00D: reg_q <= cycles;
                    10'h00E: reg_q <= ID;
                    10'b0000_01????: if (adr[5:2] < 4'd10) reg_q <= score[adr[5:2]];
                    10'b0000_10????: if (adr[5:2] < 4'd10) reg_q <= 32'(prob[adr[5:2]]);
                    10'b0000_11????: if (adr[5:2] < 4'd10) reg_q <= bias[adr[5:2]];
                    10'b0001_??????: if (7'(adr[7:2]) < 7'(NSLOT)) reg_q <= 32'(label[adr[7:2]]);
                    default: ;
                endcase
            end
        end
    end
    logic [31:0] rd_now;
    assign rd_now = rd_x ? x_q : rd_w ? {{16{w_q[rd_k][15]}}, w_q[rd_k]} : reg_q;
    // RD_REG (soc_fabric, for 100 MHz, guide 58): every read is answered a clock later, from a
    // flop, so the sample and weight RAMs' clock-to-out and the class mux stop there instead of
    // running on through the bus into the CPU. soc_bus slow_rd acks slot 8's reads on the
    // second cycle then. (The RAMs are not read again meanwhile: the CPU waits for the ack.)
    if (RD_REG) begin : g_rd_reg
        logic rd_q;
        always_ff @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin ack <= 1'b0; rd_q <= 1'b0; end
            else begin
                ack  <= (stb && we) || rd_q;
                rd_q <= stb && !we;
            end
        end
        always_ff @(posedge clk) dat_r <= rd_now;
    end else begin : g_rd_now
        always_ff @(posedge clk or negedge rst_n)
            if (!rst_n) ack <= 1'b0;
            else        ack <= stb;
        assign dat_r = rd_now;
    end
endmodule

`undef ODL_MUL
