// The denoiser's network, one multiply-accumulate per clock. Bit exact with dnmodel.net_step.
//
//   features x (85, int)  --dense 85->64, tanh-->  a (64, Q14)
//   a, h (128, Q14)       --GRU-->                 h' (128, Q14)      (gates r, z, n)
//   h'                    --dense 128->85, sigmoid-->  g (85, Q14)    one gain per bin
//
// Every output value is one "job": acc = bias + sum of weight * input over one or two segments,
// then the job's finish step. The weights sit in one ROM in exactly the order the jobs use them
// and the biases in another, so both addresses only ever count up (model/gen.py writes them):
//   dense 1  job j = 0..63:  segment x[0..84]                 finish: a[j] = tanh(acc >> SH1)
//   GRU unit j = 0..127, four jobs:
//            r:  a[0..63] then h[0..127]     z: the same      n: a[0..63]      hn: h[0..127]
//            then the unit's element step (E0..E6):
//              r = sig(ar), z = sig(az), n = tanh(an + r * ahn), h'[j] = n + z (h[j] - n)
//   dense 2  job j = 0..84:  segment h'[0..127]               finish: g[j] = sig(acc >> SH2)
// Accumulators are DN_ACC_W = 40 bits (wrapping, never reached in practice); pre-activations are
// rounded, shifted to Q10 and clamped to 18 bits; tanh and sigmoid are one 8192 x 16 table
// (index = pre >> 2, clamped to +-8.0).
// The GRU state is two banks of a 256-word RAM: a frame reads bank hb and writes bank !hb, then
// swaps. After reset the engine clears both banks (CLR, 256 clocks) before its first frame.
//
// Pipeline of the multiply-accumulate: clock 0 the addresses, 1 the RAM/ROM outputs, 2 the
// product register, 3 the accumulator. A job's finish waits for the pipeline to drain.
// About 96,000 clocks a frame (90,048 weights + ~6 clocks per job).
module dn_nn import dn_pkg::*; #(
    parameter W_INIT   = "dn_w.hex",
    parameter B_INIT   = "dn_b.hex",
    parameter ACT_INIT = "dn_act.hex"
)(
    input  logic               clk,
    input  logic               rst_n,
    input  logic               start,
    output logic               busy,          // includes the clear after reset
    output logic               done,
    input  logic               x_we,          // features, written while idle
    input  logic [6:0]         x_wa,
    input  logic signed [15:0] x_wd,
    input  logic [6:0]         g_ra,          // gains, read while idle (data one clock later)
    output logic [15:0]        g_q
);
    localparam int AW  = DN_ACC_W;
    localparam int PW  = DN_PRE_W;
    localparam int WA  = $clog2(DN_NW + 1);
    localparam int BA  = $clog2(DN_NBIAS + 1);
    localparam int NB  = DN_NB;
    localparam int DI  = DN_DIN;
    localparam int DH  = DN_DH;
    localparam int LH  = DN_LUT_LOG2 - 1;     // table half size: 2**LH entries each side

    // ---- memories ------------------------------------------------------------------------------
    logic [WA-1:0]      wa;
    logic [BA-1:0]      ba;
    logic signed [7:0]  wq;
    logic signed [31:0] bq;
    logic [DN_LUT_LOG2:0] aa;
    logic signed [15:0] aq;
    dn_rom #(.AW (WA), .DW (8), .DEPTH (DN_NW), .INIT (W_INIT)) u_w (.clk, .ra (wa), .rq (wq));
    dn_rom #(.AW (BA), .DW (32), .DEPTH (DN_NBIAS), .INIT (B_INIT)) u_b (.clk, .ra (ba), .rq (bq));
    dn_rom #(.AW (DN_LUT_LOG2 + 1), .DW (16), .INIT (ACT_INIT)) u_act (.clk, .ra (aa), .rq (aq));

    logic signed [15:0] xram [128];
    logic signed [15:0] a1ram [DI];
    logic signed [15:0] hram [2 * DH];
    logic [15:0]        gram [128];
    logic [6:0]         xa;
    logic [5:0]         a1a;
    logic [7:0]         ha;
    logic signed [15:0] xq, a1q, hq;
    logic               a1_we, h_we, g_we;
    logic [7:0]         h_wa;
    logic [6:0]         g_wa;
    logic [5:0]         a1_wa;
    logic signed [15:0] a1_wd, h_wd;
    logic [15:0]        g_wd;
    always_ff @(posedge clk) begin
        if (x_we) xram[x_wa] <= x_wd;
        if (a1_we) a1ram[a1_wa] <= a1_wd;
        if (h_we) hram[h_wa] <= h_wd;
        if (g_we) gram[g_wa] <= g_wd;
        xq  <= xram[xa];
        a1q <= a1ram[a1a];
        hq  <= hram[ha];
        g_q <= gram[g_ra];
    end

    // ---- helpers -----------------------------------------------------------------------------------
    function automatic logic signed [PW-1:0] pre_of(input logic signed [AW-1:0] a, input int s);
        logic signed [AW:0] r;
        r = (s == 0) ? (AW+1)'(a) : ((AW+1)'(a) + ((AW+1)'(1) <<< (s - 1))) >>> s;
        if (r > (AW+1)'((1 << (PW - 1)) - 1)) return PW'((1 << (PW - 1)) - 1);
        if (r < -(AW+1)'(1 << (PW - 1)))      return PW'(-(1 << (PW - 1)));
        return PW'(r);
    endfunction
    function automatic logic [DN_LUT_LOG2-1:0] lut_idx(input logic signed [PW:0] p);
        logic signed [PW:0] i;
        i = p >>> 2;
        if (i > (PW+1)'((1 << LH) - 1)) i = (PW+1)'((1 << LH) - 1);
        if (i < -(PW+1)'(1 << LH))      i = -(PW+1)'(1 << LH);
        return DN_LUT_LOG2'(i + (PW+1)'(1 << LH));
    endfunction

    // ---- control ---------------------------------------------------------------------------------
    typedef enum logic [3:0] {CLR, IDLE, BIAS, BIAS2, DOT, DRAIN, FIN, FINA, FIN2,
                              E0, E1, E2, E3, E4, E5, E6} st_t;
    typedef enum logic [1:0] {P_FC1, P_GRU, P_FC2} ph_t;
    typedef enum logic [1:0] {S_X, S_A, S_H, S_HN} src_t;
    st_t            st;
    ph_t            ph;
    logic [7:0]     j;                 // output unit
    logic [1:0]     q;                 // GRU job: 0 r, 1 z, 2 n, 3 hn
    logic           seg;               // second segment (h) of an r or z job
    logic [7:0]     i;                 // index within the segment
    logic [2:0]     dr;
    logic           hb;                // GRU bank read this frame
    src_t           src;
    logic signed [AW-1:0] acc, ar, az, an;
    logic signed [15:0]   r_q, z_q, n_q, h_old;
    logic signed [36:0]   em;
    logic signed [PW-1:0] pre_q, pr_q, pz_q, pn_q, phn_q;   // registered pre-activations
    logic signed [PW:0]   npre_q;

    // segment shape of the current job
    logic [7:0] seg_len;
    logic       last_seg;
    always_comb begin
        seg_len  = 8'(DH);
        last_seg = 1'b1;
        src      = S_H;
        case (ph)
            P_FC1: begin seg_len = 8'(NB); src = S_X; end
            P_GRU: begin
                if (q == 2'd3)    begin seg_len = 8'(DH); src = S_H; end
                else if (!seg)    begin seg_len = 8'(DI); src = S_A; last_seg = q == 2'd2; end
                else              begin seg_len = 8'(DH); src = S_H; end
            end
            default: begin seg_len = 8'(DH); src = S_HN; end
        endcase
    end

    wire issue = st == DOT;
    wire signed [16:0] dh = 17'(h_old) - 17'(aq);          // E5: h[j] - n

    // Pre-activations are registered before they address the table (FIN -> FINA, E0 -> E1,
    // E3 -> E4): the round, clamp and index after a 40-bit accumulator were the design's longest
    // path (~11.6 ns estimated) when they went straight into the ROM address.

    // addresses
    always_comb begin
        xa  = i[6:0];
        a1a = i[5:0];
        ha  = {src == S_HN ? !hb : hb, i[6:0]};
        if (st == E1) ha = {hb, j[6:0]};
        aa  = '0;
        case (st)
            FINA:    aa = {ph != P_FC1, lut_idx((PW+1)'(pre_q))};
            E1:      aa = {1'b1, lut_idx((PW+1)'(pr_q))};
            E2:      aa = {1'b1, lut_idx((PW+1)'(pz_q))};
            E4:      aa = {1'b0, lut_idx(npre_q)};
            default: aa = '0;
        endcase
    end

    // multiply-accumulate pipeline
    logic       v1, v2;
    src_t       s1;
    logic signed [23:0] prod;
    logic signed [15:0] opnd;
    always_comb begin
        case (s1)
            S_X:     opnd = xq;
            S_A:     opnd = a1q;
            default: opnd = hq;
        endcase
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= CLR; ph <= P_FC1; j <= '0; q <= '0; seg <= 1'b0; i <= '0; dr <= '0; hb <= 1'b0;
            wa <= '0; ba <= '0; acc <= '0; ar <= '0; az <= '0; an <= '0;
            r_q <= '0; z_q <= '0; n_q <= '0; h_old <= '0; em <= '0;
            pre_q <= '0; pr_q <= '0; pz_q <= '0; pn_q <= '0; phn_q <= '0; npre_q <= '0;
            v1 <= 1'b0; v2 <= 1'b0; s1 <= S_X; prod <= '0; done <= 1'b0;
            a1_we <= 1'b0; h_we <= 1'b0; g_we <= 1'b0; a1_wa <= '0; h_wa <= '0; g_wa <= '0;
            a1_wd <= '0; h_wd <= '0; g_wd <= '0;
        end else begin
            done  <= 1'b0;
            a1_we <= 1'b0; h_we <= 1'b0; g_we <= 1'b0;
            v1    <= issue;
            s1    <= src;
            v2    <= v1;
            prod  <= wq * opnd;
            if (v2) acc <= acc + AW'(prod);
            case (st)
                CLR: begin                       // zero both GRU banks
                    h_we <= 1'b1; h_wa <= i; h_wd <= '0;
                    i    <= i + 1'b1;
                    if (&i) st <= IDLE;
                end
                IDLE: if (start) begin
                    st <= BIAS; ph <= P_FC1; j <= '0; q <= '0; seg <= 1'b0; i <= '0;
                    wa <= '0; ba <= '0;
                end
                BIAS: st <= BIAS2;               // bias address out; data next clock
                BIAS2: begin
                    acc <= AW'(bq);
                    ba  <= ba + 1'b1;
                    st  <= DOT;
                    i   <= '0;
                end
                DOT: begin
                    wa <= wa + 1'b1;
                    if (i == seg_len - 8'd1) begin
                        i <= '0;
                        if (last_seg) begin
                            st <= DRAIN; dr <= 3'd3;
                        end else begin
                            seg <= 1'b1;
                        end
                    end else begin
                        i <= i + 1'b1;
                    end
                end
                DRAIN: begin
                    dr <= dr - 1'b1;
                    if (dr == 3'd1) st <= FIN;
                end
                FIN: begin                        // acc final
                    seg <= 1'b0;
                    pre_q <= ph == P_FC1 ? pre_of(acc, DN_SH1) : pre_of(acc, DN_SH2);
                    if (ph == P_GRU) begin
                        case (q)
                            2'd0: ar <= acc;
                            2'd1: az <= acc;
                            2'd2: an <= acc;
                            default: ;
                        endcase
                        if (q == 2'd3) st <= E0;
                        else begin
                            q  <= q + 1'b1;
                            st <= BIAS;
                        end
                    end else begin
                        st <= FINA;
                    end
                end
                FINA: st <= FIN2;                 // table address out
                FIN2: begin                       // table output here
                    if (ph == P_FC1) begin
                        a1_we <= 1'b1; a1_wa <= j[5:0]; a1_wd <= aq;
                        if (j == 8'(DI - 1)) begin
                            ph <= P_GRU; j <= '0; q <= '0;
                        end else j <= j + 1'b1;
                        st <= BIAS;
                    end else begin
                        g_we <= 1'b1; g_wa <= j[6:0]; g_wd <= aq;
                        if (j == 8'(NB - 1)) begin
                            st   <= IDLE;
                            done <= 1'b1;
                            hb   <= !hb;
                        end else begin
                            j  <= j + 1'b1;
                            st <= BIAS;
                        end
                    end
                end
                E0: begin                         // the unit's four pre-activations
                    pr_q  <= pre_of(ar, DN_SHG);
                    pz_q  <= pre_of(az, DN_SHG);
                    pn_q  <= pre_of(an, DN_SHG);
                    phn_q <= pre_of(acc, DN_SHG);
                    st    <= E1;
                end
                E1: st <= E2;                     // sig(r) and h[j] addresses out
                E2: begin                         // r, h_old here; sig(z) address out
                    r_q   <= aq;
                    h_old <= hq;
                    em    <= 37'(aq) * 37'(phn_q);
                    st    <= E3;
                end
                E3: begin                         // z here
                    z_q    <= aq;
                    npre_q <= (PW+1)'(pn_q) + (PW+1)'((em + 37'sd8192) >>> 14);
                    st     <= E4;
                end
                E4: st <= E5;                     // tanh(n) address out
                E5: begin                         // n here
                    n_q <= aq;
                    em  <= 37'(z_q) * 37'(dh);
                    st  <= E6;
                end
                E6: begin
                    h_we <= 1'b1;
                    h_wa <= {!hb, j[6:0]};
                    h_wd <= 16'(n_q + 16'((em + 37'sd8192) >>> 14));
                    q    <= '0;
                    if (j == 8'(DH - 1)) begin
                        ph <= P_FC2; j <= '0;
                    end else j <= j + 1'b1;
                    st <= BIAS;
                end
                default: st <= IDLE;
            endcase
        end
    end
    assign busy = st != IDLE;

`ifndef SYNTHESIS
    always_ff @(posedge clk) if (rst_n && done) begin
        assert (wa == WA'(DN_NW)) else $error("dn_nn: used %0d weights, expected %0d", wa, DN_NW);
        assert (ba == BA'(DN_NBIAS)) else $error("dn_nn: used %0d biases", ba);
    end
`endif
endmodule
