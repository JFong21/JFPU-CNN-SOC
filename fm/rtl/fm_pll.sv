// The multiplex stage, per 256 kHz sample (fm_model.pll and rds_mix): the 19 kHz pilot PLL, the
// 38 kHz product for L-R, the 57 kHz mixer for RDS, and the pilot's level and SNR for the stereo
// flag and the blend.
//
//   i1 = p[31:20], i2 = (2p)[31:20]
//   pe  = -(m sin i1) >>> 14          phase detector (the pilot is A cos theta; p locks to theta)
//   pi  =  (m cos i1) >>> 14          in-phase arm: A/2
//   d   = (-(m sin i2) x 267) >>> 21  L-R, x 2.086 (2, and the discriminator's sinc at 38 kHz); p locks
//                                     90 degrees behind the sine pilot, so -sin 2p is the sin 2 theta subcarrier
//   ri, rq = sat18((m cos, -m sin)(57/256 n) >>> 12)
//   p  += INC0 + (fi >>> 4) + (pe <<< 8);  fi = clamp(fi + pe, +-2^26)
//   li += ((pi << 8) - li) >>> 10;  q1..q3: three poles (>>> 6) on pe << 8
//   pna += (q3>>>4)^2 - (pna >> 12);  pn = pna >> 12  (a full-precision average: no dead zone)
//   snr = 2 L(li >>> 4) - L(pn)       L(x) = 16 log2 x by Mitchell (1/16 octave of power = 0.188 dB)
//   stereo: on at li4 >= PILOT_MIN and snr >= SNR_ON, off below PILOT_MIN or SNR_OFF
//   blend = stereo ? clamp((snr - BL_LO) >>> BL_SH, 0, 16) : 0
// About 8 clocks a sample.
module fm_pll (
    input  logic               clk,
    input  logic               rst_n,
    input  logic               iv,
    input  logic signed [15:0] m_i,
    output logic               ov,
    output logic signed [17:0] s_o,      // L+R (the multiplex itself)
    output logic signed [17:0] d_o,      // L-R
    output logic signed [17:0] ri_o,
    output logic signed [17:0] rq_o,
    output logic [4:0]         blend,
    output logic               stereo,
    output logic signed [20:0] li4,      // pilot level (Q4 of A/2)
    output logic signed [11:0] snr
);
`include "fm_tables.svh"
    logic [31:0]        p;
    logic signed [27:0] fi;
    logic signed [25:0] li, q1, q2, q3;
    logic [40:0]        pn;
    logic [52:0]        pna;                 // pn x 2^12, full precision
    logic [7:0]         r57;
    logic signed [15:0] m;
    logic [3:0]         st_c;
    logic [11:0]        aa, ab;
    logic signed [15:0] ra, rb;
    logic signed [15:0] s1, c1, c2, s57;
    always_ff @(posedge clk) begin
        ra <= fm_sin(aa);
        rb <= fm_sin(ab);
    end
    wire [31:0] p2 = {p[30:0], 1'b0};
    always_comb begin
        case (st_c)
            4'd1:    begin aa = p[31:20];                  ab = p[31:20] + 12'd1024; end
            4'd2:    begin aa = {r57, 4'd0};               ab = p2[31:20]; end
            default: begin aa = {r57, 4'd0} + 12'd1024;    ab = '0; end
        endcase
    end

    function automatic logic [9:0] log2q(input logic [40:0] x);
        logic [5:0] mb;
        logic [44:0] xs;
        mb = '0;
        for (int i = 0; i < 41; i++) if (x[i]) mb = 6'(i);
        xs = {x, 4'd0} >> mb;
        return (x == '0) ? 10'd0 : {mb, 4'd0} + 10'(xs[3:0]);
    endfunction

    logic signed [31:0] pr_s1, pr_c1, pr_s57, pr_c57;
    logic signed [31:0] pr_c2;
    logic signed [40:0] pr_d;
    logic signed [16:0] pe, pi_;
    logic               st;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            p <= '0; fi <= '0; li <= '0; q1 <= '0; q2 <= '0; q3 <= '0; pn <= '0; pna <= '0; r57 <= '0; m <= '0;
            st_c <= '0; s1 <= '0; c1 <= '0; c2 <= '0; s57 <= '0;
            pr_s1 <= '0; pr_c1 <= '0; pr_s57 <= '0; pr_c57 <= '0; pr_c2 <= '0; pr_d <= '0; pe <= '0; pi_ <= '0;
            st <= 1'b0; ov <= 1'b0; s_o <= '0; d_o <= '0; ri_o <= '0; rq_o <= '0; blend <= '0; stereo <= 1'b0;
            li4 <= '0; snr <= '0;
        end else begin
            ov <= 1'b0;
            case (st_c)
                4'd0: if (iv) begin m <= m_i; st_c <= 4'd1; end
                4'd1: st_c <= 4'd2;                                  // reads s1, c1
                4'd2: begin s1 <= ra; c1 <= rb; st_c <= 4'd3; end    // reads s57, c2
                4'd3: begin s57 <= ra; c2 <= rb; st_c <= 4'd4;       // reads c57
                            pr_s1 <= m * s1; pr_c1 <= m * c1; end
                4'd4: begin
                    pr_c57 <= m * ra; pr_s57 <= m * s57; pr_c2 <= m * c2;
                    pe  <= 17'((-pr_s1) >>> 14);
                    pi_ <= 17'(pr_c1 >>> 14);
                    st_c <= 4'd5;
                end
                4'd5: begin
                    automatic logic signed [27:0] fn = fi + 28'(pe);
                    automatic logic signed [25:0] n1, n2, n3;
                    pr_d <= (-41'(pr_c2)) * 41'sd267;
                    p  <= p + 32'(FM_PLL_INC0) + 32'(fi >>> FM_PLL_KI) + 32'(33'(pe) <<< FM_PLL_KP);
                    fi <= (fn > 28'(FM_PLL_FI_MAX)) ? 28'(FM_PLL_FI_MAX) : (fn < -28'(FM_PLL_FI_MAX)) ? -28'(FM_PLL_FI_MAX) : fn;
                    li <= li + (((26'(pi_) <<< 8) - li) >>> FM_LI_SH);
                    n1 = q1 + (((26'(pe) <<< 8) - q1) >>> FM_LQ_SH);
                    n2 = q2 + ((n1 - q2) >>> FM_LQ_SH);
                    n3 = q3 + ((n2 - q3) >>> FM_LQ_SH);
                    q1 <= n1; q2 <= n2; q3 <= n3;
                    st_c <= 4'd6;
                end
                4'd6: begin
                    automatic logic signed [21:0] q4 = 22'(q3 >>> 4);
                    automatic logic signed [43:0] sq = 44'(q4) * 44'(q4);
                    automatic logic [52:0] na = pna + 53'(sq) - (pna >> FM_PN_SH);
                    pna <= na;
                    pn  <= 41'(na >> FM_PN_SH);
                    ri_o <= sat18(32'(pr_c57 >>> 12));
                    rq_o <= sat18(32'((-pr_s57) >>> 12));
                    st_c <= 4'd7;
                end
                default: begin
                    automatic logic signed [20:0] l4 = 21'(li >>> 4);
                    automatic logic signed [11:0] sn = (l4 > 0) ? $signed({1'b0, log2q(41'(l4)), 1'b0}) - $signed({2'b0, log2q(pn)})
                                                               : -12'sd1024;
                    automatic logic               ns;
                    automatic logic signed [11:0] b;
                    if (st) ns = !(l4 < 21'(FM_PILOT_MIN) || sn < 12'(FM_SNR_OFF));
                    else    ns = l4 >= 21'(FM_PILOT_MIN) && sn >= 12'(FM_SNR_ON);
                    b = (sn - 12'(FM_BL_LO)) >>> FM_BL_SH;
                    st <= ns;
                    blend  <= (!ns || b < 0) ? 5'd0 : (b > 12'sd16) ? 5'd16 : 5'(b);
                    stereo <= ns;
                    li4 <= l4; snr <= sn;
                    s_o <= 18'(m);
                    d_o <= 18'(pr_d >>> 21);
                    r57 <= r57 + 8'd57;
                    ov <= 1'b1;
                    st_c <= 4'd0;
                end
            endcase
        end
    end

    function automatic logic signed [17:0] sat18(input logic signed [31:0] v);
        if (v > 32'sd131071)  return 18'sd131071;
        if (v < -32'sd131072) return -18'sd131072;
        return 18'(v);
    endfunction
endmodule
