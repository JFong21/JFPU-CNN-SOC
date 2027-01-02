// RDS demodulator, per 16 kHz complex sample (fm_model.Rds.step, on_time, chip): carrier, timing,
// biphase and differential decoding, out come the data bits (1187.5 a second).
//
//   w = z exp(-j phi)                                  Costas derotator (4096-entry table)
//   phi += fc
//   acc += ST0 + ti   (Q24; ST0 = 4750/16000: two strobes a chip)
//   acc >= 2^24: a strobe between the last sample and this one:
//       acc -= 2^24;  f = min((acc KF) >> 24, 65535);  y = w - ((w - w_last) f) >>> 16
//       every other strobe is on time (the chip's middle), the rest are mid-chip:
//   on time:  amp += ((|yi| << 4) - amp) >>> 6;  sh = msb(amp >> 4)
//             et = clamp(((yi - yon) ymid) >>> (2 sh - 8), +-4096)   Gardner: acc += et << 11, ti += et
//             ec = clamp((sign(yi) yq) >>> (sh - 8), +-1024)         Costas: phi += ec << 17, fc += ec << 8
//             the chip yi -> biphase pairing: diff = c_last - c; energy[k & 1] += ((|diff| << 4) - e) >>> 7;
//             on the chips of the stronger pairing: b = diff >= 0, the data bit = b ^ b_last
//   acc = clamp(acc, 0, 2^24 - 1)
module fm_rds (
    input  logic               clk,
    input  logic               rst_n,
    input  logic               iv,
    input  logic signed [17:0] zi,
    input  logic signed [17:0] zq,
    output logic               bv,       // a data bit
    output logic               bd,
    output logic               cv,       // a chip (for the testbench and the screen)
    output logic signed [20:0] cd,
    output logic [24:0]        amp_o
);
`include "fm_tables.svh"
    localparam int KIC = int'(FM_RDS_KIC), KPC = int'(FM_RDS_KPC), KPT = int'(FM_RDS_KPT), KIT = int'(FM_RDS_KIT);
    logic [31:0]        phi;
    logic signed [12:0] et_q;                // the timing error, state 6 -> 8
    logic signed [10:0] ec_q;                // the Costas error
    logic signed [26:0] fc;
    logic signed [25:0] acc;
    logic signed [15:0] ti;
    logic signed [19:0] wi, wq, wi1, wq1;
    logic signed [20:0] yi, yq, yon, ymid, cprev;
    logic               tog, blast, kc;
    logic [24:0]        amp;
    logic [25:0]        en0, en1;
    logic [3:0]         st;
    logic signed [15:0] c, s;
    logic signed [35:0] p_ic, p_qs, p_qc, p_is;
    logic [16:0]        f;
    assign amp_o = amp;

    always_ff @(posedge clk) begin
        c <= fm_sin(phi[31:20] + 12'd1024);
        s <= fm_sin(phi[31:20]);
    end

    function automatic logic [4:0] msb(input logic [20:0] x);
        logic [4:0] r;
        r = '0;
        for (int i = 0; i < 21; i++) if (x[i]) r = 5'(i);
        return r;
    endfunction

    // the on-time arithmetic, from registered inputs (st 6/7)
    logic [4:0]         sh;
    logic signed [41:0] g;
    logic signed [20:0] hq;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            phi <= '0; et_q <= '0; ec_q <= '0; fc <= '0; acc <= '0; ti <= '0; wi <= '0; wq <= '0; wi1 <= '0; wq1 <= '0;
            yi <= '0; yq <= '0; yon <= '0; ymid <= '0; cprev <= '0; tog <= 1'b0; blast <= 1'b0; kc <= 1'b0;
            amp <= '0; en0 <= '0; en1 <= '0; st <= '0; p_ic <= '0; p_qs <= '0; p_qc <= '0; p_is <= '0; f <= '0;
            sh <= '0; g <= '0; hq <= '0; bv <= 1'b0; bd <= 1'b0; cv <= 1'b0; cd <= '0;
        end else begin
            bv <= 1'b0;
            cv <= 1'b0;
            case (st)
                4'd0: if (iv) st <= 4'd1;                 // c, s for phi are read this clock
                4'd1: begin
                    p_ic <= zi * c; p_qs <= zq * s; p_qc <= zq * c; p_is <= zi * s;
                    st <= 4'd2;
                end
                4'd2: begin
                    wi  <= 20'((37'(p_ic) + 37'(p_qs)) >>> 14);
                    wq  <= 20'((37'(p_qc) - 37'(p_is)) >>> 14);
                    phi <= phi + 32'(fc);
                    acc <= acc + 26'(FM_RDS_ST0) + 26'(ti >>> KIT);
                    st  <= 4'd3;
                end
                4'd3: begin
                    if (acc >= 26'sd16777216) begin
                        automatic logic signed [25:0] a2 = acc - 26'sd16777216;
                        automatic logic [43:0] fm = 44'(a2) * 44'(FM_RDS_KF);
                        acc <= a2;
                        f   <= (fm[43:24] > 20'd65535) ? 17'd65535 : 17'(fm[43:24]);
                        st  <= 4'd4;
                    end else st <= 4'd12;
                end
                4'd4: begin
                    yi <= 21'(wi) - 21'(($signed(38'(wi) - 38'(wi1)) * $signed({21'd0, f})) >>> 16);
                    yq <= 21'(wq) - 21'(($signed(38'(wq) - 38'(wq1)) * $signed({21'd0, f})) >>> 16);
                    st <= 4'd5;
                end
                4'd5: begin
                    tog <= !tog;
                    if (tog) begin ymid <= yi; st <= 4'd12; end
                    else begin
                        automatic logic [20:0] ay = yi[20] ? 21'(-yi) : 21'(yi);
                        automatic logic [24:0] na = 25'($signed({1'b0, amp}) + (($signed({1'b0, ay, 4'd0}) - $signed({1'b0, amp})) >>> 6));
                        amp <= na;
                        sh  <= msb(21'(na >> 4));
                        g   <= (42'(yi) - 42'(yon)) * 42'(ymid);
                        hq  <= yi[20] ? -yq : yq;
                        st  <= 4'd6;
                    end
                end
                4'd6: begin                                  // the two errors, scaled and clamped ...
                    automatic int s2 = 2 * int'(sh) - 8;
                    automatic int s1 = int'(sh) - 8;
                    automatic logic signed [49:0] eg = (s2 >= 0) ? 50'(g) >>> s2 : 50'(g) <<< (-s2);
                    automatic logic signed [29:0] eh = (s1 >= 0) ? 30'(hq) >>> s1 : 30'(hq) <<< (-s1);
                    et_q <= (eg > 50'sd4095) ? 13'sd4095 : (eg < -50'sd4096) ? -13'sd4096 : 13'(eg);
                    ec_q <= (eh > 30'sd1023) ? 11'sd1023 : (eh < -30'sd1024) ? -11'sd1024 : 11'(eh);
                    yon <= yi;
                    cv  <= 1'b1; cd <= yi;
                    st  <= 4'd8;
                end
                4'd8: begin                                  // ... then both loops take them
                    automatic logic signed [16:0] tn = 17'(ti) + 17'(et_q);
                    automatic logic signed [27:0] fn = 28'(fc) + (28'(ec_q) <<< KIC);
                    acc <= acc + (26'(et_q) <<< KPT);
                    ti  <= (tn > 17'(FM_RDS_TI_MAX)) ? 16'(FM_RDS_TI_MAX) : (tn < -17'(FM_RDS_TI_MAX)) ? -16'(FM_RDS_TI_MAX) : 16'(tn);
                    phi <= phi + 32'(33'(ec_q) <<< KPC);
                    fc  <= (fn > 28'(FM_RDS_FC_MAX)) ? 27'(FM_RDS_FC_MAX) : (fn < -28'(FM_RDS_FC_MAX)) ? -27'(FM_RDS_FC_MAX) : 27'(fn);
                    st  <= 4'd7;
                end
                4'd7: begin                                  // the chip: biphase pairing
                    automatic logic signed [21:0] df = 22'(cprev) - 22'(yi);
                    automatic logic [21:0]        ad = df[21] ? 22'(-df) : 22'(df);
                    automatic logic [25:0]        e0 = en0, e1 = en1;
                    if (!kc) e0 = 26'($signed({1'b0, en0}) + (($signed({1'b0, ad, 4'd0}) - $signed({1'b0, en0})) >>> FM_RDS_EN_SH));
                    else     e1 = 26'($signed({1'b0, en1}) + (($signed({1'b0, ad, 4'd0}) - $signed({1'b0, en1})) >>> FM_RDS_EN_SH));
                    en0 <= e0; en1 <= e1;
                    if (kc == (e1 > e0)) begin
                        automatic logic b = !df[21];
                        bv <= 1'b1; bd <= b ^ blast; blast <= b;
                    end
                    cprev <= yi;
                    kc <= !kc;
                    st <= 4'd12;
                end
                default: begin                               // 12: clamp acc, keep w
                    acc <= (acc < 0) ? '0 : (acc > 26'sd16777215) ? 26'sd16777215 : acc;
                    wi1 <= wi; wq1 <= wq;
                    st  <= 4'd0;
                end
            endcase
        end
    end
endmodule
