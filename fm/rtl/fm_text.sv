// The text panel's numbers (fm_screen.slots): every field of the table fm_fld turns one value into
// characters in the slot RAM, which the display reads (cells of the template fm_tmpl point at slots).
//
//   fetch     the field's entry and its value (the "src" select below; dB, ppm and % computed in
//             registers from the raw counters, in fm_screen.SRC's order)
//   convert   decimal formats: |value| to BCD by double dabble, 32 clocks
//   write     one character a clock: D decimal with leading blanks down to "min digits", S the same
//             with the sign just left of the first digit, X hex, T a name from the fm_txt ROM;
//             an invalid value (no PI yet, no clock time) shows dashes
// then the next field; all 34 take ~1.6k clocks, so the panel follows the counters within 33 us.
module fm_text (
    input  logic               clk,
    input  logic               rst_n,
    // the raw state (fm_screen.SRC)
    input  logic [19:0]        centre,          // kHz
    input  logic signed [11:0] tune,            // kHz
    input  logic [4:0]         vol,
    input  logic               pi_v,
    input  logic [15:0]        pi,
    input  logic [4:0]         pty,
    input  logic               tp,
    input  logic               ta,
    input  logic               ct_v,
    input  logic [4:0]         ct_h,
    input  logic [5:0]         ct_m,
    input  logic signed [5:0]  ct_off,
    input  logic [16:0]        ct_mjd,
    input  logic [32:0]        q_pw,
    input  logic [23:0]        q_m1,
    input  logic [41:0]        q_var,
    input  logic signed [11:0] p_snr,
    input  logic               stereo,
    input  logic [4:0]         blend,
    input  logic [16:0]        rds_q,
    input  logic               sync,
    input  logic [15:0]        n_sync,
    input  logic [31:0]        n_grp,
    input  logic [31:0]        n_dgram,
    input  logic [31:0]        n_lost,
    input  logic [31:0]        n_resync,
    input  logic [31:0]        n_asent,
    input  logic [31:0]        n_adrop,
    input  logic [31:0]        n_gdrop,
    input  logic signed [34:0] as_step,
    input  logic [15:0]        as_fill,
    input  logic [15:0]        as_under,
    input  logic [15:0]        as_resync,
    input  logic               as_run,
    input  logic [1:0]         mode,
    input  logic [1:0]         deemph,
    input  logic [2:0]         maxb,
    // slot read port (data a clock later)
    input  logic [7:0]         rd_a,
    output logic [7:0]         rd_d,
    output logic               pass             // a pulse after every field was written once more
);
    `include "fm_tables.svh"

    function automatic logic [9:0] log2q(input logic [63:0] x);
        logic [5:0]  m;
        logic [67:0] s;
        m = '0;
        for (int i = 0; i < 64; i++) if (x[i]) m = 6'(i);
        s = (68'(x) << 4) >> m;
        return (x == '0) ? 10'd0 : {m, s[3:0]};
    endfunction

    // ---- derived values (registered twice: the logs, then the scaling; the sequencer is far slower) -------
    logic signed [31:0] d_level, d_cnr, d_psnr, d_rdsok, d_ppm;
    logic signed [11:0] c16_q;
    logic [9:0]         lpw_q;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            d_level <= '0; d_cnr <= '0; d_psnr <= '0; d_rdsok <= '0; d_ppm <= '0; c16_q <= '0; lpw_q <= '0;
        end else begin
            automatic logic signed [52:0] pp = 53'(as_step) * 53'sd238418;
            c16_q <= (q_var == '0) ? 12'sd640 :
                12'($signed({1'b0, log2q(64'(q_m1 >> 4)), 1'b0}) - $signed({2'b0, log2q({q_var, 1'b0})}));
            lpw_q <= log2q(64'(q_pw));
            d_level <= 32'(({22'd0, lpw_q} * 32'd193) >> 10);
            d_cnr   <= 32'((32'(c16_q) * 32'sd1927) >>> 10);
            d_psnr  <= 32'((32'(p_snr) * 32'sd1927) >>> 10);
            d_rdsok <= 32'(({15'd0, rds_q} * 32'd100) >> 16);
            d_ppm   <= 32'(pp >>> 26);
        end
    end

    // ---- the value select (fm_screen.SRC order) -----------------------------------------------------------
    function automatic logic [32:0] value(input logic [5:0] src);   // {valid, value}
        case (src)
            6'd0:  return {1'b1, 32'(centre) + 32'(tune)};
            6'd1:  return {1'b1, 32'(tune)};
            6'd2:  return {1'b1, 32'(vol)};
            6'd3:  return {pi_v, 32'(pi)};
            6'd4:  return {pi_v, 32'(pty)};
            6'd5:  return {1'b1, 32'(tp)};
            6'd6:  return {1'b1, 32'(ta)};
            6'd7:  return {ct_v, 32'(ct_h)};
            6'd8:  return {ct_v, 32'(ct_m)};
            6'd9:  return {ct_v, 32'(32'(ct_off) * 32'sd5)};
            6'd10: return {ct_v, 32'(ct_mjd)};
            6'd11: return {1'b1, d_level};
            6'd12: return {1'b1, d_cnr};
            6'd13: return {1'b1, d_psnr};
            6'd14: return {1'b1, 32'(stereo)};
            6'd15: return {1'b1, 32'(blend)};
            6'd16: return {1'b1, d_rdsok};
            6'd17: return {1'b1, 32'(sync)};
            6'd18: return {1'b1, 32'(n_sync)};
            6'd19: return {1'b1, n_grp};
            6'd20: return {1'b1, n_dgram};
            6'd21: return {1'b1, n_lost};
            6'd22: return {1'b1, n_resync};
            6'd23: return {1'b1, n_asent};
            6'd24: return {1'b1, n_adrop + n_gdrop};
            6'd25: return {1'b1, d_ppm};
            6'd26: return {1'b1, 32'(as_fill)};
            6'd27: return {1'b1, 32'(as_under)};
            6'd28: return {1'b1, 32'(as_resync)};
            6'd29: return {1'b1, 32'(as_run)};
            6'd30: return {1'b1, 32'(mode)};
            6'd31: return {1'b1, 32'(deemph)};
            6'd32: return {1'b1, 32'(maxb)};
            default: return '0;
        endcase
    endfunction

    // ---- slot RAM ------------------------------------------------------------------------------------------
    logic [7:0] slot_ram [256];
    logic       s_we;
    logic [7:0] s_wa, s_wd;
    always_ff @(posedge clk) begin
        if (s_we) slot_ram[s_wa] <= s_wd;
        rd_d <= slot_ram[rd_a];
    end

    // ---- the sequencer ---------------------------------------------------------------------------------------
    typedef enum logic [1:0] {Q_FETCH, Q_CONV, Q_WRITE} qs_t;
    qs_t         qs;
    logic [5:0]  f;                         // field
    logic [35:0] fe;                        // its entry
    logic [31:0] v;                         // value (as given), magnitude being shifted out
    logic        ok, neg;
    logic [39:0] bcd;
    logic [5:0]  it;                        // double dabble step / character
    logic        bp;                        // the previous digit was blanked
    wire  [5:0]  e_src  = fe[35:30];
    wire  [1:0]  e_fmt  = fe[29:28];
    wire  [4:0]  e_w    = fe[27:23];
    wire  [3:0]  e_mind = fe[22:19];
    wire  [7:0]  e_slot = fe[18:11];
    wire  [10:0] e_tb   = fe[10:0];
    wire  [4:0]  nd     = (e_fmt == 2'd1) ? e_w - 5'd1 : e_w;         // digits
    logic [31:0] vx;                        // the value kept for X and T
    // the character of slot it
    wire  [4:0]  i5 = 5'(it);
    wire  [3:0]  dg_i = bcd[4 * (nd - 5'd1 - i5) +: 4];                // digit i (D), d[i]
    wire  [3:0]  dg_p = bcd[4 * (nd - i5) +: 4];                       // digit i - 1 (S)
    wire         bi = (i5 < nd) && bp && dg_i == 4'd0 && (i5 < nd - 5'(e_mind));
    logic [7:0]  ch;
    always_comb begin
        logic [3:0] h;
        h = 4'(vx >> (4 * (e_w - 5'd1 - i5)));
        if (!ok)                ch = "-";
        else case (e_fmt)
            2'd0: ch = bi ? " " : 8'("0" + dg_i);
            2'd1: ch = bp ? (bi ? " " : (neg ? "-" : "+")) : 8'("0" + dg_p);
            2'd2: ch = (h < 4'd10) ? 8'("0" + h) : 8'("A" - 10 + h);
            default: ch = fm_txt(10'(e_tb + 11'(6'(vx) * e_w) + 11'(i5)));
        endcase
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            qs <= Q_FETCH; f <= '0; fe <= '0; v <= '0; vx <= '0; ok <= 1'b0; neg <= 1'b0; bcd <= '0; it <= '0; bp <= 1'b1;
            s_we <= 1'b0; s_wa <= '0; s_wd <= '0; pass <= 1'b0;
        end else begin
            s_we <= 1'b0; pass <= 1'b0;
            case (qs)
                Q_FETCH: begin
                    automatic logic [35:0] e = fm_fld(f);
                    automatic logic [32:0] vv = value(e[35:30]);
                    fe <= e; ok <= vv[32]; vx <= vv[31:0];
                    neg <= e[29:28] == 2'd1 && vv[31];
                    v <= (e[29:28] == 2'd1 && vv[31]) ? -vv[31:0] : vv[31:0];
                    bcd <= '0; it <= '0; bp <= 1'b1;
                    qs <= (e[29:28] <= 2'd1) ? Q_CONV : Q_WRITE;
                end
                Q_CONV: begin                               // double dabble: add 3 to digits >= 5, shift in
                    automatic logic [39:0] b = bcd;
                    for (int k = 0; k < 10; k++) if (b[4 * k +: 4] >= 4'd5) b[4 * k +: 4] = b[4 * k +: 4] + 4'd3;
                    bcd <= {b[38:0], v[31]};
                    v <= {v[30:0], 1'b0};
                    it <= it + 1'b1;
                    if (it == 6'd31) begin it <= '0; qs <= Q_WRITE; end
                end
                default: begin                              // Q_WRITE: one character a clock
                    s_we <= 1'b1; s_wa <= e_slot + 8'(it); s_wd <= ch;
                    bp <= bi;
                    it <= it + 1'b1;
                    if (i5 == e_w - 5'd1) begin
                        qs <= Q_FETCH;
                        if (f == 6'(FM_NFLD - 1)) begin f <= '0; pass <= 1'b1; end
                        else f <= f + 1'b1;
                    end
                end
            endcase
        end
    end
endmodule
