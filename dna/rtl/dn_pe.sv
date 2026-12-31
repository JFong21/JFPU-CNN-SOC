// One processing element of the Smith-Waterman array: query row IDX. It holds its query base and
// what it needs of the previous column; each valid beat brings the next reference base with what
// the PE above computed a clock earlier for the same column, and it computes this row's cell
// (dna/model/dn_model.py column(), the recurrences and tie rules):
//     E = max(Hleft - goe, E - ge)   F = max(Hup - goe, Fup - ge)
//     H = max(0, Hdiag + s, E, F)    (every subtraction floors at 0)
// Hdiag is the H of the row above in the previous column: the last beat's Hup. A beat flagged
// first starts a new pass (the column before it is all zero), so no clear is needed.
//
// For 100 MHz every subtraction is done a clock early, on the side, so the cell itself is only
// two compares and a choice: a PE keeps E - ge (not E) and the three possible diagonal terms
// Hup + ma, Hup - mi, Hup - mn (from the last beat's Hup); it sends down H, H - goe and F - ge
// (not F), and keeps its own H - goe for the next column's E. H - goe is chosen with the same
// select as H from d - goe, E - goe and F - goe (the floor commutes with max),
// and E - goe and F - goe are chosen in turn, by E's and F's own selects, from two candidates each
// subtracted straight from the registers (so no subtraction waits for a compare). The floors make
// all of these exactly the textbook values floored at 0 (formal/dn_pe proves it).
//
// The column's best cell travels down one clock behind the column: (m_o, mi_o) = this row's last
// H (h_o) when it is strictly larger than the best above (ties keep the upper row), else the best
// above; it moves on the clock after a beat (v_o). A PE past the query's end (en = 0) gives
// H = F = 0 and passes the best on.
module dn_pe #(
    parameter int IDX = 0
)(
    input  logic              clk,
    input  logic              rst_n,
    // loading: the query base and enable shift down the chain; the scoring is taken from the bus
    input  logic              ld,
    input  logic [2:0]        q_i,
    input  logic              en_i,
    output logic [2:0]        q_o,
    output logic              en_o,
    input  dn_pkg::score_t    sc_bus,
    // the stream from the PE above
    input  logic              v_i,
    input  logic              first_i,
    input  logic [1:0]        r_i,
    input  logic [dn_pkg::SB-1:0] h_i,        // H
    input  logic [dn_pkg::SB-1:0] hg_i,       // H - goe (floored)
    input  logic [dn_pkg::SB-1:0] fg_i,       // F - ge (floored)
    input  logic [dn_pkg::SB-1:0] m_i,        // the column's best so far, a clock behind
    input  logic [dn_pkg::IW-1:0] mi_i,
    // to the PE below
    output logic              v_o,
    output logic              first_o,
    output logic [1:0]        r_o,
    output logic [dn_pkg::SB-1:0] h_o,
    output logic [dn_pkg::SB-1:0] hg_o,
    output logic [dn_pkg::SB-1:0] fg_o,
    output logic [dn_pkg::SB-1:0] m_o,
    output logic [dn_pkg::IW-1:0] mi_o,
    output logic [3:0]        dir_o           // {fb, eb, hdir[1:0]} of the last cell
);
    import dn_pkg::*;
    score_t       sc;
    logic [SB-1:0] eg_r;                      // E - ge of the last column
    logic [SB-1:0] dma_r, dmi_r, dmn_r;       // the last beat's Hup + ma, - mi, - mn
    always_ff @(posedge clk) begin
        if (ld) begin
            q_o <= q_i; en_o <= en_i; sc <= sc_bus;
        end
    end

    function automatic logic [SB-1:0] sub0(input logic [SB-1:0] a, input logic [5:0] b);
        return (a > SB'(b)) ? a - SB'(b) : '0;
    endfunction

    logic [SB-1:0] d, eo, ex, en, fn, hn, hgn, fgn, egn, eog, exg, fog, fxg, eng, fng;
    logic          eb, fb, dge, fgt, z;
    logic [1:0]    hdir;
    always_comb begin
        if (first_i)              d = (!q_o[2] && q_o[1:0] == r_i) ? SB'(sc.ma) : '0;
        else if (q_o[2])          d = dmn_r;
        else if (q_o[1:0] == r_i) d = dma_r;
        else                      d = dmi_r;
        eo = first_i ? '0 : hg_o;  ex = first_i ? '0 : eg_r;
        eb = ex > eo;              en = eb ? ex : eo;
        fb = fg_i > hg_i;          fn = fb ? fg_i : hg_i;
        // E - goe and F - goe, from the candidates (the same selects as E and F)
        eog = first_i ? '0 : sub0(hg_o, sc.goe);  exg = first_i ? '0 : sub0(eg_r, sc.goe);
        fog = sub0(hg_i, sc.goe);                 fxg = sub0(fg_i, sc.goe);
        eng = eb ? exg : eog;                     fng = fb ? fxg : fog;
        // H = max(d, E, F); hdir: 0 when H = 0, else the first of d, E, F that equals it
        dge = d >= en;
        fgt = fn > d && fn > en;
        hn  = fgt ? fn : (dge ? d : en);
        hgn = fgt ? fng : (dge ? sub0(d, sc.goe) : eng);
        z   = d == '0 && en == '0 && fn == '0;
        if (z)         hdir = 2'd0;
        else if (fgt)  hdir = 2'd3;
        else           hdir = dge ? 2'd1 : 2'd2;
        egn = sub0(en, 6'(sc.ge));
        fgn = sub0(fn, 6'(sc.ge));
        if (!en_o) begin hn = '0; hgn = '0; fgn = '0; end
    end

    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) v_o <= 1'b0;
        else        v_o <= v_i;
    always_ff @(posedge clk) begin
        if (v_i) begin
            first_o <= first_i; r_o <= r_i;
            h_o <= hn; hg_o <= hgn; fg_o <= fgn; eg_r <= egn;
            dma_r <= h_i + SB'(sc.ma); dmi_r <= sub0(h_i, 6'(sc.mi)); dmn_r <= sub0(h_i, 6'(sc.mn));
            dir_o <= {fb, eb, hdir};
        end
        if (v_o) begin
            if (h_o > m_i) begin m_o <= h_o; mi_o <= IW'(IDX); end
            else           begin m_o <= m_i; mi_o <= mi_i; end
        end
    end
endmodule
