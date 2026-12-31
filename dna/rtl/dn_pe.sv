// One processing element of the Smith-Waterman array: query row IDX. It holds its query base and
// the previous column's H and E; each valid beat brings the next reference base with the H and F
// of the row above in the same column (the PE upstream computed them a clock earlier), and it
// computes this row's cell (dna/model/dn_model.py column(), the recurrences and tie rules):
//     E = max(Hleft - goe, E - ge)   F = max(Hup - goe, Fup - ge)
//     H = max(0, Hdiag + s, E, F)    (every subtraction floors at 0)
// Hdiag is the H of the row above in the previous column: the last beat's Hup. A beat flagged
// first starts a new pass (the column before it is all zero), so no clear is needed.
//
// The column's best cell travels down with the column: (m_o, mi_o) = this row's H when it is
// strictly larger than the best above (ties keep the upper row), else the best above.
// A PE past the query's end (en = 0) gives H = F = 0 and passes the best on.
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
    input  logic [dn_pkg::SB-1:0] h_i,
    input  logic [dn_pkg::SB-1:0] f_i,
    input  logic [dn_pkg::SB-1:0] m_i,
    input  logic [dn_pkg::IW-1:0] mi_i,
    // to the PE below
    output logic              v_o,
    output logic              first_o,
    output logic [1:0]        r_o,
    output logic [dn_pkg::SB-1:0] h_o,
    output logic [dn_pkg::SB-1:0] f_o,
    output logic [dn_pkg::SB-1:0] m_o,
    output logic [dn_pkg::IW-1:0] mi_o,
    output logic [3:0]        dir_o           // {fb, eb, hdir[1:0]} of the last cell
);
    import dn_pkg::*;
    score_t       sc;
    logic [SB-1:0] e_r, hd_r;                 // E of the last column, Hup of the last beat
    always_ff @(posedge clk) begin
        if (ld) begin
            q_o <= q_i; en_o <= en_i; sc <= sc_bus;
        end
    end

    function automatic logic [SB-1:0] sub0(input logic [SB-1:0] a, input logic [5:0] b);
        return (a > SB'(b)) ? a - SB'(b) : '0;
    endfunction

    logic [SB-1:0] hl, el, hdg, d, eo, ex, en, fo, fx, fn, hn, dx;
    logic          eb, fb, dge, fgt;
    logic [1:0]    hdir;
    always_comb begin
        hl  = first_i ? '0 : h_o;
        el  = first_i ? '0 : e_r;
        hdg = first_i ? '0 : hd_r;
        if (q_o[2])          d = sub0(hdg, 6'(sc.mn));
        else if (q_o[1:0] == r_i) d = hdg + SB'(sc.ma);
        else                 d = sub0(hdg, 6'(sc.mi));
        eo = sub0(hl, sc.goe);   ex = sub0(el, 6'(sc.ge));
        eb = ex > eo;            en = eb ? ex : eo;
        fo = sub0(h_i, sc.goe);  fx = sub0(f_i, 6'(sc.ge));
        fb = fx > fo;            fn = fb ? fx : fo;
        // H = max(d, E, F); hdir: 0 when H = 0, else the first of d, E, F that equals it
        dge = d >= en;
        dx  = dge ? d : en;
        fgt = fn > dx;
        hn  = fgt ? fn : dx;
        if (hn == '0)  hdir = 2'd0;
        else if (fgt)  hdir = 2'd3;
        else           hdir = dge ? 2'd1 : 2'd2;
        if (!en_o) begin hn = '0; fn = '0; end
    end

    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) v_o <= 1'b0;
        else        v_o <= v_i;
    always_ff @(posedge clk) begin
        if (v_i) begin
            first_o <= first_i; r_o <= r_i;
            h_o  <= hn; f_o <= fn; e_r <= en; hd_r <= h_i;
            dir_o <= {fb, eb, hdir};
            if (hn > m_i) begin m_o <= hn; mi_o <= IW'(IDX); end
            else          begin m_o <= m_i; mi_o <= mi_i; end
        end
    end
endmodule
