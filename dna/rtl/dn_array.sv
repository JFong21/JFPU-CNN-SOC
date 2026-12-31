// The systolic array: NPE processing elements (dn_pe) in a chain, query row i in PE i. Reference
// bases enter PE 0 one a clock and walk down; PE i works on column j at clock (start + i + j), so
// the array computes a whole anti-diagonal of the matrix every clock.
//
// Out of the last PE comes, for every column, the column's best cell (score and row): the
// tracker's input. dir is every PE's direction bits of its last cell, side by side (PE i in bits
// 4i+3..4i): written to the direction memory every clock of the window pass, PE i's cell of
// window column j lands at address i + j.
//
// Loading: NPE clocks of ld with the query base for the LAST row first (it has the furthest to
// go); en is 0 for the rows past the query's end. The scoring is taken from sc on every ld clock.
module dn_array (
    input  logic                         clk,
    input  logic                         rst_n,
    input  logic                         ld,
    input  logic [2:0]                   ld_q,
    input  logic                         ld_en,
    input  dn_pkg::score_t               sc,
    input  logic                         v,
    input  logic                         first,
    input  logic [1:0]                   r,
    output logic                         o_v,
    output logic [dn_pkg::SB-1:0]        o_m,
    output logic [dn_pkg::IW-1:0]        o_i,
    output logic                         p0_v,       // PE 0's output beat (the direction write clock)
    output logic                         p0_first,
    output logic [4*dn_pkg::NPE-1:0]     dir
);
    import dn_pkg::*;
    logic [2:0]    q   [NPE+1];
    logic          en  [NPE+1];
    logic          vv  [NPE+1], ff [NPE+1];
    logic [1:0]    rr  [NPE+1];
    logic [SB-1:0] hh  [NPE+1], hg [NPE+1], fg [NPE+1], mm [NPE+1];
    logic [IW-1:0] mi  [NPE+1];
    assign q[0] = ld_q;  assign en[0] = ld_en;
    assign vv[0] = v;    assign ff[0] = first; assign rr[0] = r;
    assign hh[0] = '0;   assign hg[0] = '0;   assign fg[0] = '0;    assign mm[0] = '0; assign mi[0] = '0;
    for (genvar k = 0; k < NPE; k++) begin : g_pe
        dn_pe #(.IDX (k)) u_pe (
            .clk, .rst_n, .ld, .q_i (q[k]), .en_i (en[k]), .q_o (q[k+1]), .en_o (en[k+1]), .sc_bus (sc),
            .v_i (vv[k]), .first_i (ff[k]), .r_i (rr[k]), .h_i (hh[k]), .hg_i (hg[k]), .fg_i (fg[k]), .m_i (mm[k]), .mi_i (mi[k]),
            .v_o (vv[k+1]), .first_o (ff[k+1]), .r_o (rr[k+1]), .h_o (hh[k+1]), .hg_o (hg[k+1]), .fg_o (fg[k+1]), .m_o (mm[k+1]),
            .mi_o (mi[k+1]), .dir_o (dir[4*k +: 4])
        );
    end
    // the best cell comes out a clock after the last PE's beat
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) o_v <= 1'b0;
        else        o_v <= vv[NPE];
    assign o_m = mm[NPE]; assign o_i = mi[NPE];
    assign p0_v = vv[1];  assign p0_first = ff[1];
endmodule
