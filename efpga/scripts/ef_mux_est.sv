// Timing wrapper for the open-source estimate (scripts/est.sh): the three kinds of element a
// signal crosses in the fabric, each between flip-flops, built the way ef_tile builds them.
//   wo   : an output wire mux (1 + 3W + N sources) with ghigh, as one wire hop
//   ip   : a BLE input mux (1 + 4W + N sources)
//   lut  : a 4-input LUT (16:1 mux of table bits) and the flip-flop/LUT output select
// The configuration selects come from flip-flops that never change while the design runs, as
// the configuration chain does; their paths are not the ones that count.
module ef_mux_est #(parameter int W = 6, parameter int N = 4) (
    input  logic clk, ghigh_i, ff_en_i,
    input  logic [3*W+N:0] so_src,
    input  logic [4*W+N:0] si_src,
    input  logic [3:0]     a_i,
    input  logic [4:0]     so_sel_i, si_sel_i,
    input  logic [15:0]    tab_i,
    output logic           wo, ip, lut
);
    logic [3*W+N:0] so_q; logic [4*W+N:0] si_q; logic [3:0] a_q; logic [4:0] so_sel, si_sel;
    logic [15:0] tab; logic ghigh, ff_en, q;
    logic [31:0] so_ext, si_ext;
    always_ff @(posedge clk) begin
        so_q <= so_src; si_q <= si_src; a_q <= a_i; so_sel <= so_sel_i; si_sel <= si_sel_i;
        tab <= tab_i; ghigh <= ghigh_i; ff_en <= ff_en_i; q <= tab[a_q];
        so_ext = 32'(so_q); si_ext = 32'(si_q);
        wo  <= !ghigh && so_ext[so_sel];
        ip  <= si_ext[si_sel];
        lut <= !ghigh && (ff_en ? q : tab[a_q]);
    end
endmodule
