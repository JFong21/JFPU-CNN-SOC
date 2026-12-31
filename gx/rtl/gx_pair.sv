// Two force pipelines and the table they share: 2048 x 17 bits, a block RAM read from both of its
// ports (two read registers: address at stage 9, data at stage 11).
module gx_pair import gx_pkg::*; #(
    parameter int K = 0                    // the first pipeline's number (the other is K + 1)
)(
    input  logic              clk,
    input  jb_t               b,
    input  logic [31:0]       eps2,
    input  logic              ch_shift,
    input  logic [3*ACCW-1:0] ch_in,       // from pipeline K + 2
    output logic [3*ACCW-1:0] ch_out,      // pipeline K's result
    output logic              ld
);
`include "gx_tables.svh"
    typedef logic [16:0] tab_t [2048];
    function automatic tab_t mk_tab();
        for (int i = 0; i < 2048; i++) mk_tab[i] = gx_tab(11'(i));
    endfunction
    localparam tab_t TAB = mk_tab();       // (a constant array: Yosys/slang drop an initial loop)
    (* rom_style = "block" *) logic [16:0] tab [2048] = TAB;
    logic [10:0] a0, a1;
    logic [16:0] q0, q1, d0, d1;
    always_ff @(posedge clk) begin
        q0 <= tab[a0];
        q1 <= tab[a1];
        d0 <= q0;
        d1 <= q1;
    end
    logic [3*ACCW-1:0] mid;
    /* verilator lint_off PINCONNECTEMPTY */
    gx_pipe #(.K (K)) u_p0 (.clk, .b, .eps2, .t_addr (a0), .t_data (d0), .ch_shift, .ch_in (mid),
                            .ch_out, .ld);
    gx_pipe #(.K (K + 1)) u_p1 (.clk, .b, .eps2, .t_addr (a1), .t_data (d1), .ch_shift, .ch_in,
                                .ch_out (mid), .ld ());
    /* verilator lint_on PINCONNECTEMPTY */
endmodule
