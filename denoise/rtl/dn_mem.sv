// Block RAM and ROM wrappers, each its own level of hierarchy.
//
// Vivado 2023.2 moves a RAM's read register into whatever reads it next (a DSP's input register,
// another table) when it can see through the hierarchy; the RAM is then left with an
// asynchronous read and becomes LUT RAM (25k RAM64M cells for the spectrogram, see sp_ram in
// spectro/rtl/sp_fft.sv). keep_hierarchy stops that.
/* verilator lint_off DECLFILENAME */
(* keep_hierarchy = "yes" *)
module dn_ram #(parameter int AW = 9, parameter int DW = 8) (
    input  logic          clk,
    input  logic          we,
    input  logic [AW-1:0] wa,
    input  logic [DW-1:0] wd,
    input  logic [AW-1:0] ra,
    output logic [DW-1:0] rq
);
    logic [DW-1:0] mem [2 ** AW];
    always_ff @(posedge clk) begin
        if (we) mem[wa] <= wd;
        rq <= mem[ra];
    end
endmodule

(* keep_hierarchy = "yes" *)
module dn_rom #(parameter int AW = 9, parameter int DW = 8, parameter int DEPTH = 2 ** AW,
                parameter INIT = "") (
    input  logic          clk,
    input  logic [AW-1:0] ra,
    output logic [DW-1:0] rq
);
    logic [DW-1:0] mem [DEPTH];
    initial $readmemh(INIT, mem);
    always_ff @(posedge clk) rq <= mem[ra];
endmodule
/* verilator lint_on DECLFILENAME */
