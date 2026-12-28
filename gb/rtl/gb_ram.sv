// Block RAMs for the console: registered reads, each its own level of hierarchy.
// keep_hierarchy: without it Vivado 2023.2 can pull the read register into the reader and turn
// the RAM into LUT RAM (see spectro/rtl/sp_fft.sv sp_ram and docs/learn/58).
/* verilator lint_off DECLFILENAME */

// One read/write port (WRAM, cartridge RAM, framebuffer write side is separate below).
(* keep_hierarchy = "yes" *)
module gb_spram #(parameter int AW = 13, parameter INIT = "") (
    input  logic          clk,
    input  logic [AW-1:0] a,
    input  logic          we,
    input  logic [7:0]    wd,
    output logic [7:0]    q
);
    logic [7:0] mem [2 ** AW];
    initial if (INIT != "") $readmemh(INIT, mem);
    always_ff @(posedge clk) begin
        if (we) mem[a] <= wd;
        q <= mem[a];
    end
endmodule

// Port A read/write, port B read only (VRAM: A = CPU/DMA, B = picture unit; framebuffer).
(* keep_hierarchy = "yes" *)
module gb_dpram #(parameter int AW = 13, parameter int DW = 8) (
    input  logic          clk,
    input  logic [AW-1:0] aa,
    input  logic          we,
    input  logic [DW-1:0] wd,
    output logic [DW-1:0] qa,
    input  logic [AW-1:0] ab,
    output logic [DW-1:0] qb
);
    logic [DW-1:0] mem [2 ** AW];
    always_ff @(posedge clk) begin
        if (we) mem[aa] <= wd;
        qa <= mem[aa];
        qb <= mem[ab];
    end
endmodule
/* verilator lint_on DECLFILENAME */
