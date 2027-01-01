// Block RAMs of the robot mapper. Registered reads, contents zero at power-up (the core clears them
// anyway after a reset).
// sl_map_bank: one bank of the map, 4096 words of 32 cells (8 bits each); port A reads a word and
//   writes any of its bytes (the cell updates; all 32 to clear), port B reads (the screen).
// sl_ram_dp: port A write, port B read (the ranges, the overlay layers, the dot list).
module sl_map_bank (
    input  logic         clk,
    input  logic [11:0]  a_addr,
    input  logic [31:0]  a_we,
    input  logic [255:0] a_wd,
    output logic [255:0] a_rd,
    input  logic [11:0]  b_addr,
    output logic [255:0] b_rd
);
    logic [255:0] mem [4096];
    initial for (int i = 0; i < 4096; i++) mem[i] = '0;
    always_ff @(posedge clk) begin
        for (int b = 0; b < 32; b++) if (a_we[b]) mem[a_addr][8 * b +: 8] <= a_wd[8 * b +: 8];
        a_rd <= mem[a_addr];
    end
    always_ff @(posedge clk) b_rd <= mem[b_addr];
endmodule

module sl_ram_dp #(parameter int AW = 11, parameter int DW = 16) (
    input  logic          clk,
    input  logic          a_we,
    input  logic [AW-1:0] a_addr,
    input  logic [DW-1:0] a_wd,
    input  logic [AW-1:0] b_addr,
    output logic [DW-1:0] b_rd
);
    logic [DW-1:0] mem [1 << AW];
    initial for (int i = 0; i < (1 << AW); i++) mem[i] = '0;
    always_ff @(posedge clk) if (a_we) mem[a_addr] <= a_wd;
    always_ff @(posedge clk) b_rd <= mem[b_addr];
endmodule
