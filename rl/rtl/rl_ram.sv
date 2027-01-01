// Simple dual-port block RAM, no reset: write port A, read port B with two clocks of latency
// (the BRAM's output register), so rd is the word at the address given two clocks before.
module rl_ram #(
    parameter int AW = 14,
    parameter int DW = 64
)(
    input  logic          clk,
    input  logic          we,
    input  logic [AW-1:0] wa,
    input  logic [DW-1:0] wd,
    input  logic [AW-1:0] ra,
    output logic [DW-1:0] rd
);
    (* ram_style = "block" *) logic [DW-1:0] mem [2 ** AW];
    logic [DW-1:0] q;
    always_ff @(posedge clk) begin
        if (we) mem[wa] <= wd;
        q  <= mem[ra];
        rd <= q;
    end
endmodule
