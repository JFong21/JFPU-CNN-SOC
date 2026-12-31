// The reference: 2^REF_AW bases, 4 a byte (the first in bits 7:6), in block RAM (2^20 bases:
// 256 KB, 64 RAMB36). One write port (dn_cmd, the PC's 'W' datagrams), one read port (the
// engine's feed) with 3 clocks of latency: the RAM, its output register, and one more after the
// 64-way pick of the RAM that answers.
module dn_ref #(
    parameter int REF_AW = 20
)(
    input  logic                clk,
    input  logic                we,
    input  logic [REF_AW-3:0]   wa,
    input  logic [7:0]          wd,
    input  logic [REF_AW-3:0]   ra,
    output logic [7:0]          rd
);
    (* ram_style = "block" *) logic [7:0] mem [2 ** (REF_AW - 2)];
    logic [7:0] d1, d2;
    always_ff @(posedge clk) begin
        if (we) mem[wa] <= wd;
        d1 <= mem[ra];
        d2 <= d1;
        rd <= d2;
    end
endmodule
