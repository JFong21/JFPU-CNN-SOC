// A simple dual-port block RAM: port A writes, port B reads when b_en (the word stays on b_rd
// until the next read). Its own module, in the vendor's template, so each one maps to block RAM
// on its own.
module sd_ram #(
    parameter int W = 8,
    parameter int D = 1024,
    localparam int AW = $clog2(D)
)(
    input  logic          clk,
    input  logic          a_we,
    input  logic [AW-1:0] a_addr,
    input  logic [W-1:0]  a_wd,
    input  logic          b_en,
    input  logic [AW-1:0] b_addr,
    output logic [W-1:0]  b_rd
);
    (* ram_style = "block" *) logic [W-1:0] mem [D];
    always_ff @(posedge clk) if (a_we) mem[a_addr] <= a_wd;
    always_ff @(posedge clk) if (b_en) b_rd <= mem[b_addr];
endmodule
