// A block RAM: port A writes and reads (the old word when it writes), port B reads; reads take
// one clock. Its own module, in the vendor's template, so each one maps to block RAM on its own
// (as stab/rtl/vs_ram.sv).
module sr_ram #(
    parameter int W = 64,
    parameter int D = 1024,
    localparam int AW = $clog2(D)
)(
    input  logic          clk,
    input  logic          a_we,
    input  logic [AW-1:0] a_addr,
    input  logic [W-1:0]  a_wd,
    output logic [W-1:0]  a_rd,
    input  logic [AW-1:0] b_addr,
    output logic [W-1:0]  b_rd
);
    (* ram_style = "block" *) logic [W-1:0] mem [D];
    always_ff @(posedge clk) begin
        if (a_we) mem[a_addr] <= a_wd;
        a_rd <= mem[a_addr];
    end
    always_ff @(posedge clk) b_rd <= mem[b_addr];
endmodule
