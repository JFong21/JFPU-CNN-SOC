// A block RAM: port A reads (data two clocks after the address: the RAM's register and its output
// register), port B writes. Vivado: simple dual port, read-first.
module qs_ram #(
    parameter int W = 36,
    parameter int D = 4096,
    parameter int AW = $clog2(D)
)(
    input  logic          clk,
    input  logic [AW-1:0] a_addr,
    output logic [W-1:0]  a_q,
    input  logic [AW-1:0] b_addr,
    input  logic          b_we,
    input  logic [W-1:0]  b_d
);
    (* ram_style = "block" *) logic [W-1:0] mem [D];
    logic [W-1:0] a1;
    always_ff @(posedge clk) begin
        a1  <= mem[a_addr];
        a_q <= a1;
    end
    always_ff @(posedge clk)
        if (b_we) mem[b_addr] <= b_d;
endmodule
