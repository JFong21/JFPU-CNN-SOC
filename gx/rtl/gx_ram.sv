// A block RAM with two ports, read-first, two read registers (the RAM's own and its output
// register): data comes two clocks after the address. Port A reads; port B reads or writes.
module gx_ram #(
    parameter int W = 18,
    parameter int D = 8192,
    parameter int AW = $clog2(D)
)(
    input  logic          clk,
    input  logic [AW-1:0] a_addr,
    output logic [W-1:0]  a_q,
    input  logic [AW-1:0] b_addr,
    input  logic          b_we,
    input  logic [W-1:0]  b_d,
    output logic [W-1:0]  b_q
);
    (* ram_style = "block" *) logic [W-1:0] mem [D];
    logic [W-1:0] a1, b1;
    always_ff @(posedge clk) begin
        a1  <= mem[a_addr];
        a_q <= a1;
    end
    always_ff @(posedge clk) begin
        if (b_we) mem[b_addr] <= b_d;
        b1  <= mem[b_addr];
        b_q <= b1;
    end
endmodule
