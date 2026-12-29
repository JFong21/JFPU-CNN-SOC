// Distributed RAM: one write port, one asynchronous read port. Written in its own module, in
// the template Vivado recognises, so an array with several readers gets one copy per reader
// (each a LUT RAM) instead of being built from flip-flops and wide multiplexers.
module dfl_lram #(
    parameter int W     = 8,
    parameter int DEPTH = 512,
    localparam int AW   = $clog2(DEPTH)
)(
    input  logic          clk,
    input  logic          we,
    input  logic [AW-1:0] waddr,
    input  logic [W-1:0]  wdata,
    input  logic [AW-1:0] raddr,
    output logic [W-1:0]  rdata
);
    (* ram_style = "distributed" *) logic [W-1:0] mem [DEPTH];
    always_ff @(posedge clk) if (we) mem[waddr] <= wdata;
    assign rdata = mem[raddr];
endmodule
