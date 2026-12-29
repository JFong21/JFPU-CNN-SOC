// Simple dual-port RAM, one clock: a write port and a registered read port (block RAM). A read
// of the address being written on the same clock returns the old word.
module dfl_ram #(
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
    (* ram_style = "block" *) logic [W-1:0] mem [DEPTH];
    always_ff @(posedge clk) begin
        if (we) mem[waddr] <= wdata;
        rdata <= mem[raddr];
    end
endmodule
