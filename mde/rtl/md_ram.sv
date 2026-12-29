// Simple dual-port RAM, one clock: a write port and a registered read port. A read of the
// address being written on the same clock returns the old word. No reset (block RAM can't be
// reset; see guide 65.9: a RAM written from a process with an asynchronous reset turns into
// flip-flops in Vivado).
module md_ram #(
    parameter int W     = 32,
    parameter int DEPTH = 1024,
    localparam int AW   = DEPTH > 1 ? $clog2(DEPTH) : 1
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
