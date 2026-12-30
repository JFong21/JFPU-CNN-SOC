// Simple dual-port RAM, one clock: a write port with byte enables and a registered read port
// with an enable (the output holds while ren is low, as block RAM does). A read of the address
// being written returns the old word. No reset: block RAM can't be reset (guide 65.9).
module ids_ram #(
    parameter int W     = 64,               // a multiple of 8
    parameter int DEPTH = 512,
    parameter     STYLE = "block",
    localparam int AW   = DEPTH > 1 ? $clog2(DEPTH) : 1
)(
    input  logic           clk,
    input  logic [W/8-1:0] we,
    input  logic [AW-1:0]  waddr,
    input  logic [W-1:0]   wdata,
    input  logic           ren,
    input  logic [AW-1:0]  raddr,
    output logic [W-1:0]   rdata
);
    (* ram_style = STYLE *) logic [W-1:0] mem [DEPTH];
    always_ff @(posedge clk) begin
        for (int b = 0; b < W / 8; b++)
            if (we[b]) mem[waddr][8*b +: 8] <= wdata[8*b +: 8];
        if (ren) rdata <= mem[raddr];
    end
endmodule
