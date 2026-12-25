// one tile buffer: 1024 x {RGB565, Z16}, one read port (registered), one write port
module gfx_tbuf (
    input  logic        clk,
    input  logic [9:0]  ra,
    output logic [31:0] q,
    input  logic        we,
    input  logic [9:0]  wa,
    input  logic [31:0] wd
);
    logic [31:0] mem [1024];
    always_ff @(posedge clk) begin
        if (we) mem[wa] <= wd;
        q <= mem[ra];
    end
endmodule
