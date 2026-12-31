// True dual-port RAM, one clock, read data a clock after the address (a block RAM on Xilinx: the
// polynomial slots are 128 x 24, the byte memory 16K x 8). Writing and reading one address on the
// two ports in the same clock never happens here (the engine's schedules keep them apart).
module mk_sram #(
    parameter int W = 24,
    parameter int D = 128
)(
    input  logic                 clk,
    input  logic                 we_a,
    input  logic [$clog2(D)-1:0] addr_a,
    input  logic [W-1:0]         din_a,
    output logic [W-1:0]         dout_a,
    input  logic                 we_b,
    input  logic [$clog2(D)-1:0] addr_b,
    input  logic [W-1:0]         din_b,
    output logic [W-1:0]         dout_b
);
    (* ram_style = "block" *) logic [W-1:0] mem [D];
    initial for (int i = 0; i < D; i++) mem[i] = '0;
    always_ff @(posedge clk) begin
        if (we_a) mem[addr_a] <= din_a;
        dout_a <= mem[addr_a];
    end
    always_ff @(posedge clk) begin
        if (we_b) mem[addr_b] <= din_b;
        dout_b <= mem[addr_b];
    end
endmodule
