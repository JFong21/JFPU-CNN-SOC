// Double framebuffer: two W x H pictures of RGB444 pixels, stored as words of one block of 16
// pixels (192 bits), the unit gp_core writes. ~55 RAMB36 at 320 x 240. The core writes the
// back picture while the VGA scan reads the front one; gp_gpu swaps them in vertical blanking.
// Read latency 3 clocks (address register, RAM, output register).
module gp_fb #(
    parameter int NWORD = 320 * 240 / 16,
    parameter int DW    = 192
)(
    input  logic                       clk,
    input  logic                       we,
    input  logic                       wbuf,
    input  logic [$clog2(NWORD)-1:0]   waddr,
    input  logic [DW-1:0]              wd,
    input  logic                       rbuf,
    input  logic [$clog2(NWORD)-1:0]   raddr,
    output logic [DW-1:0]              rd
);
    localparam int AW = $clog2(2 * NWORD);
    (* ram_style = "block" *) logic [DW-1:0] mem [2 * NWORD];
    logic [AW-1:0] ra;
    logic [DW-1:0] q;
    initial for (int i = 0; i < 2 * NWORD; i++) mem[i] = '0;
    always_ff @(posedge clk) begin
        if (we) mem[AW'(waddr) + (wbuf ? AW'(NWORD) : AW'(0))] <= wd;
        ra <= AW'(raddr) + (rbuf ? AW'(NWORD) : AW'(0));
        q  <= mem[ra];
        rd <= q;
    end
endmodule
