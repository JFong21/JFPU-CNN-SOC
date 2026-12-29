// Double framebuffer: two W x H pictures of 12-bit pixels (RGB444) in one block RAM array
// (2 x 76,800 x 12 bits = 60 RAMB36 for 320 x 240). The ray tracer writes the back picture
// while the VGA scan reads the front one; they swap in vertical blanking.
// Addresses are registered before the RAM (they fan out to 60 RAMs), then the RAM output
// register and one more for the cascade's muxes: read latency 3 clocks, writes land 1 later.
module rt_fb #(
    parameter int NPIX = 320 * 240
)(
    input  logic        clk,
    input  logic        we,
    input  logic        wbuf,              // picture written
    input  logic [16:0] waddr,             // pixel index y * W + x
    input  logic [11:0] wd,
    input  logic        rbuf,              // picture read
    input  logic [16:0] raddr,
    output logic [11:0] rd
);
    localparam int AW = $clog2(2 * NPIX);
    (* ram_style = "block" *) logic [11:0] mem [2 * NPIX];
    logic [AW-1:0] wa, ra;
    logic          we1;
    logic [11:0]   wd1, q1;
    always_ff @(posedge clk) begin
        wa  <= AW'(waddr) + (wbuf ? AW'(NPIX) : AW'(0));
        ra  <= AW'(raddr) + (rbuf ? AW'(NPIX) : AW'(0));
        we1 <= we;
        wd1 <= wd;
    end
    always_ff @(posedge clk) begin
        if (we1) mem[wa] <= wd1;
        q1 <= mem[ra];
        rd <= q1;
    end
endmodule
