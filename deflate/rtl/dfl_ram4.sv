// Byte RAM written a byte a clock, read 4 bytes a clock from any byte address: four banks
// (address mod 4), each reading the word that holds its byte of the 4. rdata[8*i +: 8] is the
// byte at raddr + i, one clock after raddr (block RAM).
module dfl_ram4 #(
    parameter int DEPTH = 32768,             // bytes, a power of 2 (>= 8)
    localparam int AW   = $clog2(DEPTH)
)(
    input  logic          clk,
    input  logic          we,
    input  logic [AW-1:0] waddr,
    input  logic [7:0]    wdata,
    input  logic [AW-1:0] raddr,
    output logic [31:0]   rdata
);
    logic [7:0]    bq [4];
    logic [1:0]    sh;                   // raddr mod 4, one clock late
    always_ff @(posedge clk) sh <= raddr[1:0];
    for (genvar b = 0; b < 4; b++) begin : g_bank
        logic [AW-3:0] ra;
        // bank b holds the byte at raddr + ((b - raddr) mod 4): in the next word when b < raddr mod 4
        assign ra = raddr[AW-1:2] + (AW-2)'(2'(b) < raddr[1:0]);
        dfl_ram #(.W (8), .DEPTH (DEPTH / 4)) u_bank (.clk, .we (we && waddr[1:0] == 2'(b)),
            .waddr (waddr[AW-1:2]), .wdata, .raddr (ra), .rdata (bq[b]));
    end
    for (genvar i = 0; i < 4; i++) begin : g_out
        assign rdata[8*i +: 8] = bq[2'(sh + 2'(i))];
    end
endmodule
