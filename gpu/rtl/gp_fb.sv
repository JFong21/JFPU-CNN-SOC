// Double framebuffer: two W x H pictures of RGB444 pixels, stored as words of one block of 16
// pixels (192 bits), the unit gp_core writes. The core writes the back picture while the VGA
// scan reads the front one; gp_gpu swaps them in vertical blanking.
// Read latency 3 clocks (address register, RAM, output register).
//
// The 2 x 4800 words are kept as two memories, 8192 deep and 1408 deep (at 320 x 240), not
// one 9600 deep: Vivado built the single memory 16384 deep out of 16K x 2 block RAMs (96
// RAMB36 for 51 RAMB36 of bits); split, the pieces fit 8K x 4 (48) and 2K x 18 (12).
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
    localparam int TOT = 2 * NWORD;
    localparam int AW  = $clog2(TOT);
    localparam int LO  = (TOT == (1 << AW)) ? TOT : (1 << (AW - 1));   // largest power of 2 <= TOT
    localparam int HI  = TOT - LO;                                      // the rest (0: one memory)
    localparam int LW  = LO > 1 ? $clog2(LO) : 1;
    localparam int HW  = HI > 1 ? $clog2(HI) : 1;

    logic [AW-1:0] wa, ra;
    logic          rhi;
    logic [DW-1:0] q, qlo;
    assign wa = AW'(waddr) + (wbuf ? AW'(NWORD) : AW'(0));

    (* ram_style = "block" *) logic [DW-1:0] mlo [LO];
    initial for (int i = 0; i < LO; i++) mlo[i] = '0;
    always_ff @(posedge clk) begin
        if (we && (HI == 0 || wa < AW'(LO))) mlo[LW'(wa)] <= wd;
        ra  <= AW'(raddr) + (rbuf ? AW'(NWORD) : AW'(0));
        qlo <= mlo[LW'(ra)];
        rhi <= HI != 0 && ra >= AW'(LO);
    end

    if (HI > 0) begin : g_hi
        (* ram_style = "block" *) logic [DW-1:0] mhi [HI];
        logic [DW-1:0] qhi;
        initial for (int i = 0; i < HI; i++) mhi[i] = '0;
        // addresses LO .. TOT-1 < 2 * LO: the low LW bits are the offset into mhi
        always_ff @(posedge clk) begin
            if (we && wa >= AW'(LO)) mhi[HW'(wa)] <= wd;
            qhi <= mhi[HW'(ra)];
        end
        assign q = rhi ? qhi : qlo;
    end else begin : g_one
        assign q = qlo;
    end

    always_ff @(posedge clk) rd <= q;
endmodule
