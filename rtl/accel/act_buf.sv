// Activation buffer, BANKS byte-wide banks (spec 6.1). 8 KB as 8 x 1024 in the default
// build; the BIG build (fw/detect.c) has 64 KB as 16 x 4096.
// byte address a lives in bank a % BANKS, row a / BANKS.
//
// Port A (bus, 32-bit): word at byte 4w hits banks (4w)%BANKS .. +3, all in one row,
//   since 4 divides BANKS. sel gates each byte.
// Port B (engine): reads return BANKS consecutive bytes a..a+BANKS-1, unaligned, in
//   logical order; writes take 8 consecutive bytes. Logical byte i sits in bank
//   (a+i)%BANKS; bank b uses row (a/BANKS) + (b < a%BANKS). Read data comes back one cycle
//   later, two with RD_REG. wmask[i] gates logical byte i.
// RD_REG also registers port A's read data. The core needs an ack on the next cycle and can't
// wait, so with RD_REG a bus read returns the word the previous access to this buffer addressed
// (read or write; a write's word as it was before the write): read twice. That holds however
// far apart the two reads are and whatever else is on the bus between them.
module act_buf #(
    parameter int BANKS  = 8,
    parameter int AW     = 13,
    parameter bit RD_REG = 0,
    localparam int LB    = $clog2(BANKS)
)(
    input  logic        clk,
    input  logic        rst_n,
    // port A: Wishbone slave
    input  logic        stb,
    input  logic        we,
    input  logic [31:0] adr,
    input  logic [31:0] dat_w,
    input  logic [3:0]  sel,
    output logic        ack,
    output logic [31:0] dat_r,
    // port B: engine
    input  logic              b_en,
    input  logic [AW-1:0]     b_addr,
    input  logic [7:0]        b_wmask,   // 0 = read
    input  logic [63:0]       b_wdata,
    output logic [8*BANKS-1:0] b_rdata
);
    localparam int RW = AW - LB;

    logic [RW-1:0]   a_row;
    logic [LB-3:0]   a_grp;              // which 4 banks the word selects
    assign a_row = adr[AW-1:LB];
    assign a_grp = adr[LB-1:2];

    logic [RW-1:0] b_row0;
    logic [LB-1:0] b_off;
    assign b_row0 = b_addr[AW-1:LB];
    assign b_off  = b_addr[LB-1:0];

    logic [7:0] bank_a_q [BANKS];
    logic [7:0] bank_b_q [BANKS];

    for (genvar k = 0; k < BANKS; k++) begin : g_bank
        // port A: this bank is in the group the word selects; byte lane k%4
        logic       a_en_k, a_we_k;
        assign a_en_k = stb && (a_grp == (LB-2)'(k / 4));
        assign a_we_k = we && sel[k % 4];

        // port B: logical byte i = (k - off) % BANKS lands here
        logic [LB-1:0] i;
        logic [RW-1:0] row;
        assign i   = LB'(k) - b_off;
        assign row = b_row0 + ((LB'(k) < b_off) ? RW'(1) : RW'(0));

        tdp_ram #(.WIDTH(8), .DEPTH(1 << RW)) u_bank (
            .clk     (clk),
            .a_en    (a_en_k),
            .a_we    (a_we_k),
            .a_addr  (a_row),
            .a_wdata (dat_w[8*(k%4) +: 8]),
            .a_rdata (bank_a_q[k]),
            .b_en    (b_en),
            .b_we    (i <= LB'(7) && b_wmask[i[2:0]]),
            .b_addr  (row),
            .b_wdata (b_wdata[8*i[2:0] +: 8]),
            .b_rdata (bank_b_q[k])
        );
    end

    // port A read data and ack
    logic [LB-3:0] a_grp_q;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ack     <= 1'b0;
            a_grp_q <= '0;
        end else begin
            ack     <= stb;
            // only on a request: with RD_REG the mux below is used a cycle later than the
            // request, when adr can show anything (another slave's address, or the core's
            // MEM stage between strobes), and the word must still be this memory's last one
            if (stb) a_grp_q <= a_grp;
        end
    end
    logic [31:0] a_mux;
    always_comb begin
        for (int b = 0; b < 4; b++)
            a_mux[8*b +: 8] = bank_a_q[{a_grp_q, 2'(b)}];
    end
    if (RD_REG) begin : g_a_reg
        always_ff @(posedge clk) dat_r <= a_mux;
    end else begin : g_a_comb
        assign dat_r = a_mux;
    end

    // port B read: rotate the banks back into logical byte order
    logic [LB-1:0] b_off_q;
    logic [7:0]    bank_r [BANKS];
    logic [LB-1:0] off_r;
    always_ff @(posedge clk) if (b_en) b_off_q <= b_off;
    if (RD_REG) begin : g_rd_reg
        always_ff @(posedge clk) begin
            bank_r <= bank_b_q;
            off_r  <= b_off_q;
        end
    end else begin : g_rd_comb
        assign bank_r = bank_b_q;
        assign off_r  = b_off_q;
    end
    always_comb begin
        for (int i = 0; i < BANKS; i++)
            b_rdata[8*i +: 8] = bank_r[LB'(i) + off_r];
    end
endmodule
