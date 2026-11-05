// Activation buffer, 8 KB as 8 byte-wide banks x 1024 rows (spec 6.1).
// byte address a lives in bank a[2:0], row a >> 3.
//
// Port A (bus, 32-bit): word at byte 4w hits banks (4w)&7 .. +3, all in row
//   (4w)>>3 - 4 divides 8 so it never straddles a row. sel gates each byte.
// Port B (engine, 64-bit): any 8 consecutive bytes a..a+7, unaligned. Logical
//   byte i sits in bank (a+i)&7; bank b uses row (a>>3) + (b < a[2:0]). Read data
//   comes back in logical order one cycle later. wmask[i] gates logical byte i.
module act_buf (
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
    input  logic        b_en,
    input  logic [12:0] b_addr,
    input  logic [7:0]  b_wmask,         // 0 = read
    input  logic [63:0] b_wdata,
    output logic [63:0] b_rdata
);
    logic [9:0] a_row;
    logic       a_hi;
    assign a_row = adr[12:3];
    assign a_hi  = adr[2];

    logic [9:0] b_row0;
    logic [2:0] b_off;
    assign b_row0 = b_addr[12:3];
    assign b_off  = b_addr[2:0];

    logic [7:0] bank_a_q [8];
    logic [7:0] bank_b_q [8];

    for (genvar k = 0; k < 8; k++) begin : g_bank
        // port A: this bank is in the half the word selects; byte lane k%4
        logic       a_en_k, a_we_k;
        assign a_en_k = stb && (a_hi == (k >= 4));
        assign a_we_k = we && sel[k % 4];

        // port B: logical byte i = (k - off) & 7 lands here
        logic [2:0] i;
        logic [9:0] row;
        assign i   = 3'(k) - b_off;
        assign row = b_row0 + ((3'(k) < b_off) ? 10'd1 : 10'd0);

        tdp_ram #(.WIDTH(8), .DEPTH(1024)) u_bank (
            .clk     (clk),
            .a_en    (a_en_k),
            .a_we    (a_we_k),
            .a_addr  (a_row),
            .a_wdata (dat_w[8*(k%4) +: 8]),
            .a_rdata (bank_a_q[k]),
            .b_en    (b_en),
            .b_we    (b_wmask[i]),
            .b_addr  (row),
            .b_wdata (b_wdata[8*i +: 8]),
            .b_rdata (bank_b_q[k])
        );
    end

    // port A read data and ack
    logic a_hi_q;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ack    <= 1'b0;
            a_hi_q <= 1'b0;
        end else begin
            ack    <= stb;
            a_hi_q <= a_hi;
        end
    end
    assign dat_r = a_hi_q ? {bank_a_q[7], bank_a_q[6], bank_a_q[5], bank_a_q[4]}
                          : {bank_a_q[3], bank_a_q[2], bank_a_q[1], bank_a_q[0]};

    // port B read: rotate the banks back into logical byte order
    logic [2:0] b_off_q;
    always_ff @(posedge clk) if (b_en) b_off_q <= b_off;
    always_comb begin
        for (int i = 0; i < 8; i++)
            b_rdata[8*i +: 8] = bank_b_q[3'(i) + b_off_q];
    end
endmodule
