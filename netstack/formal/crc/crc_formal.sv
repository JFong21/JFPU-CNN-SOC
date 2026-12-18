// Formal harness for the Ethernet CRC (net_pkg::crc32_byte), the function both MACs use.
//
// The FCS works because of one algebraic fact: if a sender runs its bytes through the CRC
// register c and then appends ~c (LSB first), a receiver that runs ALL of those bytes
// through its own register ends at the same constant, 0xDEBB20E3, whatever the data was.
// So the receiver never has to find where the FCS starts.
//
// That reduces to a statement about four bytes: from ANY register value c, feeding the
// four bytes of ~c ends at the residue. It is purely combinational, so the solver proves it
// for all 2^32 values of c at once: an unbounded proof, not a test of some values.
//
//   p_residue   crc(c, ~c as 4 bytes LSB first) == CRC_RESIDUE, for every c
//   p_check     the CRC of "123456789" is 0xCBF43926 (the published check value of
//               CRC-32/ISO-HDLC, the Ethernet CRC), so the polynomial and bit order are right
module crc_formal (
    input logic        clk,
    input logic [31:0] c                 // any register value: a free input
);
    import net_pkg::*;
    logic [31:0] r, k;
    logic [31:0] nc;
    always_comb begin
        nc = ~c;
        r  = c;
        for (int i = 0; i < 4; i++) r = crc32_byte(r, nc[8*i +: 8]);
        k = CRC_INIT;
        for (int i = 0; i < 9; i++) k = crc32_byte(k, 8'h31 + 8'(i));     // "1".."9"
    end
    always @(*) begin
        p_residue: assert (r == CRC_RESIDUE);
        p_check:   assert (~k == 32'hCBF4_3926);
    end
endmodule
