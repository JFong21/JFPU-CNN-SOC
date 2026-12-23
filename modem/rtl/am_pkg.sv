// Acoustic modem constants. The numbers come from model/ammodel.py through am_cfg.svh.
package am_pkg;
`include "am_cfg.svh"
    localparam int AM_G0 = 'o133;              // convolutional code generators (K = 7)
    localparam int AM_G1 = 'o171;
    localparam int AM_SOFT_W = 7;              // combined soft value: up to 8 copies of +-7 = +-56

    // copies of each coded bit for a repetition mode
    function automatic int unsigned rep_of(input logic [1:0] m);
        case (m)
            2'd0:    return AM_REP0;
            2'd1:    return AM_REP1;
            2'd2:    return AM_REP2;
            default: return AM_REP3;
        endcase
    endfunction

    // CRC-8 (0x07, init 0xFF) of the header's first 10 bits, bit 0 first
    function automatic logic [7:0] crc8_10(input logic [9:0] b);
        logic [7:0] c;
        c = 8'hFF;
        for (int i = 0; i < 10; i++)
            c = (c[7] ^ b[i]) ? ((c << 1) ^ 8'h07) : (c << 1);
        return c;
    endfunction

    function automatic logic [7:0] rev8(input logic [7:0] b);
        for (int i = 0; i < 8; i++) rev8[i] = b[7 - i];
    endfunction
endpackage
