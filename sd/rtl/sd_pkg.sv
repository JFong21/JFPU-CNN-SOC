// microSD controller (sd_spi.sv, guide 44): register offsets, bit fields, the two CRCs.
//
// The card's CRCs (SD Physical Layer Simplified Specification, 4.5):
//   CRC7  x^7 + x^3 + 1           over the 40 bits of a command (start, transmission, index, argument)
//   CRC16 x^16 + x^12 + x^5 + 1    over every bit of a data block (the CCITT polynomial, start value 0)
// Both shift the message in MSB first, which is the order the bits go down the wire.
package sd_pkg;
    // registers (byte offsets in the 4 KB slot)
    localparam logic [11:0] R_ID      = 12'h000;
    localparam logic [11:0] R_CTRL    = 12'h004;
    localparam logic [11:0] R_CLKDIV  = 12'h008;
    localparam logic [11:0] R_ARG     = 12'h00C;
    localparam logic [11:0] R_CMD     = 12'h010;
    localparam logic [11:0] R_STATUS  = 12'h014;
    localparam logic [11:0] R_RESP0   = 12'h018;
    localparam logic [11:0] R_RESP1   = 12'h01C;
    localparam logic [11:0] R_DLEN    = 12'h020;
    localparam logic [11:0] R_TIMEOUT = 12'h024;
    localparam logic [11:0] R_TOKEN   = 12'h028;
    localparam logic [11:0] R_CRC     = 12'h02C;
    localparam logic [11:0] R_BUF     = 12'h800;      // 0x800-0x9FF: the 512-byte block buffer

    localparam logic [31:0] SD_ID = 32'h5344_5031;    // "SDP1": SD card, SPI mode, version 1

    // CMD fields
    localparam logic [1:0] RT_R1 = 2'd0, RT_R1B = 2'd1, RT_R2 = 2'd2, RT_R3 = 2'd3;   // [7:6] response type
    localparam logic [1:0] DT_NONE = 2'd0, DT_READ = 2'd1, DT_WRITE = 2'd2;          // [9:8] data phase
    localparam int CMD_INIT_BIT = 10;                               // 80 clocks with CS high, no command

    // STATUS bits
    localparam int ST_BUSY = 0, ST_DONE = 1, ST_ERR = 2;
    localparam int E_RTO   = 8;    // no response: no R1 within NCR bytes, or no data response
    localparam int E_DTO   = 9;    // no start token before TIMEOUT
    localparam int E_DCRC  = 10;   // read block CRC16 mismatch
    localparam int E_DTOK  = 11;   // the card sent a data error token instead of the block
    localparam int E_WCRC  = 12;   // write rejected: the card saw a CRC error
    localparam int E_WERR  = 13;   // write rejected: write error (or a response this spec doesn't define)
    localparam int E_BTO   = 14;   // still busy at TIMEOUT
    localparam int E_R1    = 15;   // a data command's R1 was not 0, so no data moved
    localparam int E_NOCARD = 16;  // command with the card's power off or no card in the slot
    localparam int E_ABORT = 17;   // CTRL.ABORT (or power off) stopped a command
    localparam int ST_CD   = 24;   // a card is in the slot
    localparam int ST_PWR  = 25;   // CTRL.PWR
    localparam int N_ERR   = 10;   // bits 8..17

    function automatic logic [6:0] crc7_byte(input logic [6:0] c_in, input logic [7:0] d);
        logic [6:0] c;
        logic       fb;
        c = c_in;
        for (int i = 7; i >= 0; i--) begin
            fb = c[6] ^ d[i];
            c  = {c[5:0], 1'b0};
            if (fb) c = c ^ 7'h09;
        end
        return c;
    endfunction

    function automatic logic [15:0] crc16_byte(input logic [15:0] c_in, input logic [7:0] d);
        logic [15:0] c;
        logic        fb;
        c = c_in;
        for (int i = 7; i >= 0; i--) begin
            fb = c[15] ^ d[i];
            c  = {c[14:0], 1'b0};
            if (fb) c = c ^ 16'h1021;
        end
        return c;
    endfunction
endpackage
