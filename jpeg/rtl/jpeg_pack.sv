// Bit packer: Huffman codes in, the scan's bytes out, one byte a clock at most.
//   - codes are appended MSB first to a 64-bit accumulator (right aligned, n bits valid)
//   - a byte goes out when at least 9 bits are held (so one always stays back until the frame's
//     end is known, and the last byte can carry o_last), or 8 once the frame is flushing
//   - after a 0xFF byte, a 0x00 follows (byte stuffing: 0xFF starts a marker in JPEG)
//   - the flush item pads the last byte with 1 bits; o_last marks the frame's last byte
//     (the stuffed 0x00 when that byte is 0xFF)
// A code is taken while n <= 37, so the accumulator never holds more than 64 bits.
module jpeg_pack (
    input  logic         clk,
    input  logic         rst_n,
    input  logic         i_valid,
    output logic         i_ready,
    input  logic [26:0]  i_bits,
    input  logic [4:0]   i_len,
    input  logic         i_flush,
    output logic         o_valid,
    input  logic         o_ready,
    output logic [7:0]   o_data,
    output logic         o_last
);
    logic [63:0] acc;
    logic [6:0]  n;
    logic        stuff, flushing;
    logic        can, take_byte, stuff_out, take_in;
    logic [7:0]  byte_v;
    logic [6:0]  n1, n2;
    logic [2:0]  pad;
    logic [63:0] acc1;

    assign can       = !o_valid || o_ready;
    assign stuff_out = can && stuff;
    assign take_byte = can && !stuff && (n >= 7'd9 || (flushing && n >= 7'd8));
    assign byte_v    = 8'(acc >> (n - 7'd8));
    assign i_ready   = !flushing && n <= 7'd37;
    assign take_in   = i_valid && i_ready;

    always_comb begin
        n1   = n - (take_byte ? 7'd8 : 7'd0) + (take_in ? 7'(i_len) : 7'd0);
        acc1 = take_in ? ((acc << i_len) | 64'(i_bits)) : acc;
        pad  = 3'(4'd8 - {1'b0, n1[2:0]});          // 0 when n1 is a whole number of bytes
        n2   = n1;
        if (take_in && i_flush && pad != 0) begin
            acc1 = (acc1 << pad) | ((64'd1 << pad) - 64'd1);
            n2   = n1 + 7'(pad);
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            acc <= '0; n <= '0; stuff <= 1'b0; flushing <= 1'b0;
            o_valid <= 1'b0; o_data <= '0; o_last <= 1'b0;
        end else begin
            if (can) o_valid <= 1'b0;
            acc <= acc1;
            n   <= n2;
            if (take_in && i_flush) flushing <= 1'b1;
            if (stuff_out) begin
                o_valid <= 1'b1; o_data <= 8'h00; stuff <= 1'b0;
                o_last  <= flushing && n == 0;
                if (flushing && n == 0) flushing <= 1'b0;
            end else if (take_byte) begin
                o_valid <= 1'b1; o_data <= byte_v;
                stuff   <= byte_v == 8'hFF;
                o_last  <= flushing && n == 7'd8 && byte_v != 8'hFF;
                if (flushing && n == 7'd8 && byte_v != 8'hFF) flushing <= 1'b0;
            end
        end
    end
endmodule
