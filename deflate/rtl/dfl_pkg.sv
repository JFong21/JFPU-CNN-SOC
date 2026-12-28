// DEFLATE (RFC 1951) code tables as functions: length and distance codes with their extra bits,
// the fixed Huffman code lengths. Small priority encoders, no ROMs.
package dfl_pkg;
    // the order the code-length code's lengths are sent in
    function automatic logic [4:0] cl_order(input logic [4:0] i);
        case (i)
            5'd0: return 5'd16;  5'd1: return 5'd17;  5'd2: return 5'd18;  5'd3: return 5'd0;
            5'd4: return 5'd8;   5'd5: return 5'd7;   5'd6: return 5'd9;   5'd7: return 5'd6;
            5'd8: return 5'd10;  5'd9: return 5'd5;   5'd10: return 5'd11; 5'd11: return 5'd4;
            5'd12: return 5'd12; 5'd13: return 5'd3;  5'd14: return 5'd13; 5'd15: return 5'd2;
            5'd16: return 5'd14; 5'd17: return 5'd1;  default: return 5'd15;
        endcase
    endfunction

    // index of the highest set bit of a nonzero value (0 for 0)
    function automatic logic [3:0] msb15(input logic [14:0] x);
        logic [3:0] m;
        m = 4'd0;
        for (int i = 0; i < 15; i++) if (x[i]) m = 4'(i);
        return m;
    endfunction

    // match length - 3 (0..255) -> length code index 0..28 (symbol 257 + index), extra bits
    // and their count
    typedef struct packed {
        logic [4:0] code;
        logic [4:0] value;
        logic [2:0] nbits;
    } lcode_t;
    function automatic lcode_t len_code(input logic [7:0] x);
        lcode_t r;
        logic [3:0] m;
        m = msb15({7'd0, x});
        if (x < 8'd8) begin
            r.code = 5'(x); r.value = '0; r.nbits = '0;
        end else if (x == 8'd255) begin
            r.code = 5'd28; r.value = '0; r.nbits = '0;
        end else begin
            r.nbits = 3'(m - 4'd2);
            r.code  = ({1'b0, m - 4'd1} << 2) | 5'((x >> (m - 4'd2)) & 8'd3);
            r.value = 5'(x & ((8'd1 << r.nbits) - 8'd1));
        end
        return r;
    endfunction

    // distance - 1 (0..32767) -> distance code 0..29, extra bits and their count
    typedef struct packed {
        logic [4:0]  code;
        logic [12:0] value;
        logic [3:0]  nbits;
    } dcode_t;
    function automatic dcode_t dist_code(input logic [14:0] x);
        dcode_t r;
        logic [3:0] m;
        m = msb15(x);
        if (x < 15'd4) begin
            r.code = 5'(x); r.value = '0; r.nbits = '0;
        end else begin
            r.nbits = m - 4'd1;
            r.code  = 5'({m, 1'b0} | 5'((x >> (m - 4'd1)) & 15'd1));
            r.value = 13'(x & ((15'd1 << r.nbits) - 15'd1));
        end
        return r;
    endfunction

    // the extra-bit count of a length code index / distance code (for the bit costs)
    function automatic logic [2:0] len_extra(input logic [4:0] c);
        return (c < 5'd8 || c == 5'd28) ? 3'd0 : 3'((c - 5'd4) >> 2);
    endfunction
    function automatic logic [3:0] dist_extra(input logic [4:0] c);
        return c < 5'd4 ? 4'd0 : 4'((c - 5'd2) >> 1);
    endfunction

    // fixed Huffman code length of literal/length symbol s (0..287)
    function automatic logic [3:0] fixed_len(input logic [8:0] s);
        if (s < 9'd144) return 4'd8;
        if (s < 9'd256) return 4'd9;
        if (s < 9'd280) return 4'd7;
        return 4'd8;
    endfunction

    // table space shared by the three Huffman codes (frequency, length and code RAMs)
    localparam int T_LIT  = 0;      // 286 literal/length symbols
    localparam int T_DIST = 288;    // 30 distance codes
    localparam int T_CL   = 320;    // 19 code-length symbols
endpackage
