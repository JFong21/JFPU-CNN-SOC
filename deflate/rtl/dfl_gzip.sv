// The gzip compressor: bytes in, a .gz file out (RFC 1952 around RFC 1951 DEFLATE).
//   dfl_lz77  greedy hash-chain match finder (history 2**WB bytes)
//   dfl_block blocks: stored, fixed or dynamic Huffman, whichever is smallest; gzip framing
//   CRC-32 of the input here, one byte a clock
// start begins a file (when not busy); its bytes follow on s_*, then a beat with s_eof. The .gz
// bytes come out on m_*, m_last with the last trailer byte. The output for a given input and
// parameters is byte for byte deflate/model/dfl_model.py's gzip().
module dfl_gzip #(
    parameter int WB       = 15,
    parameter int HB       = 15,
    parameter int MAXCHAIN = 16,
    parameter int NICE     = 258,
    parameter int SYMMAX   = 8192,
    parameter int RAWLIM   = 16384
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        start,
    output logic        busy,
    input  logic        s_valid,
    output logic        s_ready,
    input  logic [7:0]  s_data,
    input  logic        s_eof,
    output logic        m_valid,
    input  logic        m_ready,
    output logic [7:0]  m_data,
    output logic        m_last,
    output logic [31:0] n_in,            // bytes taken
    output logic [31:0] n_cand,          // match candidates compared (wraps)
    output logic [15:0] n_stored,        // blocks sent each way
    output logic [15:0] n_fixed,
    output logic [15:0] n_dyn
);
    // a stored block is read back from the history: all of it must still be there
    initial if (RAWLIM + 257 > (1 << WB) - 511)
        $fatal(1, "dfl_gzip: RAWLIM %0d too big for a 2**%0d history", RAWLIM, WB);

    logic          l_busy, b_busy, sym_valid, sym_ready, sym_lit, sym_eof, hold, hold_now, hold_ack;
    logic [7:0]    sym_data, h_data;
    logic [14:0]   sym_dist;
    logic [WB-1:0] h_addr;
    logic          go;
    assign go   = start && !busy;
    assign busy = l_busy || b_busy;

    dfl_lz77 #(.WB (WB), .HB (HB), .MAXCHAIN (MAXCHAIN), .NICE (NICE)) u_lz77 (
        .clk, .rst_n, .start (go), .busy (l_busy), .s_valid, .s_ready, .s_data, .s_eof,
        .m_valid (sym_valid), .m_ready (sym_ready), .m_lit (sym_lit), .m_data (sym_data),
        .m_dist (sym_dist), .m_eof (sym_eof), .hold, .hold_now, .hold_ack, .h_addr, .h_data, .n_in, .n_cand
    );

    // CRC-32 (reflected, polynomial 0xEDB88320) of the bytes the match finder takes
    logic [31:0] crc;
    function automatic logic [31:0] crc8(input logic [31:0] c, input logic [7:0] d);
        logic [31:0] r;
        r = c;
        for (int b = 0; b < 8; b++) r = (r >> 1) ^ ((r[0] ^ d[b]) ? 32'hEDB88320 : 32'd0);
        return r;
    endfunction
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) crc <= '1;
        else if (go) crc <= '1;
        else if (s_valid && s_ready && !s_eof) crc <= crc8(crc, s_data);
    end

    dfl_block #(.WB (WB), .SYMMAX (SYMMAX), .RAWLIM (RAWLIM)) u_block (
        .clk, .rst_n, .start (go), .busy (b_busy), .s_valid (sym_valid), .s_ready (sym_ready),
        .s_lit (sym_lit), .s_data (sym_data), .s_dist (sym_dist), .s_eof (sym_eof), .hold,
        .hold_now, .hold_ack, .h_addr, .h_data, .crc (~crc), .isize (n_in), .m_valid, .m_ready, .m_data,
        .m_last, .n_stored, .n_fixed, .n_dyn
    );
endmodule
