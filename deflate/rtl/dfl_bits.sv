// Bit packer: groups of up to 32 bits in (LSB first, as DEFLATE sends them), bytes out. A put
// of 0 bits with p_align pads with zeros to the next byte boundary. p_last marks the put whose
// bits end the stream: the byte holding its last bit goes out with m_last (the put must end on
// a byte boundary: an aligned put or whole bytes after one).
module dfl_bits (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        p_valid,
    output logic        p_ready,
    input  logic [31:0] p_bits,
    input  logic [5:0]  p_len,       // 0..32
    input  logic        p_align,     // pad to a byte boundary (p_len ignored)
    input  logic        p_last,
    output logic [2:0]  bitpos,      // bits put so far, mod 8
    output logic        empty,       // nothing pending
    output logic        m_valid,
    input  logic        m_ready,
    output logic [7:0]  m_data,
    output logic        m_last
);
    logic [63:0] acc;
    logic [6:0]  cnt;                // bits held, 0..64
    logic        last_pend;          // the stream's last put is in acc

    assign p_ready = cnt <= 7'd32;
    assign bitpos  = cnt[2:0];
    assign empty   = cnt == '0;
    assign m_valid = cnt >= 7'd8;
    assign m_data  = acc[7:0];
    assign m_last  = last_pend && cnt == 7'd8;

    logic       out, in;
    logic [5:0] n;
    logic [6:0] base;
    assign out  = m_valid && m_ready;
    assign in   = p_valid && p_ready;
    assign n    = p_align ? 6'((8 - {3'd0, cnt[2:0]}) & 7) : p_len;
    assign base = out ? cnt - 7'd8 : cnt;

    logic [31:0] masked;
    assign masked = p_align ? 32'd0 : (p_len >= 6'd32 ? p_bits : p_bits & ((32'd1 << p_len) - 32'd1));

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            acc <= '0;
            cnt <= '0;
            last_pend <= 1'b0;
        end else begin
            logic [63:0] a;
            a = out ? acc >> 8 : acc;
            if (in) a = a | ({32'd0, masked} << base);
            acc <= a;
            cnt <= base + (in ? {1'b0, n} : 7'd0);
            if (in && p_last) last_pend <= 1'b1;
            else if (out && m_last) last_pend <= 1'b0;
        end
    end
endmodule
