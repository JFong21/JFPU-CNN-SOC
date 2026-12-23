// RMII transmit MAC, 100 Mbit/s. Sends one frame from a byte buffer:
//   preamble (7 x 0x55) and SFD (0xD5), the len bytes of the buffer, zeros up to MIN_LEN
//   (an Ethernet frame is at least 64 bytes with its FCS), the FCS, then 12 bytes of idle
//   (the inter-packet gap) before done.
// Every byte goes out LSB first, one dibit per clock, so a byte takes 4 clocks.
// The buffer is a RAM with one clock of read latency: rd_addr is valid the clock before
// rd_data is used.
module rmii_tx #(
    parameter int MIN_LEN = 60           // bytes before the FCS (formal uses fewer)
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        start,           // pulse; ignored while busy
    input  logic [10:0] len,             // with start: bytes in the buffer, from offset 0
    output logic        busy,
    output logic        done,            // pulse, after the gap
    output logic        sfd,             // high the clock after the frame's first dibit went
                                         // out: sample ptp_clock at the next edge for the time
                                         // of that dibit's launch on RMII
    output logic [10:0] rd_addr,
    input  logic [7:0]  rd_data,
    output logic        tx_en,
    output logic [1:0]  txd
);
    import net_pkg::*;

    typedef enum logic [2:0] {IDLE, PRE, BODY, FCS, GAP} st_t;
    st_t         st;
    logic [10:0] n;                      // byte index in the current section
    logic [1:0]  d;                      // dibit index in the byte
    logic [10:0] len_q, last;            // last: index of the final body byte
    logic [31:0] crc;
    logic [7:0]  body_b;

    assign busy = st != IDLE;
    // the read for byte n has to be issued the clock before its first dibit
    assign rd_addr = (st != BODY) ? 11'd0 : (d == 2'd3) ? n + 11'd1 : n;
    assign body_b  = (n < len_q) ? rd_data : 8'h00;  // past len: padding

    (* IOB = "TRUE" *) logic       en_o;
    (* IOB = "TRUE" *) logic [1:0] txd_o;
    assign tx_en = en_o;
    assign txd   = txd_o;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= IDLE; n <= '0; d <= '0; len_q <= '0; last <= '0; crc <= CRC_INIT;
            en_o <= 1'b0; txd_o <= '0; done <= 1'b0; sfd <= 1'b0;
        end else begin
            done <= 1'b0;
            // BODY with n = 0, d = 0 is the clock before the edge that launches the first
            // frame dibit (edge e); sfd is high during [e, e+1), so a sample at e+1 reads the
            // time of edge e
            sfd  <= st == BODY && n == 11'd0 && d == 2'd0;
            case (st)
                IDLE: begin
                    en_o  <= 1'b0;
                    txd_o <= '0;
                    if (start) begin
                        st    <= PRE;
                        n     <= '0;
                        d     <= '0;
                        len_q <= len;
                        last  <= (len < 11'(MIN_LEN) ? 11'(MIN_LEN) : len) - 11'd1;
                        crc   <= CRC_INIT;
                    end
                end
                PRE: begin                   // 31 dibits of 01, then 11: 55 55 55 55 55 55 55 D5
                    en_o  <= 1'b1;
                    txd_o <= (n == 11'd7 && d == 2'd3) ? 2'b11 : 2'b01;
                    d     <= d + 2'd1;
                    if (d == 2'd3) begin
                        if (n == 11'd7) begin n <= '0; st <= BODY; end
                        else n <= n + 11'd1;
                    end
                end
                BODY: begin
                    txd_o <= body_b[2*d +: 2];
                    d     <= d + 2'd1;
                    if (d == 2'd3) begin
                        crc <= crc32_byte(crc, body_b);
                        if (n == last) begin n <= '0; st <= FCS; end
                        else n <= n + 11'd1;
                    end
                end
                FCS: begin                   // the complement of the CRC, LSB first
                    txd_o <= ~crc[8*n[1:0] + 2*d +: 2];
                    d     <= d + 2'd1;
                    if (d == 2'd3) begin
                        if (n == 11'd3) begin n <= '0; st <= GAP; end
                        else n <= n + 11'd1;
                    end
                end
                GAP: begin                   // 12 byte times = 48 clocks = 0.96 us of idle
                    en_o  <= 1'b0;
                    txd_o <= '0;
                    d     <= d + 2'd1;
                    if (d == 2'd3) begin
                        if (n == 11'd11) begin st <= IDLE; done <= 1'b1; end
                        else n <= n + 11'd1;
                    end
                end
                default: st <= IDLE;
            endcase
        end
    end
endmodule
