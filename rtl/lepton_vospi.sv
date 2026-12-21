// FLIR Lepton 3.x thermal camera, VoSPI (video over SPI) receiver.
//
// The Lepton 3.5 is a 160 x 120 long-wave infrared camera. With radiometry and TLinear on (the
// Lepton 3.5's power-up defaults) every pixel is a temperature in hundredths of a kelvin:
// 30515 = 305.15 K = 32.0 C. It sends its picture as 164-byte packets over SPI, mode 3
// (clock idles high, the camera changes MISO after a falling edge; we take each bit just before
// the next falling edge, so slow pads and wiring are fine):
//
//   byte  0..1   ID: [15:12] TTT (the segment number, only in packet 20), [11:0] packet number
//                0..59. An ID of xFxx is a discard packet: the camera has nothing ready yet.
//   byte  2..3   CRC-16-CCITT (x^16 + x^12 + x^5 + 1, initial 0) over the whole packet, taken
//                with the ID's top four bits and the CRC field itself as zeros
//   byte  4..163 80 pixels, 16 bits each, most significant byte first
//
// Two packets make one 160-pixel row, 60 packets one segment (30 rows), four segments one
// frame. Packet 20 says which quarter of the picture its segment is (1..4); 0 means the segment
// is a repeat the host should throw away (the camera makes 27 segments-sets a second but only
// 8.7 new frames). If the host falls out of step (a CRC error, a packet out of order) the
// camera only finds it again after the host keeps CS high for at least 185 ms, so that's what
// this block does (RESYNC_CYCLES).
//
// Downstream (thermal_stats.sv) gets each pixel as it arrives with its place in the segment,
// and is told when a segment starts, is thrown away, or ends with its number. It can't know
// the segment number until packet 20, so it must hold a segment's results until seg_end.
module lepton_vospi #(
    parameter int SCK_HALF      = 4,              // clocks per half SPI clock: 100 MHz / 8 = 12.5 MHz
    parameter int RESYNC_CYCLES = 18_500_000,     // CS high this long to resync: 185 ms at 100 MHz
    parameter int PKTS          = 60              // packets per segment
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        en,                       // 0: CS high, nothing read
    // the camera
    output logic        sck,
    output logic        cs_n,
    input  logic        miso,
    // pixels, in order
    output logic        px_valid,
    output logic [4:0]  px_row,                   // row inside the segment, 0..29
    output logic [7:0]  px_x,                     // 0..159
    output logic [15:0] px_val,
    output logic        seg_start,                // packet 0 of a segment arrived (its header)
    output logic        seg_abort,                // the segment being read is no good
    output logic        seg_end,                  // packet 59 arrived with a good CRC
    output logic [2:0]  seg_num,                  // with seg_end: 1..4, 0 = a repeat to ignore
    // status
    output logic        syncing,                  // holding CS high to resync
    output logic        crc_err,                  // one-cycle pulses, for counters
    output logic        order_err
);
    localparam int HW = $clog2(SCK_HALF * 2);
    localparam int RW = $clog2(RESYNC_CYCLES + 1);

    // MISO through two flops. The camera changes MISO after each falling SCK edge and holds it
    // until the next one, so the bit is taken at the end of the SCK-high half (sample, the
    // clock before the next fall): miso_s2 then shows the pin as it was 2*SCK_HALF-3 clocks
    // after SCK went low at the pin (50 ns at SCK_HALF = 4), room for the pads, the camera's
    // clock-to-out and the wiring, and still 2 clocks before the bit can change
    logic miso_s1, miso_s2;
    always_ff @(posedge clk) begin
        miso_s1 <= miso;
        miso_s2 <= miso_s1;
    end

    typedef enum logic [1:0] {OFF, RESYNC, READ} state_t;
    state_t        state;
    logic [HW-1:0] ph;                        // phase inside one SPI clock
    logic [RW-1:0] rs_cnt;
    logic [2:0]    bitn;
    logic [7:0]    byten;                     // 0..163
    logic [7:0]    sh;                        // byte being shifted in
    logic [15:0]   id, crc_rx, crc;
    logic [6:0]    exp_pkt;                   // the packet number we expect next
    logic          discard;                   // this packet is a discard packet
    logic          in_seg;                    // a segment is open (packet 0 seen, no error since)
    logic          hi_byte;                   // the pixel's first byte is in pix_hi
    logic [7:0]    pix_hi;
    logic [11:0]   pkt;                       // this packet's number

    logic rise, sample_bit;
    assign rise       = state == READ && ph == HW'(2 * SCK_HALF - 1);   // the sample point
    assign sample_bit = miso_s2;

    // CRC-16-CCITT, one bit at a time, of the bit as the CRC sees it
    logic crc_in;
    always_comb begin
        crc_in = sample_bit;
        if (byten == 8'd0 && bitn < 3'd4) crc_in = 1'b0;          // the ID's top four bits
        if (byten == 8'd2 || byten == 8'd3) crc_in = 1'b0;        // the CRC field
    end
    logic [15:0] crc_next;
    assign crc_next = {crc[14:0], 1'b0} ^ ((crc[15] ^ crc_in) ? 16'h1021 : 16'h0000);

    logic [7:0] byte_now;                     // the byte complete at this sample point
    assign byte_now = {sh[6:0], sample_bit};

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= OFF; sck <= 1'b1; cs_n <= 1'b1; ph <= '0; rs_cnt <= '0;
            bitn <= '0; byten <= '0; sh <= '0; id <= '0; crc_rx <= '0; crc <= '0;
            exp_pkt <= '0; discard <= 1'b0; in_seg <= 1'b0; hi_byte <= 1'b0; pix_hi <= '0;
            pkt <= '0;
            px_valid <= 1'b0; px_row <= '0; px_x <= '0; px_val <= '0;
            seg_start <= 1'b0; seg_abort <= 1'b0; seg_end <= 1'b0; seg_num <= '0;
            crc_err <= 1'b0; order_err <= 1'b0;
        end else begin
            px_valid <= 1'b0; seg_start <= 1'b0; seg_abort <= 1'b0; seg_end <= 1'b0;
            crc_err <= 1'b0; order_err <= 1'b0;
            case (state)
            OFF: begin
                cs_n <= 1'b1; sck <= 1'b1;
                if (en) begin
                    state  <= RESYNC;                     // always start from a known place
                    rs_cnt <= RW'(RESYNC_CYCLES);
                end
            end
            RESYNC: begin
                cs_n <= 1'b1; sck <= 1'b1;
                if (!en) state <= OFF;
                else if (rs_cnt != '0) rs_cnt <= rs_cnt - 1'b1;
                else begin
                    state <= READ; cs_n <= 1'b0; ph <= '0;
                    bitn <= '0; byten <= '0; crc <= '0; exp_pkt <= '0; in_seg <= 1'b0;
                end
            end
            READ: begin : rd
                logic end_now;                    // a segment ends at this clock
                end_now = 1'b0;
                ph <= ph == HW'(2 * SCK_HALF - 1) ? '0 : ph + 1'b1;
                if (ph == '0) sck <= 1'b0;                // the camera shifts out the next bit
                if (ph == HW'(SCK_HALF)) sck <= 1'b1;     // mode 3: the camera's sample edge
                if (rise) begin
                    crc  <= crc_next;
                    sh   <= byte_now;
                    bitn <= bitn + 1'b1;
                    if (bitn == 3'd7) begin
                        // a whole byte: byte_now
                        byten <= byten == 8'd163 ? 8'd0 : byten + 1'b1;
                        case (byten)
                        8'd0: id[15:8] <= byte_now;
                        8'd1: begin
                            id[7:0] <= byte_now;
                            discard <= id[11:8] == 4'hF;
                            pkt     <= {id[11:8], byte_now};
                            hi_byte <= 1'b0;
                            if (id[11:8] != 4'hF) begin
                                if ({id[11:8], byte_now} == 12'd0) begin
                                    // a new segment: whatever was open is lost
                                    if (in_seg && exp_pkt != 7'd0) begin
                                        seg_abort <= 1'b1;
                                        order_err <= 1'b1;
                                    end
                                    in_seg    <= 1'b1;
                                    seg_start <= 1'b1;
                                    exp_pkt   <= 7'd0;
                                end else if (!in_seg || {id[11:8], byte_now} != 12'(exp_pkt)) begin
                                    // out of order: the camera and we disagree, start over
                                    if (in_seg) seg_abort <= 1'b1;
                                    order_err <= 1'b1;
                                    in_seg    <= 1'b0;
                                    state     <= RESYNC;
                                    cs_n      <= 1'b1;
                                    sck       <= 1'b1;
                                    rs_cnt    <= RW'(RESYNC_CYCLES);
                                end
                            end
                        end
                        8'd2: crc_rx[15:8] <= byte_now;
                        8'd3: crc_rx[7:0]  <= byte_now;
                        8'd163: begin
                            // the packet is complete; crc_next includes its last bit
                            if (!discard && in_seg) begin
                                if (crc_next != crc_rx) begin
                                    crc_err   <= 1'b1;
                                    seg_abort <= 1'b1;
                                    in_seg    <= 1'b0;
                                    state     <= RESYNC;
                                    cs_n      <= 1'b1;
                                    sck       <= 1'b1;
                                    rs_cnt    <= RW'(RESYNC_CYCLES);
                                end else if (pkt == 12'(PKTS - 1)) begin
                                    seg_end <= 1'b1;
                                    end_now  = 1'b1;
                                    in_seg  <= 1'b0;
                                    exp_pkt <= 7'd0;
                                end else begin
                                    exp_pkt <= exp_pkt + 1'b1;
                                end
                            end
                            crc <= '0;
                        end
                        default: ;
                        endcase
                        if (byten == 8'd1 && id[11:8] != 4'hF && {id[11:8], byte_now} == 12'd20)
                            seg_num <= id[14:12];
                        // pixels: bytes 4..163, two per pixel
                        if (byten >= 8'd4 && !discard && in_seg) begin
                            hi_byte <= !hi_byte;
                            if (!hi_byte) pix_hi <= byte_now;
                            else begin
                                px_valid <= 1'b1;
                                px_val   <= {pix_hi, byte_now};
                                px_row   <= pkt[5:1];
                                // byte 5 is the first pixel's low byte; packets alternate halves
                                px_x     <= (pkt[0] ? 8'd80 : 8'd0) + 8'((byten - 8'd5) >> 1);
                            end
                        end
                    end
                end
                if (!en) begin
                    // turned off: a segment that was open is lost (unless it ended just now),
                    // and one whose packet 0 arrived just now never starts
                    state <= OFF; cs_n <= 1'b1; sck <= 1'b1;
                    seg_start <= 1'b0;
                    seg_abort <= in_seg && !end_now;
                    in_seg <= 1'b0;
                end
            end
            default: state <= OFF;
            endcase
        end
    end

    assign syncing = state == RESYNC;
endmodule
