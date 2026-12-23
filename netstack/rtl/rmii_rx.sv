// RMII receive MAC, 100 Mbit/s: two bits (a "dibit") per 50 MHz clock, LSB first.
//
// What arrives on the pins for one frame (docs/learn/02-ethernet.md):
//   CRS_DV high, RXD = 00 for a few clocks while the PHY locks (optional), then
//   7 bytes of preamble 0x55 = dibits 01 01 01 01, then the SFD 0xD5 = dibits 01 01 01 11,
//   then the frame, then CRS_DV low.
// The frame (destination MAC .. FCS) comes out one byte per 4 clocks on bv/bd, with bn the
// byte's offset. eof follows the last byte, with fcs_ok if the CRC came out right.
//
// The LAN8720 multiplexes carrier sense and data valid on CRS_DV: when the carrier ends
// before its FIFO is empty, CRS_DV toggles every clock (low on the first dibit of each
// nibble, high on the second) until the last dibit is out. The dibit under a single low is
// still data; two lows in a row end the frame.
module rmii_rx #(
    parameter int MIN_FRAME = 64,        // shorter is a "runt": counted bad (formal uses fewer)
    parameter int MAX_FRAME = 1522       // longer is a "giant": counted bad
)(
    input  logic        clk,             // 50 MHz, the PHY's REF_CLK
    input  logic        rst_n,
    input  logic        crs_dv,
    input  logic [1:0]  rxd,
    output logic        sof,             // pulse: SFD seen, the frame's bytes follow
    output logic        sfd,             // high the clock the SFD's last dibit is in rxd_i: a
                                         // timestamp taken at the next edge reads the time of
                                         // the edge the PHY launched the frame's first dibit at
    output logic        bv,              // pulse: bd is byte bn of the frame
    output logic [7:0]  bd,
    output logic [10:0] bn,
    output logic        eof,             // pulse, after the last bv
    output logic        fcs_ok,          // with eof: FCS right, MIN_FRAME <= len <= MAX_FRAME
    output logic [10:0] len              // with eof: bytes, FCS included (saturates at 2047)
);
    import net_pkg::*;

    // the input flops go in the IOBs: the only timing the PHY's pins care about
    (* IOB = "TRUE" *) logic       dv_i;
    (* IOB = "TRUE" *) logic [1:0] rxd_i;
    always_ff @(posedge clk) begin
        dv_i  <= crs_dv;
        rxd_i <= rxd;
    end

    typedef enum logic [1:0] {IDLE, PRE, DATA} st_t;
    st_t         st;
    logic        dv_q;                   // dv_i a clock ago
    logic        pre_q;                  // the last dibit was preamble (01)
    logic [1:0]  dib;                    // dibits of the current byte so far
    logic [5:0]  sh;                     // the byte's first three dibits
    logic [10:0] n;                      // bytes so far
    logic [31:0] crc;
    logic [7:0]  byte_w;
    assign byte_w = {rxd_i, sh};         // the dibit arriving now is the byte's top two bits
    // The PHY launches the SFD's last dibit at edge a-1 and the first frame dibit at edge a;
    // the IOB flop holds the SFD dibit during [a, a+1). Sampling ptp_clock at edge a+1 gives
    // its value during [a, a+1): the time of edge a, the first dibit's launch on RMII.
    assign sfd    = st == PRE && dv_i && rxd_i == 2'b11 && pre_q;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= IDLE; dv_q <= 1'b0; pre_q <= 1'b0; dib <= '0; sh <= '0; n <= '0;
            crc <= CRC_INIT; sof <= 1'b0; bv <= 1'b0; bd <= '0; bn <= '0;
            eof <= 1'b0; fcs_ok <= 1'b0; len <= '0;
        end else begin
            dv_q <= dv_i;
            sof  <= 1'b0;
            bv   <= 1'b0;
            eof  <= 1'b0;
            case (st)
                IDLE: begin
                    pre_q <= 1'b0;
                    if (dv_i) st <= PRE;
                end
                PRE: begin
                    pre_q <= rxd_i == 2'b01;
                    if (!dv_i) begin
                        st <= IDLE;
                    end else if (rxd_i == 2'b11 && pre_q) begin   // 01 then 11: the SFD's end
                        st  <= DATA;
                        sof <= 1'b1;
                        dib <= '0;
                        n   <= '0;
                        crc <= CRC_INIT;
                    end
                end
                DATA: begin
                    if (!dv_i && !dv_q) begin
                        st     <= IDLE;
                        eof    <= 1'b1;
                        len    <= n;
                        fcs_ok <= crc == CRC_RESIDUE && n >= 11'(MIN_FRAME) && n <= 11'(MAX_FRAME);
                    end else begin
                        dib <= dib + 2'd1;
                        sh  <= byte_w[7:2];
                        if (dib == 2'd3) begin
                            bv  <= 1'b1;
                            bd  <= byte_w;
                            bn  <= n;
                            if (n != 11'h7FF) n <= n + 11'd1;
                            crc <= crc32_byte(crc, byte_w);
                        end
                    end
                end
                default: st <= IDLE;
            endcase
        end
    end
endmodule
