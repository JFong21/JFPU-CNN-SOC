// Formal harness for sd_spi (the microSD controller, guide 44): what goes down the wire is what
// the SD spec's SPI mode asks for, bit by bit, whatever the CPU and the card do.
//
// The solver drives the bus and the card's MISO and card-detect pins freely, from reset. The
// checks watch the pins (SCK, CS, MOSI, MISO) and decode them independently of the RTL: a bit
// counter of their own, and their own bit-serial CRC7 and CRC16 (the spec's definitions, one bit
// at a time) against the RTL's byte-wide ones.
//
// Proved (prove task, k-induction: any number of cycles):
//   p_ack        ack exactly the cycle after stb
//   p_irq        irq = IE && DONE, from flops
//   p_done       DONE is never set while BUSY
//   p_off        card power off: SCK, MOSI, CS all low (nothing powers the card through its
//                pins) and no command running
//   p_mode0      MOSI never changes while SCK is high (nor as it rises): SPI mode 0
//   p_phase      no SCK high or low lasts less than 2 clocks (<= 25 MHz at 100 MHz)
//   p_cs         CS changes only with SCK low and no byte under way (unless ABORT)
//   p_byte_tx    every byte is exactly 8 SCK pulses, its bits on MOSI MSB first at the rises
//   p_byte_rx    the byte the controller takes is MISO, MSB first, one clock before each fall
//   p_cmd        a command is 0x40|index, the argument the CPU wrote (big-endian), then CRC7
//                over those 40 bits with the end bit: the CPU's ARG may change meanwhile
//   p_wcrc       a written block's two CRC bytes are the CRC16 of the bytes sent before them
//   p_wlen       ... and exactly DLEN bytes were sent
//   p_rcrc       a read block is flagged E_DCRC exactly when its CRC16 differs from the bytes
//                received
//   p_bounds     every byte counter stays in its range (NCR response bytes, 8 data-response
//                bytes, 10 INIT bytes, DLEN data bytes, 6 command bytes...), so the only
//                open-ended waits are the two that TIMEOUT ends
// cover: the first SCK edge of a command, a whole command byte on the wire (the CRC byte and
//        an R1 lie ~200-260 clocks deep at 32 clocks a byte: the block tests reach those)
module sd_spi_formal (
    input logic        clk,
    input logic        rst_n,
    input logic        stb,
    input logic        we,
    input logic [31:0] adr,
    input logic [31:0] dat_w,
    input logic [3:0]  sel,
    input logic        miso,
    input logic        cd_n
);
    logic init = 1'b1;
    always @(posedge clk) init <= 1'b0;
    always @(*) if (init) assume(!rst_n);

    logic        ack, irq, sck, cs_n, mosi, pwr_n;
    logic [31:0] dat_r;
    sd_spi #(.CLK_HZ (100_000_000)) dut (
        .clk, .rst_n, .stb, .we, .adr, .dat_w, .sel, .ack, .dat_r, .irq,
        .sd_sck (sck), .sd_cs_n (cs_n), .sd_mosi (mosi), .sd_miso (miso),
        .sd_pwr_n (pwr_n), .sd_cd_n (cd_n)
    );

    // sequencer states (sd_spi st_t, by number: slang can't name them from here)
    localparam int S_IDLE = 0, S_INIT = 1, S_PRE = 2, S_CMD = 3, S_RESP = 4, S_REXTRA = 5,
                   S_RBUSY = 6, S_TOKEN = 7, S_RDATA = 8, S_RCRC = 9, S_WGAP = 10, S_WTOK = 11,
                   S_WFETCH = 12, S_WDATA = 13, S_WCRC = 14, S_WRSP = 15, S_WBUSY = 16, S_END = 17;

    function automatic logic [6:0] crc7_ser(input logic [39:0] m, input int nbits);
        logic [6:0] c = '0;
        logic       fb;
        for (int i = 39; i >= 0; i--)
            if (39 - i < nbits) begin
                fb = c[6] ^ m[i];
                c  = {c[5:0], 1'b0} ^ (fb ? 7'h09 : 7'h00);
            end
        return c;
    endfunction
    function automatic logic [15:0] crc16_ser(input logic [15:0] c_in, input logic [7:0] d);
        logic [15:0] c = c_in;
        logic        fb;
        for (int i = 7; i >= 0; i--) begin
            fb = c[15] ^ d[i];
            c  = {c[14:0], 1'b0} ^ (fb ? 16'h1021 : 16'h0000);
        end
        return c;
    endfunction

    // ---- one clock of history -------------------------------------------------------------
    logic stb_q, rst_q, sck_q1, sck_q2, mosi_q1, cs_q1, miso_q1, miso_q2, pwr_q1, abort_q1;
    always @(posedge clk) begin
        stb_q    <= stb && rst_n;
        rst_q    <= rst_n;
        sck_q1   <= sck;
        sck_q2   <= sck_q1;
        mosi_q1  <= mosi;
        cs_q1    <= cs_n;
        miso_q1  <= miso;
        miso_q2  <= miso_q1;
        pwr_q1   <= dut.pwr;
        abort_q1 <= dut.abort;
    end
    logic live;          // reset over, two cycles of history
    assign live = rst_n && rst_q && !init;

    // ---- the byte on the wire, decoded from the pins ----------------------------------------
    logic [7:0] mbyte, mrx;
    logic [3:0] r;       // rises seen in this byte
    logic       mon;     // a byte started and wasn't aborted
    logic       rise, fall;
    assign rise = sck && !sck_q1;
    assign fall = !sck && sck_q1;
    // what r and mrx are once this cycle's edge is counted (they update a clock after the pins)
    logic [3:0] r_now;
    logic [7:0] mrx_now;
    assign r_now   = r + {3'd0, rise};
    assign mrx_now = fall ? {mrx[6:0], miso_q2} : mrx;
    always @(posedge clk) begin
        if (!rst_n || dut.abort || !dut.pwr) begin
            mon <= 1'b0;
            r   <= '0;
        end else if (dut.xb_go) begin
            mon   <= 1'b1;
            mbyte <= dut.xb_tx;
            r     <= '0;
        end else begin
            if (rise) r <= r + 4'd1;
            if (fall) mrx <= {mrx[6:0], miso_q2};
        end
    end

    // ---- the command the CPU asked for ------------------------------------------------------
    logic [5:0]  h_idx;
    logic [31:0] h_arg;
    always @(posedge clk)
        if (rst_n && dut.cmd_wr && !dut.busy && !dut.abort) begin
            h_idx <= dat_w[5:0];
            h_arg <= dut.arg;
        end
    logic [39:0] h_msg;
    assign h_msg = {2'b01, h_idx, h_arg};
    function automatic logic [7:0] cmd_byte(input logic [2:0] k);
        case (k)
            3'd0:    return h_msg[39:32];
            3'd1:    return h_msg[31:24];
            3'd2:    return h_msg[23:16];
            3'd3:    return h_msg[15:8];
            3'd4:    return h_msg[7:0];
            default: return {crc7_ser(h_msg, 40), 1'b1};
        endcase
    endfunction

    // ---- data blocks: CRC16 one bit at a time, byte count ----------------------------------
    logic [15:0] h_wcrc, h_rcrc;
    logic [9:0]  h_wn;
    always @(posedge clk) begin
        if (dut.xb_done && dut.st == S_WTOK) begin
            h_wcrc <= '0;
            h_wn   <= '0;
        end else if (dut.xb_go && dut.st == S_WDATA) begin
            h_wcrc <= crc16_ser(h_wcrc, dut.xb_tx);
            h_wn   <= h_wn + 10'd1;
        end
        if (dut.xb_done && dut.st == S_TOKEN && dut.xb_rx == 8'hFE)
            h_rcrc <= '0;
        else if (dut.xb_done && dut.st == S_RDATA)
            h_rcrc <= crc16_ser(h_rcrc, dut.xb_rx);
    end
    logic was_rcrc_end;
    always @(posedge clk) was_rcrc_end <= rst_n && !dut.abort && dut.pwr && dut.st == S_RCRC && dut.xb_done && dut.nx == 3'd1;

    logic [2:0] cmd_n;
    assign cmd_n = (dut.issued && dut.cnt[2:0] < 3'd5) ? dut.cnt[2:0] + 3'd1 : dut.cnt[2:0];

    always @(*) begin
        if (live) begin
            p_ack:   assert(ack == stb_q);
            p_irq:   assert(irq == (dut.ie && dut.done));
            p_done:  assert(!(dut.done && dut.busy));
            if (!dut.pwr) begin
                p_off: assert(!sck && !mosi && !cs_n && pwr_n && !dut.busy);
            end
            if (dut.pwr && pwr_q1 && sck) p_mode0: assert(mosi == mosi_q1);
            if (dut.pwr && pwr_q1) p_phase: assert(!(sck != sck_q1 && sck_q1 != sck_q2));
            if (dut.pwr && pwr_q1 && cs_n != cs_q1 && !abort_q1) p_cs: assert(!sck && !dut.xb_busy);

            // bits: MSB first at each rise, 8 of them; MISO taken a clock before each fall
            if (mon && rise) p_byte_tx: assert(r < 4'd8 && mosi == mbyte[3'd7 - r[2:0]]);
            if (mon && dut.xb_done) begin
                p_byte_n:  assert(r == 4'd8);
                p_byte_rx: assert(dut.xb_rx == mrx_now);
            end

            if (dut.xb_go && dut.st == S_CMD) p_cmd: assert(dut.xb_tx == cmd_byte(dut.cnt[2:0]));
            if (dut.xb_go && dut.st == S_WCRC)
                p_wcrc: assert(dut.xb_tx == (dut.cnt[0] ? h_wcrc[7:0] : h_wcrc[15:8]));
            if (dut.st == S_WCRC) p_wlen: assert(h_wn == dut.dlast + 10'd1);
            if (dut.busy && dut.st != S_END) h_dcrc0: assert(!dut.err[2]);
            if (was_rcrc_end) begin
                p_rcrc: assert(dut.err[2] == (dut.crc_rx != h_rcrc));
                h_rce:  assert(dut.st == S_END && dut.crc_calc == h_rcrc);
            end

            p_bounds: assert(
                (dut.st != S_RESP   || dut.cnt < 10'd16) &&
                (dut.st != S_WRSP   || dut.cnt < 10'd8) &&
                (dut.st != S_INIT   || dut.cnt < 10'd10) &&
                (dut.st != S_CMD    || dut.cnt < 10'd6) &&
                (dut.st != S_WCRC   || dut.cnt < 10'd2) &&
                (!(dut.st inside {S_RDATA, S_WDATA, S_WFETCH}) || dut.cnt <= dut.dlast) &&
                (dut.st != S_REXTRA || (dut.nx >= 3'd1 && dut.nx <= 3'd4)) &&
                (dut.st != S_RCRC   || (dut.nx >= 3'd1 && dut.nx <= 3'd2)) &&
                dut.st <= S_END);

            // ---- helpers: how the RTL's state lines up with the decoded wire ----------------
            h_miso: assert(dut.miso_q == miso_q1);
            h_sck:  assert(!dut.pwr || sck == dut.sck_q);
            if (!dut.xb_busy) h_low: assert(!dut.sck_q);
            // an SCK edge reloads the divider (at least 1), so the next one is 2+ clocks away
            if (dut.pwr && pwr_q1 && sck != sck_q1 && dut.xb_busy) h_ph: assert(dut.dcnt != 8'd0);
            h_iss:  assert(!dut.issued || dut.busy);
            if (dut.xb_busy) begin
                h_iss2: assert(dut.issued);
                h_mon: assert(mon);
                h_r:   assert(r_now == {1'b0, dut.bitn} + {3'd0, dut.sck_q});
                h_tx:  assert(dut.tx_sh == ((mbyte << dut.bitn) | ~(8'hFF << dut.bitn)));
                h_mo:  assert(dut.mosi_q == mbyte[3'd7 - dut.bitn]);
                h_rx:  assert(((dut.rx_sh ^ mrx_now) & ~(8'hFF << dut.bitn)) == 8'h00);
            end
            if (dut.issued && !dut.xb_busy) h_done: assert(dut.xb_done);
            if (dut.xb_done) h_done2: assert(mon && !dut.xb_busy && dut.issued && r == 4'd8);
            if (dut.st == S_WFETCH) h_wf: assert(!dut.issued);
            if (dut.busy) begin
                h_cidx: assert(dut.c_idx == h_idx && dut.c_arg == h_arg);
            end
            if (dut.st == S_PRE) h_pre: assert(dut.crc7 == 7'd0 && dut.cnt == 10'd0);
            if (dut.st == S_CMD) h_crc7: assert(dut.crc7 == crc7_ser(h_msg, 8 * cmd_n));
            if (dut.st inside {S_WFETCH, S_WDATA, S_WCRC}) h_wc: assert(dut.crc16 == h_wcrc);
            if (dut.st == S_WFETCH) h_wn1: assert(h_wn == dut.cnt);
            if (dut.st == S_WDATA)  h_wn2: assert(h_wn == dut.cnt + {9'd0, dut.issued});
            if (dut.st inside {S_RDATA, S_RCRC}) h_rc: assert(dut.crc16 == h_rcrc);
            if (dut.st != S_IDLE && dut.st != S_INIT && dut.st != S_END) h_cs: assert(!dut.cs_q);
        end
    end

    always @(*) c_edge: cover(live && dut.st == S_CMD && !cs_n && sck);
    always @(*) c_byte: cover(live && dut.st == S_CMD && dut.xb_done);
endmodule
