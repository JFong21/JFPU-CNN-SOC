// A microSD card in SPI mode, for simulation (guide 44). Written from the SD Association's
// Physical Layer Simplified Specification (Part 1, version 9.10: chapter 7 "SPI Mode", 4.3
// card initialization, 5.1 OCR, 5.2 CID, 5.3.3 CSD 2.0, 4.5 CRCs), not from sd_spi.sv: it only
// sees the four SPI pins, the power switch and the clock it uses to tell time.
//
// What it does, following the spec:
//   power-up    nothing until the supply has been on POWERUP_US (spec: 1 ms) and the host has
//               given >= 74 clocks; a command before that is ignored (and counted as a violation)
//   CMD0        with CS low and a valid CRC (the card is still in SD mode, which checks it):
//               SPI mode, idle state, R1 = 0x01
//   CMD8        SEND_IF_COND (CRC always checked): R7 echoes the voltage (1 = 2.7-3.6 V) and pattern
//   CMD55+ACMD41 SD_SEND_OP_COND: R1 idle (0x01) until INIT_US after the first ACMD41, then 0x00;
//               a high-capacity card (SDHC = 1) stays idle forever if the host doesn't set HCS
//   CMD58       READ_OCR: R3, bit 31 = powered up, bit 30 = CCS (block addressing), 2.7-3.6 V
//   CMD59       CRC_ON_OFF: SPI mode starts with CRCs off (except CMD0, CMD8); arg bit 0 turns them on
//   CMD9/CMD10  CSD (version 2.0, or 1.0 for SDHC = 0) / CID as a 16-byte data block
//   CMD13       SEND_STATUS: R2
//   CMD16       SET_BLOCKLEN: high capacity ignores it; standard capacity accepts 512 only
//   CMD17       READ_SINGLE_BLOCK: R1, NAC bytes of 0xFF, start token 0xFE, 512 bytes, CRC16
//   CMD24       WRITE_BLOCK: R1, then the host's start token, block and CRC16; the data response
//               (0x05 accepted, 0x0B CRC error, 0x0D write error), then busy (MISO low) PROG_US
//   anything else: R1 illegal command; out-of-range address: R1 parameter error (no data);
//   misaligned standard-capacity address: R1 address error; a bad CRC (CRCs on): R1 CRC error.
//   R1's idle bit stays set until ACMD41 has finished initialization; in the idle state only
//   CMD0, 8, 55, 58, 59 and ACMD41 are legal.
// Timing: responses come NCR bytes after the command (spec 1-8; random in that range), a read's
// start token NAC bytes after R1. The card changes MISO after SCK falls and samples MOSI as it
// rises; it watches the pins with clk, so it answers one clk after each edge (the spec allows
// 14 ns at 25 MHz).
// The host is checked too, each break counted in `violations` with a message: SCK above 25 MHz,
// or above 400 kHz before initialization ends; MOSI changing while SCK is high; CS rising inside
// a command or data block; a command while the card is busy or before power-up.
//
// Storage: sd_img.c through DPI, backed by the image file +sd_image=<file> (or IMAGE): a raw
// card image that survives the simulation, every programmed block written through.
// Faults a test can ask for (variables, set hierarchically or with plusargs of the same name;
// each counts down as it is used):
//   inj_noresp    the next N commands get no response at all
//   inj_cmd_flip  the next N commands arrive with an argument bit flipped (line noise): R1 CRC
//                 error with CRCs on (or CMD0/CMD8), else the card acts on the wrong argument
//   inj_rd_crc    the next N read blocks go out with a wrong CRC16
//   inj_rd_err    the next N reads answer with data error token 0x04 (card ECC failed)
//   inj_rd_notok  the next N reads never send their start token
//   inj_wr_flip   the next N write blocks arrive with one bit flipped (line noise): a CRC error
//                 with CRCs on, a silently wrong block with them off
//   inj_wr_err    the next N writes are refused with a write error
//   inj_busy_us   the next write keeps the card busy this long instead of PROG_US
//   sd_cut=N      power cut: the card dies while programming its N-th block write (counted from
//                 power-on); that block is lost, everything before it is in the image. With
//                 cut_stop (default) the simulation ends there ($finish)
//   present = 0   no card in the slot (cd_n high, MISO floating high); plusarg +sd_nocard
// +sd_trace prints every command, +sd_wtrace every write the card accepts ("write N block B").
`ifndef SYNTHESIS
module sd_card #(
    parameter int  CLK_HZ     = 100_000_000,
    parameter int  BLOCKS     = 2048,        // capacity without an image (or a smaller one): 1 MB
    parameter bit  SDHC       = 1'b1,        // 1: high capacity, block addresses; 0: standard, byte addresses
    parameter int  POWERUP_US = 1000,
    parameter int  INIT_US    = 500,         // ACMD41 answers "idle" this long (real cards: up to 1 s)
    parameter int  PROG_US    = 100,         // write busy (real cards: up to 250 ms)
    parameter int  NAC        = 3,           // 0xFF bytes before a read's start token
    parameter      IMAGE      = "",
    parameter int  SEED       = 1
)(
    input  logic clk,                        // time base only
    input  logic pwr_n,                      // the power switch: 1 = off
    input  logic sck,
    input  logic cs_n,
    input  logic mosi,
    output logic miso,
    output logic cd_n                        // card detect: low with a card in the slot
);
    import "DPI-C" function int  sd_img_open(input string path, input int min_blocks);
    import "DPI-C" function int  sd_img_get(input int blk, input int off);
    import "DPI-C" function void sd_img_set(input int blk, input int off, input int val);
    import "DPI-C" function void sd_img_commit(input int blk);

    // ---- test controls and statistics ---------------------------------------------------------
    int  inj_noresp = 0, inj_cmd_flip = 0, inj_rd_crc = 0, inj_rd_err = 0, inj_rd_notok = 0;
    int  inj_wr_flip = 0, inj_wr_err = 0, inj_busy_us = 0;
    int  sd_cut = 0;
    bit  cut_stop = 1'b1;
    bit  present = 1'b1;
    bit  trace = 1'b0;
    bit  wtrace = 1'b0;                     // +sd_wtrace: one line per programmed write
    int  violations = 0;
    int  n_cmd = 0, n_rd = 0, n_wr = 0, n_wr_crc = 0, n_cmd_crc = 0, n_ignored = 0;
    bit  dead = 1'b0;                        // after a power cut
    int  nblocks;
    string img_path;

    localparam longint US = CLK_HZ / 1_000_000;

    function automatic logic [6:0] crc7(input logic [6:0] c_in, input logic [7:0] d);
        logic [6:0] c = c_in;
        for (int i = 7; i >= 0; i--) begin
            logic fb = c[6] ^ d[i];
            c = {c[5:0], 1'b0};
            if (fb) c ^= 7'h09;
        end
        return c;
    endfunction
    function automatic logic [15:0] crc16(input logic [15:0] c_in, input logic [7:0] d);
        logic [15:0] c = c_in;
        for (int i = 7; i >= 0; i--) begin
            logic fb = c[15] ^ d[i];
            c = {c[14:0], 1'b0};
            if (fb) c ^= 16'h1021;
        end
        return c;
    endfunction

    initial begin
        int v;
        if (!$value$plusargs("sd_image=%s", img_path)) img_path = IMAGE;
        nblocks = sd_img_open(img_path, BLOCKS);
        if ($value$plusargs("inj_noresp=%d", v))   inj_noresp = v;
        if ($value$plusargs("inj_cmd_flip=%d", v)) inj_cmd_flip = v;
        if ($value$plusargs("inj_rd_crc=%d", v))   inj_rd_crc = v;
        if ($value$plusargs("inj_rd_err=%d", v))   inj_rd_err = v;
        if ($value$plusargs("inj_rd_notok=%d", v)) inj_rd_notok = v;
        if ($value$plusargs("inj_wr_flip=%d", v))  inj_wr_flip = v;
        if ($value$plusargs("inj_wr_err=%d", v))   inj_wr_err = v;
        if ($value$plusargs("inj_busy_us=%d", v))  inj_busy_us = v;
        if ($value$plusargs("sd_cut=%d", v))       sd_cut = v;
        if ($test$plusargs("sd_trace"))            trace = 1'b1;
        if ($test$plusargs("sd_wtrace"))           wtrace = 1'b1;
        if ($test$plusargs("sd_nocard"))           present = 1'b0;
    end

    // ---- card state ----------------------------------------------------------------------------
    longint cyc = 0;
    logic   sck_q = 1'b0, cs_q = 1'b1, mosi_q = 1'b0;
    longint pwr_at = 0, last_rise = 0, busy_until = 0, init_at = 0;
    bit     powered = 1'b0, spi = 1'b0, idle = 1'b1, ready = 1'b0, init_started = 1'b0;
    bit     crc_on = 1'b0, app = 1'b0, ccs = 1'b0;
    int     clocks = 0;                      // after power-up, before the first command
    int     blklen = 512;
    logic [7:0] st_r2 = 8'h00;               // R2's error bits, cleared when read
    // receive
    typedef enum {RX_HUNT, RX_CMD, RX_WTOKEN, RX_WDATA} rx_t;
    rx_t        rx = RX_HUNT;
    logic [47:0] cmd_sh;
    int          nbits = 0;                  // bits of the command so far
    int          bpos = 0;                   // bit within the byte (byte-aligned to the command)
    logic [7:0]  rx_sh = 8'hFF;
    logic [7:0]  wbuf [514];
    int          wcnt = 0, wblk = 0;
    // transmit
    byte unsigned q[$];
    logic [7:0]  tx_sh = 8'hFF;
    bit          busy = 1'b0;                // programming
    int          prog_blk = 0;
    int          ncr_rng = SEED;

    function automatic void viol(input string s);
        violations++;
        $display("sd_card: VIOLATION %s (cycle %0d)", s, cyc);
        $fflush();
    endfunction

    function automatic void push(input logic [7:0] b);
        q.push_back(b);
    endfunction

    // NCR: 1-8 bytes of 0xFF before a response
    function automatic void push_ncr();
        ncr_rng = ncr_rng * 1103515245 + 12345;
        for (int i = 0; i <= ((ncr_rng >>> 16) & 7); i++) push(8'hFF);
    endfunction

    function automatic logic [7:0] r1();
        return {7'd0, idle};
    endfunction

    // a data block: start token, the bytes, CRC16 (a wrong one if a fault asks)
    function automatic void push_block(input logic [7:0] d [], input int n);
        logic [15:0] c = '0;
        for (int i = 0; i < NAC; i++) push(8'hFF);
        push(8'hFE);
        for (int i = 0; i < n; i++) begin
            push(d[i]);
            c = crc16(c, d[i]);
        end
        if (inj_rd_crc > 0) begin
            inj_rd_crc--;
            c ^= 16'h0100;
        end
        push(c[15:8]);
        push(c[7:0]);
    endfunction

    function automatic logic [127:0] reg_crc(input logic [127:0] r);
        logic [6:0] c = '0;
        for (int i = 15; i >= 1; i--) c = crc7(c, r[8*i +: 8]);
        r[7:0] = {c, 1'b1};
        return r;
    endfunction

    function automatic logic [127:0] csd();
        logic [127:0] r = '0;
        if (SDHC) begin
            r[127:126] = 2'b01;             // CSD version 2.0
            r[119:112] = 8'h0E;             // TAAC: 1 ms
            r[103:96]  = 8'h32;             // TRAN_SPEED: 25 MHz
            r[95:84]   = 12'h5B5;           // CCC
            r[83:80]   = 4'd9;              // READ_BL_LEN: 512
            r[69:48]   = 22'(nblocks / 1024 - 1);   // C_SIZE: (C_SIZE + 1) x 512 KB
            r[46]      = 1'b1;              // ERASE_BLK_EN
            r[45:39]   = 7'h7F;             // SECTOR_SIZE
            r[28:26]   = 3'd2;              // R2W_FACTOR
            r[25:22]   = 4'd9;              // WRITE_BL_LEN: 512
        end else begin
            r[127:126] = 2'b00;             // CSD version 1.0
            r[119:112] = 8'h26;
            r[111:104] = 8'h00;
            r[103:96]  = 8'h32;
            r[95:84]   = 12'h5B5;
            r[83:80]   = 4'd9;
            r[73:62]   = 12'(nblocks / 512 - 1);    // C_SIZE: (C_SIZE + 1) x 2^(7+2) blocks
            r[49:47]   = 3'd7;              // C_SIZE_MULT
            r[46]      = 1'b1;
            r[45:39]   = 7'h7F;
            r[28:26]   = 3'd2;
            r[25:22]   = 4'd9;
        end
        return reg_crc(r);
    endfunction

    function automatic logic [127:0] cid();
        logic [127:0] r = '0;
        r[127:120] = 8'h4A;                 // MID
        r[119:104] = "JF";                  // OID
        r[103:64]  = "SIMSD";               // PNM
        r[63:56]   = 8'h10;                 // PRV 1.0
        r[55:24]   = 32'h0000_2026;         // PSN
        r[19:8]    = {8'd26, 4'd12};        // MDT: 2026-12
        return reg_crc(r);
    endfunction

    function automatic void push_reg(input logic [127:0] r);
        logic [7:0] d [] = new[16];
        for (int i = 0; i < 16; i++) d[i] = r[8*(15-i) +: 8];
        push_block(d, 16);
    endfunction

    // a command has arrived (cmd_sh: start, transmission, index, argument, CRC7, end)
    function automatic void command(input logic [47:0] c_in);
        logic [47:0] c = c_in;
        logic [5:0]  idx;
        logic [31:0] a;
        logic [6:0]  cc  = '0;
        bit          acmd = app;
        bit          crc_ok;
        longint      blk;
        if (inj_cmd_flip > 0 && powered && clocks >= 74 && !busy) begin
            inj_cmd_flip--;
            c[8] = !c[8];
        end
        idx = c[45:40];
        a   = c[39:8];
        for (int i = 5; i >= 1; i--) cc = crc7(cc, c[8*i +: 8]);
        crc_ok = cc == c[7:1];
        app = 1'b0;
        n_cmd++;
        if (trace) $display("sd_card: %sCMD%0d arg %08x%s (cycle %0d)", acmd ? "A" : "", idx, a,
                            crc_ok ? "" : " bad CRC", cyc);
        if (!powered || clocks < 74) begin
            viol($sformatf("CMD%0d before power-up and 74 clocks (%0d clocks)", idx, clocks));
            n_ignored++;
            return;
        end
        if (busy) begin
            viol($sformatf("CMD%0d while the card is busy programming", idx));
            n_ignored++;
            return;
        end
        if (inj_noresp > 0) begin
            inj_noresp--;
            n_ignored++;
            return;
        end
        if (!spi) begin
            // still in SD mode: only CMD0 with a good CRC and CS low gets it to SPI mode
            if (idx == 6'd0 && crc_ok) begin
                spi = 1'b1;
                idle = 1'b1;
                push_ncr();
                push(8'h01);
            end else begin
                n_ignored++;
            end
            return;
        end
        // CRCs: CMD0 and CMD8 always, everything with CRCs on
        if (!crc_ok && (crc_on || idx == 6'd0 || idx == 6'd8)) begin
            n_cmd_crc++;
            push_ncr();
            push(r1() | 8'h08);
            return;
        end
        push_ncr();
        if (idle && !(idx inside {6'd0, 6'd8, 6'd55, 6'd58, 6'd59}) && !(acmd && idx == 6'd41)) begin
            push(r1() | 8'h04);
            return;
        end
        if (acmd && idx == 6'd41) begin
            if (!init_started) begin
                init_started = 1'b1;
                init_at = cyc;
            end
            if ((a[30] || !SDHC) && cyc - init_at >= INIT_US * US) begin
                idle  = 1'b0;
                ready = 1'b1;
                ccs   = SDHC;
            end
            push(r1());
            return;
        end
        if (acmd) begin
            push(r1() | 8'h04);          // no other application command here
            return;
        end
        case (idx)
            6'd0: begin
                idle = 1'b1;
                ready = 1'b0;
                init_started = 1'b0;
                crc_on = 1'b0;
                push(8'h01);
            end
            6'd8: begin
                push(r1());
                push(8'h00);
                push(8'h00);
                push({4'h0, a[11:8] == 4'h1 ? 4'h1 : 4'h0});
                push(a[7:0]);
            end
            6'd55: begin
                app = 1'b1;
                push(r1());
            end
            6'd58: begin
                push(r1());
                push({ready, ready && ccs, 6'd0});
                push(8'hFF);                 // 2.8-3.6 V
                push(8'h80);                 // 2.7-2.8 V
                push(8'h00);
            end
            6'd59: begin
                crc_on = a[0];
                push(r1());
            end
            6'd9: begin
                push(r1());
                push_reg(csd());
            end
            6'd10: begin
                push(r1());
                push_reg(cid());
            end
            6'd13: begin
                push(r1());
                push(st_r2);
                st_r2 = 8'h00;
            end
            6'd16: begin
                if (SDHC || a == 32'd512) push(r1());
                else                      push(r1() | 8'h40);
            end
            6'd17, 6'd24: begin
                if (!SDHC && a[8:0] != 9'd0) begin
                    push(r1() | 8'h20);      // address error: not on a block boundary
                    return;
                end
                blk = SDHC ? longint'(a) : longint'(a >> 9);
                if (blk >= nblocks) begin
                    push(r1() | 8'h40);      // parameter error: past the end of the card
                    st_r2 |= 8'h80;
                    return;
                end
                push(r1());
                if (idx == 6'd24) begin
                    rx   = RX_WTOKEN;
                    wblk = int'(blk);
                    return;
                end
                n_rd++;
                if (inj_rd_notok > 0) begin
                    inj_rd_notok--;
                    return;
                end
                if (inj_rd_err > 0) begin
                    inj_rd_err--;
                    for (int i = 0; i < NAC; i++) push(8'hFF);
                    push(8'h04);             // data error token: card ECC failed
                    st_r2 |= 8'h10;
                    return;
                end
                begin
                    logic [7:0] d [] = new[512];
                    for (int i = 0; i < 512; i++) d[i] = 8'(sd_img_get(int'(blk), i));
                    push_block(d, 512);
                end
            end
            default: push(r1() | 8'h04);     // illegal command
        endcase
    endfunction

    // the write block's 512 bytes and CRC16 are in
    function automatic void write_block();
        logic [15:0] c = '0;
        int          us = PROG_US;
        if (inj_wr_flip > 0) begin
            inj_wr_flip--;
            wbuf[37][3] = !wbuf[37][3];
        end
        for (int i = 0; i < 512; i++) c = crc16(c, wbuf[i]);
        if (crc_on && c != {wbuf[512], wbuf[513]}) begin
            n_wr_crc++;
            push(8'h0B);                     // data response: CRC error
            return;
        end
        if (inj_wr_err > 0) begin
            inj_wr_err--;
            push(8'h0D);                     // data response: write error
            st_r2 |= 8'h04;
            return;
        end
        push(8'h05);                         // accepted
        n_wr++;
        if (inj_busy_us > 0) begin
            us = inj_busy_us;
            inj_busy_us = 0;
        end
        busy       = 1'b1;
        prog_blk   = wblk;
        busy_until = cyc + longint'(us) * US;
        if (wtrace) begin
            $display("sd_card: write %0d block %0d", n_wr, wblk);
            $fflush();
        end
        if (sd_cut != 0 && n_wr == sd_cut) begin
            $display("sd_card: POWER CUT while programming write %0d (block %0d), cycle %0d", n_wr, wblk, cyc);
            $fflush();
            dead = 1'b1;
            if (cut_stop) $finish;
        end
    endfunction

    // ---- one process, oversampling the pins with clk -----------------------------------------
    always @(posedge clk) begin
        logic rise, fall;
        cyc <= cyc + 1;
        sck_q  <= sck;
        cs_q   <= cs_n;
        mosi_q <= mosi;
        rise = sck && !sck_q;
        fall = !sck && sck_q;

        if (pwr_n || dead) begin
            // no power: everything forgotten
            powered = 1'b0;
            spi = 1'b0; idle = 1'b1; ready = 1'b0; init_started = 1'b0; crc_on = 1'b0; app = 1'b0;
            ccs = 1'b0; clocks = 0; rx = RX_HUNT; nbits = 0; q.delete(); busy = 1'b0;
            tx_sh = 8'hFF; pwr_at = cyc;
            miso <= 1'b1;
        end else begin
            if (!powered && cyc - pwr_at >= POWERUP_US * US) powered = 1'b1;

            // programming ends: the block lands
            if (busy && cyc >= busy_until) begin
                for (int i = 0; i < 512; i++) sd_img_set(prog_blk, i, int'(wbuf[i]));
                sd_img_commit(prog_blk);
                busy = 1'b0;
            end

            // host checks
            if (rise) begin
                if (powered && last_rise != 0 && cyc - last_rise < longint'(CLK_HZ / 25_000_000))
                    viol($sformatf("SCK period %0d clocks: above 25 MHz", cyc - last_rise));
                else if (powered && spi && !ready && last_rise != 0 && cyc - last_rise < longint'(CLK_HZ / 400_000))
                    viol($sformatf("SCK period %0d clocks: above 400 kHz before initialization", cyc - last_rise));
                last_rise = cyc;
            end
            if (sck && sck_q && mosi != mosi_q && !cs_n)
                viol("MOSI changed while SCK was high");
            if (cs_n && !cs_q && (rx == RX_CMD || rx == RX_WDATA)) begin
                viol("CS went high inside a command or data block");
                rx = RX_HUNT;
            end
            if (cs_n && !cs_q && rx == RX_WTOKEN) rx = RX_HUNT;
            if (cs_n && !cs_q) q.delete();           // deselected: whatever it had to say is dropped

            if (rise && powered && cs_n && rx == RX_HUNT && !spi) clocks++;
            if (rise && powered && !cs_n) begin
                rx_sh = {rx_sh[6:0], mosi};
                bpos = (bpos + 1) % 8;
                case (rx)
                    RX_HUNT: if (!mosi) begin              // a start bit
                        cmd_sh = {47'd0, 1'b0};
                        nbits = 1;
                        bpos = 1;
                        rx = RX_CMD;
                    end
                    RX_CMD: begin
                        cmd_sh = {cmd_sh[46:0], mosi};
                        nbits++;
                        if (nbits == 2 && !mosi) begin rx = RX_HUNT; end   // transmission bit must be 1
                        if (nbits == 48) begin
                            rx = RX_HUNT;
                            command(cmd_sh);
                        end
                    end
                    RX_WTOKEN: if (bpos == 0) begin
                        if (rx_sh == 8'hFE) begin
                            rx = RX_WDATA;
                            wcnt = 0;
                        end
                    end
                    RX_WDATA: if (bpos == 0) begin
                        wbuf[wcnt] = rx_sh;
                        wcnt++;
                        if (wcnt == 514) begin
                            rx = RX_HUNT;
                            write_block();
                        end
                    end
                endcase
            end
            if (fall && powered && !cs_n) begin
                if (bpos == 0) begin
                    // a byte boundary: the next byte, or busy (0x00), or nothing to say (0xFF)
                    if (q.size() > 0) tx_sh = q.pop_front();
                    else              tx_sh = busy ? 8'h00 : 8'hFF;
                end else begin
                    tx_sh = {tx_sh[6:0], 1'b1};
                end
            end
            // a released card lets MISO float (the board pulls it up)
            miso <= (cs_n || !powered) ? 1'b1 : tx_sh[7];
        end
        cd_n <= !present;
    end
endmodule
`endif
