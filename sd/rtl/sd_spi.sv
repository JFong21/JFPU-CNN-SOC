// microSD card controller, SPI mode (guide 44). One Wishbone slave (slot 9 in the small build,
// SD = 1) that runs a whole SD command for the CPU: the command frame with its CRC7, the wait for
// the response, a 512-byte data block in either direction with its CRC16, the card's data
// response and its busy time, each with a timeout. The CPU writes ARG and CMD, then waits for
// STATUS.DONE (polled, or the interrupt) and copies the block through the buffer window.
//
// Why SPI mode and not the 4-bit SD bus: SPI is one data line each way, every SD card must
// support it, and its framing is byte-aligned, which keeps the controller and the card model
// small enough to read. At 25 MHz a 512-byte block takes 164 us on the wire (~2.6 MB/s), far
// more than xv6 needs; the 4-bit bus would be ~4x faster for ~2x the logic.
// Why no DMA: the CPU's data cache is write-back and DMA isn't snooped (guide 37), so a DMA
// engine would need the driver to clean and invalidate cache lines it has no instruction for.
// Copying 128 words through the uncached window costs ~400 CPU cycles per block, against
// ~16,000 for the wire, so DMA would save under 3%.
//
// Registers (byte offsets; sd_pkg.sv):
//   0x000 ID       R   0x5344_5031 ("SDP1"): software probes for the controller with it
//   0x004 CTRL     RW  [0] PWR   the card's power (pin sd_pwr_n = !PWR). Off: every pin low
//                      [1] IE    interrupt while STATUS.DONE
//                      W   [2] ABORT  write 1: stop the command once the byte on the wire is out
//                          (CS high), DONE + E_ABORT; writing PWR = 0 stops it at once
//   0x008 CLKDIV   RW  [7:0] SCK = clk / (2 (CLKDIV + 1)); 0 counts as 1. Reset: 400 kHz or below,
//                      as the card needs until it is initialized; 1 = 25 MHz at 100 MHz
//   0x00C ARG      RW  the command's 32-bit argument
//   0x010 CMD      W   starts a command (ignored while BUSY): [5:0] index, [7:6] response
//                      (0 R1, 1 R1b, 2 R2, 3 R3/R7), [9:8] data (0 none, 1 read, 2 write),
//                      [10] INIT: no command, just 80 clocks with CS high (power-up)
//   0x014 STATUS   R   [0] BUSY [1] DONE (write 1 to clear) [2] ERR (any of 8-17)
//                      [8] E_RTO [9] E_DTO [10] E_DCRC [11] E_DTOK [12] E_WCRC [13] E_WERR
//                      [14] E_BTO [15] E_R1 [16] E_NOCARD [17] E_ABORT (sd_pkg.sv says what each
//                      means; they clear when the next command starts) [24] CD [25] PWR
//   0x018 RESP0    R   [7:0] R1, [15:8] R2's second byte
//   0x01C RESP1    R   R3/R7's 4 bytes after R1, the first one in [31:24]
//   0x020 DLEN     RW  [9:0] data block bytes (CSD/CID: 16); 0 = 512. Reset 512
//   0x024 TIMEOUT  RW  [23:0] start-token and busy timeout, in units of 1024 clocks. Reset ~0.5 s
//   0x028 TOKEN    R   the last start/error token or data response byte the card sent
//   0x02C CRC      R   the last read block: [31:16] CRC16 computed here, [15:0] the card's
//   0x800-0x9FF    RW  the block: byte k of the block is byte k of the window (little-endian
//                      words). Reads during BUSY return no particular word, writes are dropped
// Pins (Nexys A7): sd_sck, sd_cs_n = DAT3, sd_mosi = CMD, sd_miso = DAT0, sd_pwr_n = SD_RESET,
// sd_cd_n = SD_CD (low with a card in, pulled up on the board: unconfirmed on hardware).
//
// Timing: SPI mode 0. MOSI changes with SCK's falling edge; MISO, which the card also changes
// after a falling edge, is taken from an input flop sampled one clk before the next falling
// edge, i.e. as late in the bit as possible (at 25 MHz: 30 ns after the card's edge, which the
// spec bounds at 14 ns, and 10 ns before it may change again).
module sd_spi
    import sd_pkg::*;
#(
    parameter int CLK_HZ   = 100_000_000,
    parameter int NCR_MAX  = 16          // response wait in bytes (the spec's Ncr is 1-8; margin)
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        stb,
    input  logic        we,
    /* verilator lint_off UNUSEDSIGNAL */  // adr[31:12]: the bus decodes the slot
    input  logic [31:0] adr,
    /* verilator lint_on UNUSEDSIGNAL */
    input  logic [31:0] dat_w,
    input  logic [3:0]  sel,
    output logic        ack,
    output logic [31:0] dat_r,
    output logic        irq,
    output logic        sd_sck,
    output logic        sd_cs_n,
    output logic        sd_mosi,
    input  logic        sd_miso,
    output logic        sd_pwr_n,
    input  logic        sd_cd_n
);
    localparam int        DIV_SLOW_I   = (CLK_HZ + 799_999) / 800_000 - 1;    // <= 400 kHz
    localparam logic [7:0] DIV_SLOW    = 8'(DIV_SLOW_I > 255 ? 255 : DIV_SLOW_I);
    localparam logic [23:0] TO_RESET   = 24'(CLK_HZ / 2048);                  // 0.5 s

    // ---- registers --------------------------------------------------------------------------
    logic        pwr, ie;
    logic [7:0]  clkdiv;
    logic [31:0] arg, c_arg;         // ARG, and the running command's copy of it
    logic [5:0]  c_idx;
    logic [1:0]  c_rt, c_dt;
    logic        done;
    logic [N_ERR-1:0] err;
    logic [7:0]  r1, r2b, token;
    logic [31:0] resp1;
    logic [8:0]  dlen;               // 0 = 512
    logic [23:0] timeout;
    logic [15:0] crc_rx, crc_calc;
    (* ASYNC_REG = "TRUE" *) logic cd_q, cd_qq;   // the card-detect switch, synchronized

    logic        busy;
    /* verilator lint_off UNUSEDSIGNAL */  // off[1:0]: word registers only
    logic [11:0] off;
    /* verilator lint_on UNUSEDSIGNAL */
    logic        is_buf, wr, rd, cmd_wr, ctrl_wr, abort, abort_pend;
    assign off     = adr[11:0];
    assign is_buf  = off[11:9] == 3'b100;    // 0x800-0x9FF
    assign wr      = stb && we;
    assign rd      = stb && !we;
    assign cmd_wr  = wr && !is_buf && off[11:2] == R_CMD[11:2] && sel[0];
    assign ctrl_wr = wr && !is_buf && off[11:2] == R_CTRL[11:2] && sel[0];

    // ---- the block buffer: one port, the engine's while BUSY, the bus's otherwise -------------
    logic [31:0] buf_mem [128];
    logic [6:0]  e_addr, e_waddr, b_addr;
    logic [3:0]  e_we, b_we;
    logic [31:0] e_wdata, b_wdata, b_rdata;
    always_comb begin
        if (busy) begin
            b_addr  = e_we != 4'b0000 ? e_waddr : e_addr;
            b_we    = e_we;
            b_wdata = e_wdata;
        end else begin
            b_addr  = adr[8:2];
            b_we    = (wr && is_buf) ? sel : 4'b0000;
            b_wdata = dat_w;
        end
    end
    always_ff @(posedge clk) begin
        for (int i = 0; i < 4; i++)
            if (b_we[i]) buf_mem[b_addr][8*i +: 8] <= b_wdata[8*i +: 8];
        b_rdata <= buf_mem[b_addr];
    end

    // ---- byte transceiver: 8 SCK periods, MSB first, mode 0 -----------------------------------
    logic       xb_go, xb_busy, xb_done, sck_q, mosi_q, cs_q, miso_q;
    /* verilator lint_off UNUSEDSIGNAL */  // shift registers: bit 7 leaves on the wire, so it is never read back
    logic [7:0] xb_tx, tx_sh, rx_sh, xb_rx;
    /* verilator lint_on UNUSEDSIGNAL */
    logic [2:0] bitn;
    logic [7:0] dcnt, div_eff;
    assign div_eff = clkdiv == 8'd0 ? 8'd1 : clkdiv;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            xb_busy <= 1'b0;
            xb_done <= 1'b0;
            sck_q   <= 1'b0;
            mosi_q  <= 1'b1;
            tx_sh   <= 8'hFF;
            rx_sh   <= 8'hFF;
            xb_rx   <= 8'hFF;
            bitn    <= 3'd0;
            dcnt    <= 8'd0;
            miso_q  <= 1'b1;
        end else begin
            // One flop, on purpose: MISO is not asynchronous. The card changes it only after the
            // falling SCK edge this block drives, and rx_sh takes miso_q at the next falling edge,
            // at least 3 clks later (constraints/nexys_a7_sd.xdc spells out the budget), so it has
            // long settled when sampled. A second flop would add a clk and change nothing.
            miso_q  <= sd_miso;
            xb_done <= 1'b0;
            if (abort || !pwr) begin              // (an ABORT waits for !xb_busy)
                xb_busy <= 1'b0;
                sck_q   <= 1'b0;
                mosi_q  <= 1'b1;
            end else if (xb_go) begin
                xb_busy <= 1'b1;
                tx_sh   <= xb_tx;
                mosi_q  <= xb_tx[7];
                bitn    <= 3'd0;
                dcnt    <= div_eff;
                sck_q   <= 1'b0;
            end else if (xb_busy) begin
                if (dcnt != 8'd0) begin
                    dcnt <= dcnt - 8'd1;
                end else begin
                    dcnt  <= div_eff;
                    sck_q <= !sck_q;
                    if (sck_q) begin                       // the falling edge: the bit ends
                        rx_sh <= {rx_sh[6:0], miso_q};
                        if (bitn == 3'd7) begin
                            xb_busy <= 1'b0;
                            xb_done <= 1'b1;
                            xb_rx   <= {rx_sh[6:0], miso_q};
                        end else begin
                            bitn   <= bitn + 3'd1;
                            tx_sh  <= {tx_sh[6:0], 1'b1};
                            mosi_q <= tx_sh[6];
                        end
                    end
                end
            end
        end
    end

    // ---- the command sequencer ----------------------------------------------------------------
    typedef enum logic [4:0] {
        S_IDLE, S_INIT, S_PRE, S_CMD, S_RESP, S_REXTRA, S_RBUSY, S_TOKEN, S_RDATA, S_RCRC,
        S_WGAP, S_WTOK, S_WFETCH, S_WDATA, S_WCRC, S_WRSP, S_WBUSY, S_END
    } st_t;
    st_t         st;
    logic        issued, fetched;
    logic [9:0]  cnt;
    logic [2:0]  nx;                 // R2/R3 bytes still to come
    logic [6:0]  crc7;
    logic [15:0] crc16;
    /* verilator lint_off UNUSEDSIGNAL */  // racc[7:0]: the last byte goes straight to the buffer word
    logic [31:0] wword, racc;
    /* verilator lint_on UNUSEDSIGNAL */
    logic [9:0]  tick;               // timeout prescaler: 1024 clocks
    logic [23:0] tcnt;
    logic        tmo;
    logic [9:0]  dlast;
    assign busy  = st != S_IDLE;
    assign dlast = {1'b0, dlen - 9'd1};    // 0 (512) wraps to 511
    assign tmo   = tcnt >= timeout;
    assign e_addr = cnt[8:2];

    // the byte to send in each state
    always_comb begin
        unique case (st)
            S_CMD:   unique case (cnt[2:0])
                         3'd0:    xb_tx = {2'b01, c_idx};
                         3'd1:    xb_tx = c_arg[31:24];
                         3'd2:    xb_tx = c_arg[23:16];
                         3'd3:    xb_tx = c_arg[15:8];
                         3'd4:    xb_tx = c_arg[7:0];
                         default: xb_tx = {crc7, 1'b1};
                     endcase
            S_WTOK:  xb_tx = 8'hFE;
            S_WDATA: xb_tx = wword[8*cnt[1:0] +: 8];
            S_WCRC:  xb_tx = cnt[0] ? crc16[7:0] : crc16[15:8];
            default: xb_tx = 8'hFF;
        endcase
    end
    assign xb_go = busy && st != S_WFETCH && !issued && !xb_busy && !abort_pend;

    // ABORT lets the byte on the wire finish (no runt SCK pulse, CS rises between bytes): it
    // stops the command as soon as the transceiver is idle. Power off stops it at once (the
    // pins go low with the power anyway).
    assign abort   = busy && ((abort_pend && !xb_busy) || (ctrl_wr && !dat_w[0]) || !pwr);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pwr     <= 1'b0;
            ie      <= 1'b0;
            clkdiv  <= DIV_SLOW;
            arg     <= '0;
            c_arg   <= '0;
            c_idx   <= '0;
            c_rt    <= '0;
            c_dt    <= '0;
            done    <= 1'b0;
            err     <= '0;
            r1      <= 8'hFF;
            r2b     <= 8'hFF;
            resp1   <= '0;
            token   <= 8'hFF;
            dlen    <= 9'd0;
            timeout <= TO_RESET;
            crc_rx  <= '0;
            crc_calc <= '0;
            st      <= S_IDLE;
            issued  <= 1'b0;
            fetched <= 1'b0;
            cnt     <= '0;
            nx      <= '0;
            crc7    <= '0;
            crc16   <= '0;
            wword   <= '0;
            racc    <= '0;
            tick    <= '0;
            tcnt    <= '0;
            cs_q    <= 1'b1;
            e_we    <= '0;
            e_wdata <= '0;
            e_waddr <= '0;
            cd_q    <= 1'b0;
            cd_qq   <= 1'b0;
            abort_pend <= 1'b0;
        end else begin
            cd_q  <= !sd_cd_n;
            cd_qq <= cd_q;
            e_we  <= '0;

            // ---- bus writes
            if (wr && !is_buf) begin
                unique case (off[11:2])
                    R_CTRL[11:2]:    if (sel[0]) begin pwr <= dat_w[0]; ie <= dat_w[1]; end
                    R_CLKDIV[11:2]:  if (sel[0]) clkdiv <= dat_w[7:0];
                    R_ARG[11:2]:     for (int i = 0; i < 4; i++) if (sel[i]) arg[8*i +: 8] <= dat_w[8*i +: 8];
                    R_STATUS[11:2]:  if (sel[0] && dat_w[ST_DONE]) done <= 1'b0;
                    R_DLEN[11:2]:    if (sel[0] && sel[1] && !busy) dlen <= dat_w[8:0];
                    R_TIMEOUT[11:2]: for (int i = 0; i < 3; i++) if (sel[i]) timeout[8*i +: 8] <= dat_w[8*i +: 8];
                    default: ;
                endcase
            end

            // ---- timeout prescaler, only counting in the two waiting states
            if (st == S_TOKEN || st == S_RBUSY || st == S_WBUSY) begin
                tick <= tick + 10'd1;
                if (tick == 10'h3FF && !tmo) tcnt <= tcnt + 24'd1;
            end else begin
                tick <= '0;
                tcnt <= '0;
            end

            if (xb_go) begin
                issued <= 1'b1;
                if (st == S_CMD && cnt[2:0] != 3'd5) crc7  <= crc7_byte(crc7, xb_tx);
                if (st == S_WDATA)                   crc16 <= crc16_byte(crc16, xb_tx);
            end
            if (xb_done) issued <= 1'b0;

            if (busy && ctrl_wr && dat_w[2]) abort_pend <= 1'b1;
            else if (!busy)                  abort_pend <= 1'b0;
            if (abort) begin
                st     <= S_IDLE;
                cs_q   <= 1'b1;
                issued <= 1'b0;
                abort_pend <= 1'b0;
                done   <= 1'b1;
                err[E_ABORT - 8] <= 1'b1;
            end else if (cmd_wr && !busy) begin
                c_idx <= dat_w[5:0];
                c_arg <= arg;
                c_rt  <= dat_w[7:6];
                c_dt  <= dat_w[9:8];
                err   <= '0;
                done  <= 1'b0;
                cnt   <= '0;
                crc7  <= '0;
                r1    <= 8'hFF;
                r2b   <= 8'hFF;
                resp1 <= '0;
                if (!pwr || !cd_qq) begin
                    done <= 1'b1;
                    err[E_NOCARD - 8] <= 1'b1;
                end else if (dat_w[CMD_INIT_BIT]) begin
                    st   <= S_INIT;
                    cs_q <= 1'b1;
                end else begin
                    st   <= S_PRE;
                    cs_q <= 1'b0;
                end
            end else if (st == S_WFETCH) begin
                // the buffer word for bytes cnt..cnt+3: address this cycle, data the next
                fetched <= !fetched;
                if (fetched) begin
                    wword <= b_rdata;
                    st    <= S_WDATA;
                end
            end else if (xb_done) begin
                unique case (st)
                    S_INIT: begin
                        cnt <= cnt + 10'd1;
                        if (cnt == 10'd9) finish();
                    end
                    S_PRE: st <= S_CMD;
                    S_CMD: begin
                        cnt <= cnt + 10'd1;
                        if (cnt[2:0] == 3'd5) begin
                            st  <= S_RESP;
                            cnt <= '0;
                        end
                    end
                    S_RESP: begin
                        if (!xb_rx[7]) begin
                            r1  <= xb_rx;
                            cnt <= '0;
                            unique case (c_rt)
                                RT_R1B:  st <= S_RBUSY;
                                RT_R2:   begin st <= S_REXTRA; nx <= 3'd1; end
                                RT_R3:   begin st <= S_REXTRA; nx <= 3'd4; end
                                default: data_phase(xb_rx);
                            endcase
                        end else begin
                            cnt <= cnt + 10'd1;
                            if (cnt == 10'(NCR_MAX - 1)) begin
                                err[E_RTO - 8] <= 1'b1;
                                end_cmd();
                            end
                        end
                    end
                    S_REXTRA: begin
                        if (c_rt == RT_R2) r2b <= xb_rx;
                        else               resp1 <= {resp1[23:0], xb_rx};
                        nx <= nx - 3'd1;
                        if (nx == 3'd1) data_phase(r1);
                    end
                    S_RBUSY, S_WBUSY: begin
                        if (xb_rx == 8'hFF) begin
                            if (st == S_RBUSY) data_phase(r1);
                            else               end_cmd();
                        end else if (tmo) begin
                            err[E_BTO - 8] <= 1'b1;
                            end_cmd();
                        end
                    end
                    S_TOKEN: begin
                        if (xb_rx == 8'hFE) begin
                            st    <= S_RDATA;
                            cnt   <= '0;
                            crc16 <= '0;
                        end else if (xb_rx != 8'hFF) begin
                            token <= xb_rx;
                            err[E_DTOK - 8] <= 1'b1;
                            end_cmd();
                        end else if (tmo) begin
                            err[E_DTO - 8] <= 1'b1;
                            end_cmd();
                        end
                    end
                    S_RDATA: begin
                        crc16 <= crc16_byte(crc16, xb_rx);
                        racc  <= {xb_rx, racc[31:8]};
                        if (cnt[1:0] == 2'd3 || cnt == dlast) begin
                            // a whole word (or the block's last bytes): into the buffer
                            e_we    <= 4'b1111;
                            e_waddr <= cnt[8:2];
                            e_wdata <= {xb_rx, racc[31:8]} >> {~cnt[1:0], 3'b000};
                        end
                        if (cnt == dlast) begin
                            st  <= S_RCRC;
                            nx  <= 3'd2;
                        end else begin
                            cnt <= cnt + 10'd1;
                        end
                    end
                    S_RCRC: begin
                        crc_rx <= {crc_rx[7:0], xb_rx};
                        nx     <= nx - 3'd1;
                        if (nx == 3'd1) begin
                            crc_calc <= crc16;
                            if ({crc_rx[7:0], xb_rx} != crc16) err[E_DCRC - 8] <= 1'b1;
                            end_cmd();
                        end
                    end
                    S_WGAP: st <= S_WTOK;
                    S_WTOK: begin
                        st    <= S_WFETCH;
                        cnt   <= '0;
                        crc16 <= '0;
                    end
                    S_WDATA: begin
                        if (cnt == dlast) begin
                            st  <= S_WCRC;
                            cnt <= '0;
                        end else begin
                            cnt <= cnt + 10'd1;
                            if (cnt[1:0] == 2'd3) st <= S_WFETCH;
                        end
                    end
                    S_WCRC: begin
                        cnt <= cnt + 10'd1;
                        if (cnt[0]) begin
                            st  <= S_WRSP;
                            cnt <= '0;
                        end
                    end
                    S_WRSP: begin
                        // the data response: xxx0sss1. 010 accepted, 101 CRC error, 110 write error
                        if (xb_rx[4] == 1'b0 && xb_rx[0] == 1'b1) begin
                            token <= xb_rx;
                            if (xb_rx[3:1] == 3'b101)      err[E_WCRC - 8] <= 1'b1;
                            else if (xb_rx[3:1] != 3'b010) err[E_WERR - 8] <= 1'b1;
                            st <= S_WBUSY;             // the card may be busy either way
                        end else begin
                            cnt <= cnt + 10'd1;
                            if (cnt == 10'd7) begin
                                err[E_RTO - 8] <= 1'b1;
                                end_cmd();
                            end
                        end
                    end
                    S_END: finish();
                    default: ;
                endcase
            end
        end
    end

    // after the response: a data phase if the command has one and R1 says it may go ahead
    task automatic data_phase(input logic [7:0] r);
        if (c_dt == DT_NONE) begin
            end_cmd();
        end else if (r != 8'h00) begin
            err[E_R1 - 8] <= 1'b1;
            end_cmd();
        end else if (c_dt == DT_READ) begin
            st <= S_TOKEN;
        end else begin
            st <= S_WGAP;
        end
    endtask

    // CS high and 8 more clocks (the card needs them to finish), then done
    task automatic end_cmd();
        st   <= S_END;
        cs_q <= 1'b1;
    endtask

    task automatic finish();
        st   <= S_IDLE;
        done <= 1'b1;
    endtask

    // ---- bus reads: registered, acked the next cycle -----------------------------------------
    logic [31:0] reg_q;
    logic        rd_buf_q;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ack      <= 1'b0;
            reg_q    <= '0;
            rd_buf_q <= 1'b0;
        end else begin
            ack      <= stb;
            rd_buf_q <= rd && is_buf;
            reg_q    <= '0;
            if (rd && !is_buf) begin
                unique case (off[11:2])
                    R_ID[11:2]:      reg_q <= SD_ID;
                    R_CTRL[11:2]:    reg_q <= {30'd0, ie, pwr};
                    R_CLKDIV[11:2]:  reg_q <= {24'd0, clkdiv};
                    R_ARG[11:2]:     reg_q <= arg;
                    R_STATUS[11:2]:  reg_q <= {6'd0, pwr, cd_qq, 6'd0, err, 5'd0, |err, done, busy};
                    R_RESP0[11:2]:   reg_q <= {16'd0, r2b, r1};
                    R_RESP1[11:2]:   reg_q <= resp1;
                    R_DLEN[11:2]:    reg_q <= {22'd0, dlen == 9'd0 ? 10'd512 : {1'b0, dlen}};
                    R_TIMEOUT[11:2]: reg_q <= {8'd0, timeout};
                    R_TOKEN[11:2]:   reg_q <= {24'd0, token};
                    R_CRC[11:2]:     reg_q <= {crc_calc, crc_rx};
                    default:         reg_q <= '0;
                endcase
            end
        end
    end
    assign dat_r = rd_buf_q ? b_rdata : reg_q;
    assign irq   = ie && done;

    // ---- pins: all low while the card has no power (no current into its unpowered inputs) -----
    assign sd_pwr_n = !pwr;
    assign sd_sck   = pwr && sck_q;
    assign sd_mosi  = pwr && mosi_q;
    assign sd_cs_n  = pwr && cs_q;
endmodule
