// Simulation model of the Xilinx MIG (7 series, DDR2, native interface, 4:1 PHY, BL8) as the
// fabric sees it, together with the DDR2 chip behind it. Not synthesizable; the board build
// uses the real MIG (scripts/mig/). Verilator can't simulate the MIG's own RTL (encrypted
// PHY, IDELAY/ISERDES primitives), so the user interface is modelled one level up instead,
// with the timing that shapes throughput:
//   - one 128-bit BL8 burst per ui_clk at most (the data bus), in order (ORDERING = STRICT)
//   - reads come back RD_LAT ui_clk cycles after they are scheduled (controller + PHY + CL5)
//   - 8 banks, one open row each (BANK_ROW_COLUMN mapping): a new row costs ROW_MISS cycles
//     (tRP + tRCD = 27.5 ns), a read after a write WTR cycles, a write after a read RTW
//   - an auto refresh every REF_INTERVAL cycles (tREFI 7.8 us) blocks the bus REF_CYCLES
//     (tRFC 127.5 ns + precharge) and closes every row
//   - a QDEPTH-entry command queue and a QDEPTH-entry write data FIFO: app_rdy and
//     app_wdf_rdy drop when they are full, before calibration ends, and, with STALL_PCT > 0,
//     at random (dv uses that to shake the handshakes)
// It checks the parts of UG586's protocol the bridge relies on: a command or write data
// presented without its ready doesn't change until taken (ddr_bridge checks it isn't withdrawn), BL8 addresses are 8-aligned,
// app_wdf_end goes with every write beat, nothing is sent before calibration.
// Wrapped in `ifndef SYNTHESIS so the synthesis file list (rtl/soc.f) may include it.
`ifndef SYNTHESIS
module mig_ui_model #(
    parameter        INIT         = "",      // $readmemh image, one 128-bit word per line, from word 0
    parameter        INIT2        = "",      // a second image (the CPU's program, guide 37) ...
    parameter int    INIT2_WORD   = 0,       // ... from this word on
    parameter bit    PATTERN      = 0,       // 1: word w starts as {w, w*2654435761, ~w, w^5A5A5A5A} (tests)
    parameter int    MEM_AW       = 16,      // modelled words: 2^16 x 16 B = 1 MB (the rest aliases)
    parameter int    APP_AW       = 27,
    parameter int    CALIB_CYCLES = 200,     // the real one takes ~100 us after reset
    parameter int    RD_LAT       = 20,
    parameter int    ROW_MISS     = 3,
    parameter int    WTR          = 3,
    parameter int    RTW          = 2,
    parameter int    REF_INTERVAL = 634,     // 7.8 us at 81.25 MHz
    parameter int    REF_CYCLES   = 12,
    parameter int    QDEPTH       = 4,
    parameter int    STALL_PCT    = 0,
    parameter int    SEED         = 1
)(
    input  logic              ui_clk,
    input  logic              sys_rst_n,
    output logic              ui_clk_sync_rst,
    output logic              init_calib_complete,
    input  logic [APP_AW-1:0] app_addr,
    input  logic [2:0]        app_cmd,
    input  logic              app_en,
    output logic              app_rdy,
    input  logic [127:0]      app_wdf_data,
    input  logic [15:0]       app_wdf_mask,
    input  logic              app_wdf_wren,
    input  logic              app_wdf_end,
    output logic              app_wdf_rdy,
    output logic [127:0]      app_rd_data,
    output logic              app_rd_data_valid,
    // statistics, for tests and the guide
    output longint            n_reads,
    output longint            n_writes,
    output longint            n_row_miss,
    output longint            n_refresh
);
    localparam int WORDS = 1 << MEM_AW;
    logic [127:0] mem [WORDS];
    string        img2;
    initial begin
        for (int i = 0; i < WORDS; i++)
            mem[i] = PATTERN ? {32'(i) ^ 32'h5A5A5A5A, ~32'(i), 32'(i) * 32'd2654435761, 32'(i)} : '0;
        if (INIT != "") $readmemh(INIT, mem);
        // +ddr_image=FILE in place of INIT2: one model for several CPU programs (guide 42)
        if ($value$plusargs("ddr_image=%s", img2)) $readmemh(img2, mem, INIT2_WORD);
        else if (INIT2 != "") $readmemh(INIT2, mem, INIT2_WORD);
    end

    // ---- reset and calibration ------------------------------------------------------
    int unsigned rst_cnt, cal_cnt;
    always_ff @(posedge ui_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            rst_cnt <= 0; cal_cnt <= 0;
            ui_clk_sync_rst     <= 1'b1;
            init_calib_complete <= 1'b0;
        end else begin
            if (rst_cnt < 8) rst_cnt <= rst_cnt + 1;
            else             ui_clk_sync_rst <= 1'b0;
            if (!ui_clk_sync_rst && cal_cnt < CALIB_CYCLES) cal_cnt <= cal_cnt + 1;
            if (cal_cnt == CALIB_CYCLES) init_calib_complete <= 1'b1;
        end
    end

    // ---- queues ----------------------------------------------------------------------
    logic           cq_we   [QDEPTH];
    logic [MEM_AW-1:0] cq_w [QDEPTH];
    logic [2:0]     cq_bank [QDEPTH];
    logic [12:0]    cq_row  [QDEPTH];
    int             cq_n, cq_h;
    logic [127:0]   dq_data [QDEPTH];
    logic [15:0]    dq_mask [QDEPTH];
    int             dq_n, dq_h;
    // reads on their way back: (ready time, data), in order
    localparam int RQ = 64;
    logic [127:0]   rq_data [RQ];
    longint         rq_t    [RQ];
    int             rq_n, rq_h;

    longint         now, busy_until, next_ref;
    logic           last_we;
    logic [12:0]    open_row [8];
    logic           row_open [8];
    logic [31:0]    lfsr;
    logic           stall_c, stall_d;

    function automatic logic rnd_stall(logic [31:0] v, int pct);
        return pct > 0 && (v % 100) < pct;
    endfunction

    assign app_rdy     = init_calib_complete && !ui_clk_sync_rst && cq_n < QDEPTH && !stall_c;
    assign app_wdf_rdy = init_calib_complete && !ui_clk_sync_rst && dq_n < QDEPTH && !stall_d;

    // the bank/row/column split of BANK_ROW_COLUMN: {rank, bank[2:0], row[12:0], col[9:0]}
    logic [2:0]  a_bank;
    logic [12:0] a_row;
    assign a_bank = app_addr[25:23];
    assign a_row  = app_addr[22:10];

    always_ff @(posedge ui_clk) begin
        if (ui_clk_sync_rst) begin
            cq_n <= 0; cq_h <= 0; dq_n <= 0; dq_h <= 0; rq_n <= 0; rq_h <= 0;
            now <= 0; busy_until <= 0; next_ref <= REF_INTERVAL; last_we <= 1'b0;
            for (int b = 0; b < 8; b++) row_open[b] <= 1'b0;
            lfsr <= 32'(SEED) | 32'h1;
            stall_c <= 1'b0; stall_d <= 1'b0;
            app_rd_data_valid <= 1'b0;
            n_reads <= 0; n_writes <= 0; n_row_miss <= 0; n_refresh <= 0;
        end else begin
            int cn, dn, rn, ch, dh, rh;
            longint bu;
            cn = cq_n; dn = dq_n; rn = rq_n; ch = cq_h; dh = dq_h; rh = rq_h; bu = busy_until;
            now  <= now + 1;
            lfsr <= {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
            stall_c <= rnd_stall(lfsr, STALL_PCT);
            stall_d <= rnd_stall({lfsr[15:0], lfsr[31:16]}, STALL_PCT);

            // accept
            if (app_en && app_rdy) begin
                int t;
                t = (ch + cn) % QDEPTH;
                cq_we[t]   <= app_cmd == 3'b000;
                cq_w[t]    <= app_addr[3 +: MEM_AW];
                cq_bank[t] <= a_bank;
                cq_row[t]  <= a_row;
                cn = cn + 1;
            end
            if (app_wdf_wren && app_wdf_rdy) begin
                int t;
                t = (dh + dn) % QDEPTH;
                dq_data[t] <= app_wdf_data;
                dq_mask[t] <= app_wdf_mask;
                dn = dn + 1;
            end

            // schedule: a refresh first when due, else the head command when the bus is free
            if (now >= next_ref && now >= bu) begin
                bu = now + REF_CYCLES;
                next_ref <= next_ref + REF_INTERVAL;
                for (int b = 0; b < 8; b++) row_open[b] <= 1'b0;
                n_refresh <= n_refresh + 1;
            end else if (cq_n > 0 && now >= bu && (!cq_we[ch] || dq_n > 0) && rn < RQ) begin
                int pen;
                pen = 0;
                if (!row_open[cq_bank[ch]] || open_row[cq_bank[ch]] != cq_row[ch]) begin
                    pen = ROW_MISS;
                    n_row_miss <= n_row_miss + 1;
                end
                row_open[cq_bank[ch]] <= 1'b1;
                open_row[cq_bank[ch]] <= cq_row[ch];
                if (cq_we[ch]) begin
                    if (!last_we) pen = pen + RTW;
                    for (int b = 0; b < 16; b++)
                        if (!dq_mask[dh][b]) mem[cq_w[ch]][8*b +: 8] <= dq_data[dh][8*b +: 8];
                    dh = (dh + 1) % QDEPTH; dn = dn - 1;
                    n_writes <= n_writes + 1;
                end else begin
                    int t;
                    if (last_we) pen = pen + WTR;
                    t = (rh + rn) % RQ;
                    rq_data[t] <= mem[cq_w[ch]];
                    rq_t[t]    <= now + pen + RD_LAT;
                    rn = rn + 1;
                    n_reads <= n_reads + 1;
                end
                last_we <= cq_we[ch];
                bu = now + pen + 1;
                ch = (ch + 1) % QDEPTH; cn = cn - 1;
            end

            // return read data in order, one per cycle
            app_rd_data_valid <= 1'b0;
            if (rq_n > 0 && rq_t[rq_h] <= now) begin
                app_rd_data       <= rq_data[rq_h];
                app_rd_data_valid <= 1'b1;
                rh = (rh + 1) % RQ; rn = rn - 1;
            end
            cq_n <= cn; dq_n <= dn; rq_n <= rn; cq_h <= ch; dq_h <= dh; rq_h <= rh; busy_until <= bu;
        end
    end

    // ---- protocol checks ---------------------------------------------------------------
    logic              p_en, p_wren;
    logic [APP_AW-1:0] p_addr;
    logic [2:0]        p_cmd;
    logic [127:0]      p_data;
    logic [15:0]       p_mask;
    always_ff @(posedge ui_clk) begin
        p_en   <= app_en && !app_rdy && !ui_clk_sync_rst;
        p_wren <= app_wdf_wren && !app_wdf_rdy && !ui_clk_sync_rst;
        p_addr <= app_addr; p_cmd <= app_cmd; p_data <= app_wdf_data; p_mask <= app_wdf_mask;
        if (!ui_clk_sync_rst) begin
            // (withdrawing one is checked in ddr_bridge, which may do it while it is reset)
            if (p_en && app_en && (app_addr != p_addr || app_cmd != p_cmd))
                $error("mig model: command changed before app_rdy");
            if (p_wren && app_wdf_wren && (app_wdf_data != p_data || app_wdf_mask != p_mask))
                $error("mig model: write data changed before app_wdf_rdy");
            if (app_en && app_addr[2:0] != 3'b000)
                $error("mig model: BL8 address %h not 8-aligned", app_addr);
            if (app_en && app_cmd != 3'b000 && app_cmd != 3'b001)
                $error("mig model: unknown command %b", app_cmd);
            if (app_wdf_wren && !app_wdf_end)
                $error("mig model: write beat without app_wdf_end (one beat per BL8 at 4:1)");
            if ((app_en || app_wdf_wren) && !init_calib_complete)
                $error("mig model: request before init_calib_complete");
            if (app_en && (app_addr >> (3 + MEM_AW)) != 0)
                $error("mig model: address %h beyond the modelled %0d words", app_addr, WORDS);
        end
    end
endmodule
`endif
