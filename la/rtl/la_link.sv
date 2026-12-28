// Logic analyzer, PC side: a byte protocol over a UART (8N1, DIV clocks per bit) on clk_h, the
// configuration registers, and the readout of the ring. la/host/la.py speaks it.
//
// Commands (PC -> board) and replies (board -> PC); numbers little endian:
//   'i'               'I' ver W[15:0] TSW AW MLEN[15:0], then MLEN bytes of META (signal names)
//   'w' a d[31:0]     write register a: 'K', 'B' (a capture is running), 'E' (no such register)
//   'r' a             'R' d[31:0], or 'E'
//   'a'               arm: 'K', or 'B' if a capture is already running
//   'f'               force the trigger at the next sample: 'K', 'B' (not capturing, or forced)
//   'h'               halt: end the capture now, keep what it has: 'K', 'B' (not capturing)
//   's'               'S' status: [0] capturing [1] triggered [2] forced [3] halted
//   'd'               dump: 'B' while capturing, else 'D' N[23:0] T[23:0], then N entries of
//                     EB = ceil((TSW+W)/8) bytes, oldest first ({delta, probes}, LSB first),
//                     then the 8-bit sum of all entry bytes. T: the trigger entry (N: none)
//   'x'               give the UART back to the design (SHARE): 'K'
//   anything else     '?'
// Registers (a = group*16 + word; groups 1-7 are W bits wide, word w = bits 32w+31..32w):
//   0x00 MODE   [1:0] COMB (0 A, 1 A or B, 2 A then B, 3 none) [2] EXT [3] RLE
//   0x01 PRE    entries kept before the trigger (clamped to 2^AW-1)
//   0x02 COUNT  trigger on the (COUNT+1)-th hit      0x03 DIV  sample every DIV+1-th tick
//   0x08 STATUS as 's' (read only)
//   0x1w MASK_A  0x2w VAL_A  0x3w EDGE_A  0x4w MASK_B  0x5w VAL_B  0x6w EDGE_B  0x7w CHG
// Registers are written only while no capture runs, so la_core reads them as static (the
// clock-crossing rule, see la_core.sv).
//
// Sharing the UART with the design (SHARE=1): the design's own receiver and transmitter go
// through here (dsg_rxd, dsg_txd). Normally the design owns the line and the analyzer only
// listens for a serial break (the PC holds its transmit line low for >= 20 bit times, which no
// byte can do). When the break ends the analyzer owns the line: the design's transmitter is cut
// off and its receiver sees an idle line, until 'x', when the line goes back once the design's
// transmitter has been idle for 11 bit times (or after TO clocks). The design's receive line is
// delayed by 10 bit times with breaks taken out (la_rxdelay.sv), so the break never reaches it.
// own_sw (a switch) also takes the line.
// SHARE=0: the analyzer has the pins to itself.
module la_link #(
    parameter int W     = 32,
    parameter int TSW   = 16,
    parameter int AW    = 10,
    parameter int DIV   = 100,               // clk_h cycles per UART bit
    parameter int SHARE = 1,
    parameter int TO    = 1_000_000,         // clk_h cycles: a half-sent command is dropped,
                                             // and the longest wait to give the line back
    parameter int MMAX  = 256,
    /* verilator lint_off WIDTHEXPAND */
    parameter logic [8*MMAX-1:0] META = "la"   // a shorter string is zero padded on the left
    /* verilator lint_on WIDTHEXPAND */
)(
    input  logic          clk,
    input  logic          rst_n,             // synchronized to clk (la.sv)
    // pins
    input  logic          pin_rxd,           // from the PC
    output logic          pin_txd,           // to the PC
    output logic          dsg_rxd,           // to the design's receiver
    input  logic          dsg_txd,           // from the design's transmitter
    input  logic          own_sw,            // 1: the analyzer has the line (asynchronous)
    output logic          owner,             // the analyzer has the line
    // to/from la_core
    output logic [3:0]    cfg_mode,
    output logic [AW-1:0] cfg_pre,
    output logic [15:0]   cfg_count,
    output logic [15:0]   cfg_div,
    output logic [W-1:0]  cfg_mask_a, cfg_val_a, cfg_edge_a,
    output logic [W-1:0]  cfg_mask_b, cfg_val_b, cfg_edge_b,
    output logic [W-1:0]  cfg_chg,
    output logic          arm_t, force_t, halt_t,
    input  logic          done_t, trg_t,
    input  logic [AW-1:0] res_start,
    input  logic [AW:0]   res_n,
    input  logic [AW:0]   res_trig,
    output logic [AW-1:0] ram_ra,
    input  logic [TSW+W-1:0] ram_rd
);
    localparam int EW  = TSW + W;
    localparam int EB  = (EW + 7) / 8;
    localparam int NWD = (W + 31) / 32;
    localparam int WP  = 32 * NWD;           // W padded to whole words
    localparam int DEPTH = 1 << AW;

    // META: a string literal is right-aligned in the vector; MLEN = its length
    function automatic int meta_len();
        for (int i = MMAX - 1; i >= 0; i--) if (META[8*i +: 8] != 8'd0) return i + 1;
        return 0;
    endfunction
    localparam int MLEN = meta_len();
    localparam int MAW  = $clog2(MMAX + 1);

    // ---------------------------------------------------------------- UART
    logic       rx_v, tx_v, tx_busy, l_txd, l_rxd;
    logic [7:0] rx_d, tx_d;
    la_uart #(.DIV (DIV)) u_uart (
        .clk, .rst_n, .rxd (l_rxd), .rx_v, .rx_d, .tx_v, .tx_d, .tx_busy, .txd (l_txd));

    // ---------------------------------------------------------------- line ownership
    localparam int LCW = $clog2(20 * DIV + 2);
    (* ASYNC_REG = "TRUE" *) logic [1:0] rxs, sws, dts;
    logic [LCW-1:0] lowc, dhic;
    logic           brk, own_b, rel, quiet_on, rx_dl;
    logic [$clog2(12 * DIV + 1)-1:0] quiet;
    logic [$clog2(TO + 1)-1:0]       relc;
    logic           tx_idle;                 // nothing left to send
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rxs <= 2'b11; sws <= '0; dts <= 2'b11; lowc <= '0; dhic <= '0; brk <= 1'b0;
            own_b <= SHARE == 0; quiet <= '0; relc <= '0; quiet_on <= 1'b0;
        end else begin
            rxs <= {rxs[0], pin_rxd};
            sws <= {sws[0], own_sw};
            dts <= {dts[0], dsg_txd};
            if (rxs[1]) lowc <= '0;
            else if (lowc != LCW'(20 * DIV + 1)) lowc <= lowc + 1'b1;
            if (dts[1]) begin if (dhic != LCW'(11 * DIV)) dhic <= dhic + 1'b1; end
            else dhic <= '0;
            if (quiet != '0) quiet <= quiet - 1'b1;
            quiet_on <= quiet > $bits(quiet)'(1);
            if (SHARE != 0) begin
                if (!rxs[1] && lowc >= LCW'(20 * DIV)) brk <= 1'b1;
                if (rxs[1] && brk) begin
                    brk <= 1'b0; own_b <= 1'b1; quiet <= $bits(quiet)'(12 * DIV);
                    quiet_on <= 1'b1;    // now: a frame the receiver ends in this clock is the break's
                end
                if (rel && tx_idle) begin
                    relc <= relc + 1'b1;
                    if (dhic == LCW'(11 * DIV) || relc == $bits(relc)'(TO)) begin own_b <= 1'b0; relc <= '0; end
                end else relc <= '0;
            end
        end
    end
    assign owner    = own_b || (SHARE != 0 && sws[1]);
    assign l_rxd    = pin_rxd;
    generate if (SHARE != 0) begin : g_share
        assign pin_txd = owner ? l_txd : dsg_txd;
        la_rxdelay #(.DIV (DIV)) u_rxd (.clk, .rst_n, .rxd (rxs[1]), .rxd_d (rx_dl));
        assign dsg_rxd = rx_dl || owner;
    end else begin : g_own
        assign pin_txd = l_txd;
        assign dsg_rxd = 1'b1;
        assign rx_dl   = 1'b1;
    end endgenerate

    // ---------------------------------------------------------------- status from la_core
    (* ASYNC_REG = "TRUE" *) logic [1:0] done_s, trg_s;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin done_s <= '0; trg_s <= '0; end
        else begin done_s <= {done_s[0], done_t}; trg_s <= {trg_s[0], trg_t}; end
    end
    wire busy  = done_s[1] != arm_t;
    logic forced, halted;
    wire [7:0] status = {4'd0, halted, forced, trg_s[1] == arm_t, busy};

    // ---------------------------------------------------------------- registers
    logic [WP-1:0] r_mask_a, r_val_a, r_edge_a, r_mask_b, r_val_b, r_edge_b, r_chg;
    assign cfg_mask_a = r_mask_a[W-1:0]; assign cfg_val_a = r_val_a[W-1:0];
    assign cfg_edge_a = r_edge_a[W-1:0]; assign cfg_mask_b = r_mask_b[W-1:0];
    assign cfg_val_b  = r_val_b[W-1:0];  assign cfg_edge_b = r_edge_b[W-1:0];
    assign cfg_chg    = r_chg[W-1:0];

    function automatic logic [31:0] wsel(input logic [WP-1:0] v, input logic [3:0] w);
        return v[32 * (int'(w) % NWD) +: 32];
    endfunction
    function automatic logic reg_ok(input logic [7:0] a);
        return (a[7:4] == 4'd0 && (a[3:0] <= 4'd3 || a[3:0] == 4'd8)) ||
               (a[7:4] != 4'd0 && a[7:4] <= 4'd7 && int'(a[3:0]) < NWD);
    endfunction
    logic [31:0] rdat;
    always_comb begin
        rdat = '0;
        case (ra_q[7:4])
            4'd0: case (ra_q[3:0])
                4'd0: rdat = {28'd0, cfg_mode};
                4'd1: rdat = 32'(cfg_pre);
                4'd2: rdat = {16'd0, cfg_count};
                4'd3: rdat = {16'd0, cfg_div};
                4'd8: rdat = {24'd0, status};
                default: ;
            endcase
            4'd1: rdat = wsel(r_mask_a, ra_q[3:0]);
            4'd2: rdat = wsel(r_val_a,  ra_q[3:0]);
            4'd3: rdat = wsel(r_edge_a, ra_q[3:0]);
            4'd4: rdat = wsel(r_mask_b, ra_q[3:0]);
            4'd5: rdat = wsel(r_val_b,  ra_q[3:0]);
            4'd6: rdat = wsel(r_edge_b, ra_q[3:0]);
            4'd7: rdat = wsel(r_chg,    ra_q[3:0]);
            default: ;
        endcase
    end

    // ---------------------------------------------------------------- command parser + replies
    typedef enum logic [1:0] { S_NONE, S_META, S_DUMP } stream_t;
    stream_t        strm;
    logic [7:0]     cmd, ra_q;
    logic [2:0]     nargs;                   // argument bytes received
    logic [39:0]    args;                    // a, d0..d3
    logic           incmd;
    logic [$clog2(TO + 1)-1:0] tcnt;
    logic [63:0]    rbuf;                    // fixed reply, LSB first
    logic [3:0]     rlen;
    logic [MAW-1:0] mi;
    // dump
    logic [AW:0]    di;                      // entries sent
    logic [AW-1:0]  dstart;
    logic [AW:0]    dn;
    logic [8*EB-1:0] esh;
    logic [$clog2(EB + 1)-1:0] eleft;        // bytes of esh still to send
    logic [1:0]     dph;                     // 0 need entry, 1/2 waiting for the RAM
    logic [7:0]     dsum;
    logic           dsum_due;

    assign tx_idle = rlen == 4'd0 && strm == S_NONE && !tx_busy && !tx_v;
    // received bytes go through one register before the parser (timing: the parser's decode
    // and register writes start from flops)
    logic       rx_ok, rx_v_q;
    logic [7:0] rx_dq;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin rx_v_q <= 1'b0; rx_dq <= '0; end
        else begin rx_v_q <= rx_v && owner && !quiet_on; rx_dq <= rx_d; end
    assign rx_ok = rx_v_q && owner && !brk;
    wire [2:0] need = cmd == "w" ? 3'd5 : cmd == "r" ? 3'd1 : 3'd0;
    wire [7:0] rx_a = nargs == 3'd0 ? rx_dq : args[7:0];
    wire [7:0] meta_b = META[8 * (MLEN - 1 - int'(mi)) +: 8];

    // execute one complete command (the byte that completes it is rx_dq)
    task automatic exec(input logic [7:0] c, input logic [7:0] a, input logic [31:0] d);
        rlen <= 4'd1;
        rbuf <= 64'("?");
        case (c)
            "i": begin
                rbuf <= {8'(MLEN >> 8), 8'(MLEN), 8'(AW), 8'(TSW), 8'(W >> 8), 8'(W), 8'd1, 8'("I")};
                rlen <= 4'd8; strm <= MLEN == 0 ? S_NONE : S_META; mi <= '0;
            end
            "w": begin
                if (!reg_ok(a) || a == 8'h08) rbuf <= 64'("E");
                else if (busy)                rbuf <= 64'("B");
                else begin
                    rbuf <= 64'("K");
                    case (a[7:4])
                        4'd0: case (a[3:0])
                            4'd0: cfg_mode  <= d[3:0];
                            4'd1: cfg_pre   <= (d >= 32'(DEPTH - 1)) ? AW'(DEPTH - 1) : d[AW-1:0];
                            4'd2: cfg_count <= d[15:0];
                            default: cfg_div <= d[15:0];
                        endcase
                        4'd1: r_mask_a[32 * int'(a[3:0]) +: 32] <= d;
                        4'd2: r_val_a [32 * int'(a[3:0]) +: 32] <= d;
                        4'd3: r_edge_a[32 * int'(a[3:0]) +: 32] <= d;
                        4'd4: r_mask_b[32 * int'(a[3:0]) +: 32] <= d;
                        4'd5: r_val_b [32 * int'(a[3:0]) +: 32] <= d;
                        4'd6: r_edge_b[32 * int'(a[3:0]) +: 32] <= d;
                        default: r_chg[32 * int'(a[3:0]) +: 32] <= d;
                    endcase
                end
            end
            "r": begin
                if (!reg_ok(a)) rbuf <= 64'("E");
                else begin ra_q <= a; rlen <= 4'd0; end      // reply next clock (rdat)
            end
            "a": if (busy) rbuf <= 64'("B");
                 else begin rbuf <= 64'("K"); arm_t <= !arm_t; forced <= 1'b0; halted <= 1'b0; end
            "f": if (!busy || forced) rbuf <= 64'("B");
                 else begin rbuf <= 64'("K"); force_t <= !force_t; forced <= 1'b1; end
            "h": if (!busy || halted) rbuf <= 64'("B");
                 else begin rbuf <= 64'("K"); halt_t <= !halt_t; halted <= 1'b1; end
            "s": begin rbuf <= {48'd0, status, 8'("S")}; rlen <= 4'd2; end
            "d": if (busy) rbuf <= 64'("B");
                 else begin
                     rbuf <= {8'd0, 24'(res_trig), 24'(res_n), 8'("D")}; rlen <= 4'd7;
                     strm <= S_DUMP; di <= '0; dstart <= res_start; dn <= res_n; dph <= 2'd0;
                     eleft <= '0; dsum <= '0; dsum_due <= 1'b1;
                 end
            "x": begin rbuf <= 64'("K"); rel <= SHARE != 0; end
            default: ;
        endcase
    endtask

    logic rd_pend;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cfg_mode <= '0; cfg_pre <= '0; cfg_count <= '0; cfg_div <= '0;
            r_mask_a <= '0; r_val_a <= '0; r_edge_a <= '0; r_mask_b <= '0; r_val_b <= '0;
            r_edge_b <= '0; r_chg <= '1;
            arm_t <= 1'b0; force_t <= 1'b0; halt_t <= 1'b0; forced <= 1'b0; halted <= 1'b0;
            strm <= S_NONE; cmd <= '0; ra_q <= '0; nargs <= '0; args <= '0; incmd <= 1'b0;
            tcnt <= '0; rbuf <= '0; rlen <= '0; mi <= '0; rel <= 1'b0; rd_pend <= 1'b0;
            di <= '0; dstart <= '0; dn <= '0; esh <= '0; eleft <= '0; dph <= '0; dsum <= '0;
            dsum_due <= 1'b0; tx_v <= 1'b0; tx_d <= '0; ram_ra <= '0;
        end else begin
            tx_v <= 1'b0;
            rd_pend <= 1'b0;
            if (rel && !own_b) rel <= 1'b0;
            // a register read: the reply goes out the clock after (rdat from ra_q)
            if (rd_pend) begin rbuf <= {24'd0, rdat, 8'("R")}; rlen <= 4'd5; end
            // parser
            if (incmd) begin
                if (tcnt == $bits(tcnt)'(TO)) begin incmd <= 1'b0; tcnt <= '0; end
                else tcnt <= tcnt + 1'b1;
            end
            if (brk || !owner) begin incmd <= 1'b0; tcnt <= '0; end
            // a new session: drop any reply, and a release still waiting for the design to go quiet
            if (brk) begin rlen <= '0; strm <= S_NONE; rel <= 1'b0; end
            else if (rx_ok) begin
                tcnt <= '0;
                if (!incmd) begin
                    cmd <= rx_dq; nargs <= '0;
                    if (rx_dq == "w" || rx_dq == "r") incmd <= 1'b1;
                    else exec(rx_dq, 8'd0, 32'd0);
                end else begin
                    args  <= {rx_dq, args[39:8]};
                    nargs <= nargs + 3'd1;
                    if (nargs + 3'd1 == need) begin
                        incmd <= 1'b0;
                        if (cmd == "r") begin exec(cmd, rx_a, 32'd0); rd_pend <= reg_ok(rx_a); end
                        else exec(cmd, args[15:8], {rx_dq, args[39:16]});
                    end
                end
            end
            // transmit: one byte at a time (tx_v is a one-clock pulse; la_uart is busy the next)
            if (!tx_busy && !tx_v && !rd_pend) begin
                if (rlen != 4'd0) begin
                    tx_v <= 1'b1; tx_d <= rbuf[7:0]; rbuf <= rbuf >> 8; rlen <= rlen - 4'd1;
                end else if (strm == S_META) begin
                    tx_v <= 1'b1; tx_d <= meta_b; mi <= mi + 1'b1;
                    if (int'(mi) == MLEN - 1) strm <= S_NONE;
                end else if (strm == S_DUMP) begin
                    if (eleft != '0) begin
                        tx_v <= 1'b1; tx_d <= esh[7:0]; esh <= esh >> 8; eleft <= eleft - 1'b1;
                        dsum <= dsum + esh[7:0];
                    end else if (di != dn) begin
                        case (dph)
                            2'd0: begin ram_ra <= dstart + di[AW-1:0]; dph <= 2'd1; end
                            2'd1: dph <= 2'd2;                       // RAM read register
                            default: begin
                                esh <= (8*EB)'(ram_rd); eleft <= ($bits(eleft))'(EB);
                                di <= di + 1'b1; dph <= 2'd0;
                            end
                        endcase
                    end else if (dsum_due) begin
                        tx_v <= 1'b1; tx_d <= dsum; dsum_due <= 1'b0; strm <= S_NONE;
                    end else strm <= S_NONE;
                end
            end
        end
    end
endmodule
