// Board-side helpers for the console: USB keyboard -> buttons, UART cartridge loader,
// sound path to the audio pin. One file, three small modules.
/* verilator lint_off DECLFILENAME */

// ---------------------------------------------------------------------------------------------
// Keyboard (PS/2 bytes from sy_ps2, scan code set 2) -> the 8 buttons, 1 = held.
//   arrows: d-pad, X: A, Z: B, Enter: Start, Backspace or right Shift: Select.
// Key-up is F0 before the code, extended keys (arrows) have E0 first.
module gb_keys (
    input  logic       clk,
    input  logic       rst_n,
    input  logic       byte_v,
    input  logic [7:0] byte_d,
    input  logic       err,
    output logic [7:0] joy                 // {start, select, B, A, down, up, left, right}
);
    logic e0, f0;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            e0 <= 1'b0; f0 <= 1'b0; joy <= 8'h00;
        end else if (err) begin
            e0 <= 1'b0; f0 <= 1'b0;        // a lost byte: drop the half-read prefix
        end else if (byte_v) begin
            if (byte_d == 8'hE0)      e0 <= 1'b1;
            else if (byte_d == 8'hF0) f0 <= 1'b1;
            else begin
                logic d;
                d = !f0;
                if (e0) case (byte_d)
                    8'h74: joy[0] <= d;    // right
                    8'h6B: joy[1] <= d;    // left
                    8'h75: joy[2] <= d;    // up
                    8'h72: joy[3] <= d;    // down
                    default: ;
                endcase
                else case (byte_d)
                    8'h22: joy[4] <= d;    // X -> A
                    8'h1A: joy[5] <= d;    // Z -> B
                    8'h66, 8'h59: joy[6] <= d;   // Backspace, right Shift -> Select
                    8'h5A: joy[7] <= d;    // Enter -> Start
                    8'h76: joy <= 8'h00;   // Esc: let go of everything
                    default: ;
                endcase
                e0 <= 1'b0; f0 <= 1'b0;
            end
        end
    end
endmodule

// ---------------------------------------------------------------------------------------------
// UART 8N1, DIV clocks per bit.
module gb_uart #(parameter int DIV = 100) (
    input  logic       clk,
    input  logic       rst_n,
    input  logic       rxd,
    output logic       rx_v,
    output logic [7:0] rx_d,
    input  logic       tx_v,               // send tx_d (ignored while busy)
    input  logic [7:0] tx_d,
    output logic       tx_busy,
    output logic       txd
);
    localparam int CW = $clog2(DIV + 1);
    logic [1:0]    rs;
    logic [CW-1:0] rc, tc;
    logic [3:0]    rn, tn;
    logic [8:0]    rsh;
    logic [9:0]    tsh;
    logic          rbusy;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rs <= 2'b11; rc <= '0; rn <= '0; rsh <= '0; rbusy <= 1'b0; rx_v <= 1'b0; rx_d <= '0;
            tc <= '0; tn <= '0; tsh <= '1; tx_busy <= 1'b0; txd <= 1'b1;
        end else begin
            rs   <= {rs[0], rxd};
            rx_v <= 1'b0;
            if (!rbusy) begin
                if (!rs[1]) begin rbusy <= 1'b1; rc <= CW'(DIV / 2); rn <= 4'd0; end
            end else if (rc == '0) begin
                rc  <= CW'(DIV - 1);
                rsh <= {rs[1], rsh[8:1]};
                rn  <= rn + 4'd1;
                if (rn == 4'd9) begin                // start + 8 data + stop sampled
                    rbusy <= 1'b0;
                    if (rs[1] && !rsh[0]) begin rx_v <= 1'b1; rx_d <= rsh[8:1]; end
                end
            end else rc <= rc - CW'(1);

            if (!tx_busy) begin
                if (tx_v) begin tsh <= {1'b1, tx_d, 1'b0}; tx_busy <= 1'b1; tc <= CW'(DIV - 1); tn <= 4'd0; end
            end else if (tc == '0) begin
                tc  <= CW'(DIV - 1);
                tsh <= {1'b1, tsh[9:1]};
                tn  <= tn + 4'd1;
                if (tn == 4'd9) tx_busy <= 1'b0;
            end else tc <= tc - CW'(1);
            txd <= tx_busy ? tsh[0] : 1'b1;
        end
    end
endmodule

// ---------------------------------------------------------------------------------------------
// Cartridge loader over the UART, and the cartridge configuration from the ROM header.
//
//   PC -> board: 'L', length (3 bytes, little endian), the ROM bytes, 8-bit sum of the bytes.
//                The console is held in reset meanwhile; bytes go to ROM addresses 0, 1, ...
//   board -> PC: 'K' (sum good) or 'E' (sum bad) when done, 'T' if bytes stop for 100 ms.
//   'R': reset the console only (reply 'K').
// After reset and after every load, the header bytes 0147-0149 are read back from the ROM to
// pick the mapper and the ROM/RAM sizes (capped at what the board has), then the console runs.
module gb_loader #(
    parameter int ROM_AW  = 18,
    parameter int CRAM_AW = 15,
    parameter int TO      = 10_000_000     // 100 ms at 100 MHz
)(
    input  logic              clk,
    input  logic              rst_n,
    input  logic              rx_v,
    input  logic [7:0]        rx_d,
    output logic              tx_v,
    output logic [7:0]        tx_d,
    // ROM port (shared with the console, which is in reset whenever this module uses it)
    output logic              rom_own,     // 1: the loader drives the ROM port
    output logic [ROM_AW-1:0] rom_wa,
    output logic              rom_we,
    output logic [7:0]        rom_wd,
    input  logic [7:0]        rom_q,
    // console
    output logic              gb_rst_n,
    output logic [1:0]        mbc_type,
    output logic [22:0]       rom_mask,
    output logic [16:0]       ram_mask,
    output logic              loaded        // a ROM came over the UART
);
    typedef enum logic [3:0] {S_HDR0, S_HDR1, S_HDR2, S_HDR3, S_HDR4, S_RUN, S_LEN0, S_LEN1,
                              S_LEN2, S_DATA, S_SUM} st_t;
    st_t         st;
    logic [23:0] len, n;
    logic [7:0]  sum, h147, h148;
    logic [$clog2(TO+1)-1:0] idle;

    function automatic logic [1:0] mapper(input logic [7:0] t);
        case (t)
            8'h00, 8'h08, 8'h09:               return 2'd0;
            8'h01, 8'h02, 8'h03:               return 2'd1;
            8'h0F, 8'h10, 8'h11, 8'h12, 8'h13: return 2'd2;
            default:                           return 2'd3;
        endcase
    endfunction

    function automatic logic [16:0] ram_size(input logic [7:0] code);
        case (code)
            8'h01: return 17'h007FF;
            8'h02: return 17'h01FFF;
            8'h03: return 17'h07FFF;
            8'h04: return 17'h1FFFF;
            8'h05: return 17'h0FFFF;
            default: return 17'h00000;
        endcase
    endfunction

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_HDR0; len <= '0; n <= '0; sum <= '0; h147 <= '0; h148 <= '0; idle <= '0;
            tx_v <= 1'b0; tx_d <= '0; rom_we <= 1'b0; rom_wa <= '0; rom_wd <= '0;
            gb_rst_n <= 1'b0; mbc_type <= 2'd0; rom_mask <= 23'h7FFF; ram_mask <= '0;
            loaded <= 1'b0;
        end else begin
            tx_v   <= 1'b0;
            rom_we <= 1'b0;
            idle   <= (st >= S_LEN0 && !rx_v) ? idle + 1'b1 : '0;
            case (st)
                // header scan: addresses 0147, 0148, 0149; the ROM read is registered, so
                // each byte arrives two states after its address
                S_HDR0: begin gb_rst_n <= 1'b0; rom_wa <= ROM_AW'('h147); st <= S_HDR1; end
                S_HDR1: begin rom_wa <= ROM_AW'('h148); st <= S_HDR2; end
                S_HDR2: begin h147 <= rom_q; rom_wa <= ROM_AW'('h149); st <= S_HDR3; end
                S_HDR3: begin h148 <= rom_q; st <= S_HDR4; end
                S_HDR4: begin
                    mbc_type <= mapper(h147);
                    rom_mask <= ((23'd32768 << h148[3:0]) - 23'd1) & 23'((1 << ROM_AW) - 1);
                    ram_mask <= ram_size(rom_q) & 17'((1 << CRAM_AW) - 1);
                    gb_rst_n <= 1'b1;
                    st <= S_RUN;
                end
                S_RUN: if (rx_v) begin
                    if (rx_d == "L") begin gb_rst_n <= 1'b0; st <= S_LEN0; end
                    else if (rx_d == "R") begin tx_v <= 1'b1; tx_d <= "K"; st <= S_HDR0; end
                end
                S_LEN0: if (rx_v) begin len[7:0]   <= rx_d; st <= S_LEN1; end
                S_LEN1: if (rx_v) begin len[15:8]  <= rx_d; st <= S_LEN2; end
                S_LEN2: if (rx_v) begin
                    len[23:16] <= rx_d; n <= '0; sum <= '0; st <= S_DATA;
                end
                S_DATA: if (rx_v) begin
                    rom_we <= (n < 24'(1 << ROM_AW));
                    rom_wa <= ROM_AW'(n);
                    rom_wd <= rx_d;
                    sum    <= sum + rx_d;
                    n      <= n + 24'd1;
                    if (n + 24'd1 == len) st <= S_SUM;
                end
                S_SUM: if (rx_v) begin
                    tx_v <= 1'b1; tx_d <= (rx_d == sum) ? "K" : "E";
                    loaded <= 1'b1;
                    st <= S_HDR0;
                end
                default: st <= S_HDR0;
            endcase
            if (st >= S_LEN0 && idle == ($clog2(TO+1))'(TO)) begin
                tx_v <= 1'b1; tx_d <= "T"; st <= S_HDR0;
            end
        end
    end
    assign rom_own = (st != S_RUN);
endmodule

// ---------------------------------------------------------------------------------------------
// Sound path: the console's mono mix (-960..960, changing at up to ~2 MHz) -> 2048-clk box
// average (48.8 kHz) -> DC blocker (the real handheld has a coupling capacitor; the mix sits
// well above zero while channels are on) -> volume -> synth's sy_out (linear interpolation +
// 2nd-order delta-sigma) -> the open-drain audio pin.
module gb_audio (
    input  logic               clk,
    input  logic               rst_n,
    input  logic signed [10:0] mono,
    input  logic [1:0]         vol,        // 0 quiet .. 3 loud (x2 per step)
    output logic               aud,
    output logic signed [15:0] smp_dbg
);
    logic [10:0]        cnt;
    logic signed [21:0] acc;
    logic signed [15:0] smp, xs, ys;
    logic signed [23:0] dc;                // DC estimate, 8 fraction bits
    wire                tick   = cnt == 11'd2047;
    wire                ds_stb = cnt[5:0] == 6'd31;

    // Three steps, one clock each, after the 2048-clock average (each a single add or compare,
    // for 100 MHz): x = average, y = x - DC and the DC update, then volume and clipping.
    // smp is ready 3 clocks after tick; sy_out takes it at the next tick (one sample later).
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnt <= '0; acc <= '0; smp <= '0; dc <= '0; xs <= '0; ys <= '0;
        end else begin
            cnt <= cnt + 11'd1;
            if (tick) begin
                acc <= 22'(mono);
                xs  <= 16'((acc + 22'(mono)) >>> 8);              // average x 8: -7680..7680
            end else acc <= acc + 22'(mono);
            if (cnt == 11'd0) begin
                ys <= xs - 16'(dc >>> 8);
                dc <= dc + (((24'(xs) <<< 8) - dc) >>> 10);       // ~7.6 Hz high-pass
            end
            if (cnt == 11'd1) begin
                logic signed [17:0] yv;
                yv = 18'(ys) <<< vol;
                smp <= (yv > 18'sd32767) ? 16'sd32767 : (yv < -18'sd32768) ? -16'sd32768 : 16'(yv);
            end
        end
    end
    assign smp_dbg = smp;
    sy_out u_out (.clk, .rst_n, .tick, .ds_stb, .smp, .aud, .x_dbg ());
endmodule
/* verilator lint_on DECLFILENAME */
