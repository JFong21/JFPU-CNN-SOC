// Nexys A7-100T top for the handheld console: the cartridge ROM in block RAM (the demo game
// preloaded, any other ROM loaded over the USB-UART), a USB keyboard as the buttons, the
// picture 3x scaled on VGA, sound on the mono audio jack.
//
// Clocking: one 100 MHz clock. The console steps on ce, one pulse per T-cycle at an average
// of 4.194304 MHz: a 32-bit phase accumulator adds 4194304 / 100e6 * 2^32 each clock and ce is
// its carry (pulses 23 or 24 clocks apart; the average is exact to 1 ppb).
//
//   keys: arrows = d-pad, X = A, Z = B, Enter = Start, Backspace / right Shift = Select
//         (BTNU/BTND/BTNL/BTNR = d-pad and BTNC = A also work)
//   SW[0]: 0 green LCD colours, 1 grey;  SW[2:1]: volume;  CPU_RESET: restart the cartridge
//   LEDs: 7:0 buttons held, 13 CPU locked up (illegal opcode), 14 a ROM came over the UART,
//         15 LCD on
//   UART: 1 Mbaud 8N1; host/gb_load.py sends a ROM; the console's serial port output comes back
module nexys_a7_gb_top #(
    parameter     ROM_INIT = "catcher.hex",
    parameter int ROM_AW   = 18,                   // 256 KiB of cartridge ROM
    parameter int CRAM_AW  = 15,                   // 32 KiB of cartridge RAM
    parameter int BAUD_DIV = 100                   // 1 Mbaud
)(
    input  logic        CLK100MHZ,
    input  logic        CPU_RESETN,
    input  logic [15:0] SW,
    input  logic        BTNC, BTNU, BTND, BTNL, BTNR,
    output logic [15:0] LED,
    input  logic        PS2_CLK,
    input  logic        PS2_DATA,
    input  logic        UART_TXD_IN,
    output logic        UART_RXD_OUT,
    output tri          AUD_PWM,
    output logic        AUD_SD,
    output logic        CA, CB, CC, CD, CE, CF, CG, DP,
    output logic [7:0]  AN,
    output logic [3:0]  VGA_R,
    output logic [3:0]  VGA_G,
    output logic [3:0]  VGA_B,
    output logic        VGA_HS,
    output logic        VGA_VS
);
    wire clk = CLK100MHZ;

    logic [3:0] rst_sr;
    always_ff @(posedge clk or negedge CPU_RESETN) begin
        if (!CPU_RESETN) rst_sr <= '0;
        else             rst_sr <= {rst_sr[2:0], 1'b1};
    end
    wire rst_n = rst_sr[3];

    logic [15:0] sw1, sw2;
    logic [4:0]  bt1, bt2;
    always_ff @(posedge clk) begin
        sw1 <= SW;  sw2 <= sw1;
        bt1 <= {BTNC, BTNU, BTND, BTNL, BTNR}; bt2 <= bt1;
    end

    // T-cycle enable
    logic [31:0] ph;
    logic        ce;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin ph <= '0; ce <= 1'b0; end
        else {ce, ph} <= {1'b0, ph} + 33'd180143985;
    end

    // UART + loader
    logic       rx_v, tx_v, tx_busy, ser_v, ld_tx_v;
    logic [7:0] rx_d, tx_d, ser_d, ld_tx_d;
    gb_uart #(.DIV (BAUD_DIV)) u_uart (
        .clk, .rst_n, .rxd (UART_TXD_IN), .rx_v, .rx_d, .tx_v, .tx_d, .tx_busy,
        .txd (UART_RXD_OUT));
    assign tx_v = ld_tx_v || ser_v;                // a loader reply wins over link bytes
    assign tx_d = ld_tx_v ? ld_tx_d : ser_d;

    logic              rom_own, rom_we, gb_rst_n, loaded;
    logic [ROM_AW-1:0] rom_wa;
    logic [7:0]        rom_wd, rom_q;
    logic [1:0]        mbc_type;
    logic [22:0]       rom_mask, rom_a;
    logic [16:0]       ram_mask;
    gb_loader #(.ROM_AW (ROM_AW), .CRAM_AW (CRAM_AW)) u_ld (
        .clk, .rst_n, .rx_v, .rx_d, .tx_v (ld_tx_v), .tx_d (ld_tx_d), .rom_own, .rom_wa,
        .rom_we, .rom_wd, .rom_q, .gb_rst_n, .mbc_type, .rom_mask, .ram_mask, .loaded);

    // cartridge ROM
    gb_spram #(.AW (ROM_AW), .INIT (ROM_INIT)) u_rom (
        .clk, .a (rom_own ? rom_wa : rom_a[ROM_AW-1:0]), .we (rom_we), .wd (rom_wd), .q (rom_q));

    // keyboard
    logic       kb_v, kb_err;
    logic [7:0] kb_d, kjoy;
    sy_ps2 u_ps2 (.clk, .rst_n, .ps2_clk (PS2_CLK), .ps2_dat (PS2_DATA), .byte_v (kb_v),
                  .byte_d (kb_d), .err (kb_err));
    gb_keys u_keys (.clk, .rst_n, .byte_v (kb_v), .byte_d (kb_d), .err (kb_err), .joy (kjoy));
    // {start, select, B, A, down, up, left, right}; buttons: {C, U, D, L, R}
    wire [7:0] joy = kjoy | {3'b000, bt2[4], bt2[2], bt2[3], bt2[1], bt2[0]};

    // the console
    logic        pix_we, frame, lcd_on, locked;
    logic [7:0]  pix_x, pix_y;
    logic [1:0]  pix_c;
    logic signed [9:0]  aud_l, aud_r;
    logic signed [10:0] aud_mono;
    gb_core #(.CRAM_AW (CRAM_AW)) u_gb (
        .clk, .rst_n (gb_rst_n), .ce, .mbc_type, .rom_mask, .ram_mask, .rom_a, .rom_q, .joy,
        .pix_we, .pix_x, .pix_y, .pix_c, .frame, .lcd_on, .aud_l, .aud_r, .aud_mono,
        .ser_v, .ser_d, .mce_o (), .cpu_fetch (), .cpu_addr (), .cpu_din (),
        .cpu_locked (locked), .st_ld (1'b0), .st_in ('0), .st_out ());

    gb_video u_vid (
        .clk, .rst_n, .pix_we, .pix_x, .pix_y, .pix_c, .frame, .lcd_on, .pal (sw2[0]),
        .vga_r (VGA_R), .vga_g (VGA_G), .vga_b (VGA_B), .vga_hs (VGA_HS), .vga_vs (VGA_VS));

    logic aud;
    gb_audio u_aud (.clk, .rst_n, .mono (aud_mono), .vol (sw2[2:1]), .aud, .smp_dbg ());
    assign AUD_PWM = aud ? 1'bz : 1'b0;
    assign AUD_SD  = 1'b1;

    assign LED = {lcd_on, loaded, locked, 5'd0, joy};
    assign {CA, CB, CC, CD, CE, CF, CG, DP} = 8'hFF;
    assign AN = 8'hFF;
endmodule
