// Verilator testbench for the xv6 board top (guide 67): sim/xv6_board_tb.sv (board/nexys_a7_xv6_top.sv
// + the microSD card model on its slot), driven only through the board's pins.
//   Vxv6_board_tb [+tcp=PORT | +pty] [+tap=NAME] [+sd_image=FILE] [+nocard] [+uart_div=N]
//                 [+cycles=N] [+sw=0xHHHH]
// The 100 MHz oscillator: every step here is half of its period (5 ns), N counts its cycles.
// +tcp=PORT / +pty: the PC's end of the USB-UART (sim/tb_models.hpp UartModel; with +tcp the
//   simulation waits for the connection before it starts), N oscillator cycles a bit (+uart_div, default 100e6 / 115200 = 868: the board's 115200 baud; the test
//   builds the model with a faster UART_BAUD and passes the matching divider).
// +tap=NAME: the LAN8720A PHY. In the board's RMII mode the PHY takes its 50 MHz from the FPGA's
//   ETH_REFCLK pin, so this model does too: on each rising edge of that pin it samples TXEN/TXD
//   and then presents the next CRS_DV/RXD dibit, which the FPGA samples on the following edge.
//   Frames go to and from the Linux TAP device NAME (EthModel; its 0x88B5 control frames work).
// +sd_image=FILE: the card's raw image (read by sd/model/sd_card.sv); +nocard: the slot is empty.
// SIGUSR1 prints "[cycle N]" (oscillator cycles); SIGUSR2 presses the CPU reset button (CPU_RESETN
//   low for 10 us), as does an "RST!" control frame on the TAP device. The simulation ends after
//   +cycles or when killed.
#include <memory>
#include "Vxv6_board_tb.h"
#include "verilated.h"
#include "tb_models.hpp"

static volatile sig_atomic_t g_report = 0, g_reset = 0;
static void on_usr1(int) { g_report = 1; }
static void on_usr2(int) { g_reset = 1; }

int main(int argc, char **argv) {
    signal(SIGUSR1, on_usr1);
    signal(SIGUSR2, on_usr2);
    auto ctx = std::make_unique<VerilatedContext>();
    ctx->commandArgs(argc, argv);
    auto top = std::make_unique<Vxv6_board_tb>(ctx.get());

    unsigned long long max_cycles = ~0ull;
    UartModel uart;
    uart.div = 868;
    EthModel eth;
    int tcp_port = 0;
    top->SW = 0;
    top->card_in = 1;
    for (int i = 1; i < argc; i++) {
        if (!strncmp(argv[i], "+tcp=", 5))      tcp_port = atoi(argv[i] + 5);
        if (!strncmp(argv[i], "+tap=", 5))      eth.open_tap(argv[i] + 5);
        if (!strcmp(argv[i], "+pty"))           uart.fd = 0;
        if (!strncmp(argv[i], "+uart_div=", 10)) uart.div = atoi(argv[i] + 10);
        if (!strncmp(argv[i], "+cycles=", 8))   max_cycles = strtoull(argv[i] + 8, nullptr, 0);
        if (!strncmp(argv[i], "+sw=", 4))       top->SW = (uint16_t)strtoul(argv[i] + 4, nullptr, 0);
        if (!strcmp(argv[i], "+nocard"))        top->card_in = 0;
    }
    if (uart.fd == 0) uart.open_pty();
    if (tcp_port) {
        // wait for the PC's end before the power comes on, so it sees the boot loader's first line
        uart.open_tcp(tcp_port);
        while ((uart.fd = accept(uart.lfd, nullptr, nullptr)) < 0) usleep(10000);
        fcntl(uart.fd, F_SETFL, O_NONBLOCK);
    }
    top->UART_TXD_IN = 1;
    top->ETH_CRSDV = 0;
    top->ETH_RXD = 0;
    top->CPU_RESETN = 1;           // the MMCM's lock holds the SoC in reset at first
    top->CLK100MHZ = 0;
    top->eval();

    int last_ref = 0, reset_hold = 0;
    unsigned long long cyc = 0;
    for (; cyc < max_cycles && !ctx->gotFinish(); cyc++) {
        if (g_report) { g_report = 0; printf("[cycle %llu]\n", cyc); fflush(stdout); }
        if (g_reset || eth.rst) { g_reset = 0; eth.rst = 0; reset_hold = 1000; }
        top->CPU_RESETN = reset_hold > 0 ? (reset_hold--, 0) : 1;
        for (int half = 0; half < 2; half++) {
            top->CLK100MHZ = !half;
            top->eval();
            ctx->timeInc(5);
            // the PHY: everything happens on ETH_REFCLK's rising edge, after the FPGA has seen it
            int ref = top->ETH_REFCLK;
            if (ref && !last_ref && eth.tap >= 0) {
                eth.tx_sample(top->ETH_TXEN, top->ETH_TXD);
                uint8_t d = 0;
                if (!eth.rxq.empty()) { d = eth.rxq.front(); eth.rxq.pop_front(); }
                top->ETH_CRSDV = d >> 2;
                top->ETH_RXD = d & 3;
                top->eval();
            }
            last_ref = ref;
        }
        uart.tick(top->UART_RXD_OUT);
        top->UART_TXD_IN = uart.line_to_soc();
        if (eth.tap >= 0) eth.rx_poll();
    }
    top->final();
    printf("[end at cycle %llu, LEDs 0x%04x]\n", cyc, top->LED);
    return 0;
}
