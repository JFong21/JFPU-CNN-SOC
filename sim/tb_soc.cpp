// Verilator testbench for the whole SoC running real firmware.
//   soc_sim [+cycles=N] [+sw=0xHHHH] [+trace] [+pty] [+uart_div=N] [+uart_loop] [+cov=FILE]
// +pty connects the SoC's UART to a pseudo-terminal and prints its path, so a real
// host program (host/cnn_host.py --port /dev/pts/N) can talk to the simulated board.
// uart_div must match the UART_DIV the model was built with (the Makefile uses 16).
// +uart_loop sends every byte the SoC transmits straight back to it (fw/systest.c).
// +cov=FILE writes Verilator coverage there when the model was built with VCOV=1.
// Prints the firmware's console output, ends when firmware writes SCRATCH
// (1 = pass, anything else = fail) or on timeout. Exit code 0 only on pass.
// SVAs in wb_checker / accel_top stop the run with an error if they fire.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <deque>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include "Vsoc_top.h"
#include "verilated.h"
#if VM_TRACE
#include "verilated_vcd_c.h"
#endif

// bit-level 8N1 UART on the other end of the SoC's uart_rxd / uart_txd
struct UartModel {
    int div = 16;
    int fd = -1;
    bool loop = false;
    // towards the SoC
    std::deque<uint8_t> q;
    int tx_bit = -1, tx_cnt = 0;
    uint16_t tx_frame = 0;
    // from the SoC
    int rx_bit = -1, rx_cnt = 0;
    uint8_t rx_sh = 0;
    int last = 1;
    unsigned long long poll = 0;

    int line_to_soc() const {
        if (tx_bit < 0) return 1;
        return (tx_frame >> tx_bit) & 1;
    }
    void tick(int txd) {
        // feed bytes from the pty
        if (fd >= 0 && q.empty() && tx_bit < 0 && (++poll & 255) == 0) {
            uint8_t buf[256];
            ssize_t n = read(fd, buf, sizeof buf);
            for (ssize_t i = 0; i < n; i++) q.push_back(buf[i]);
        }
        if (tx_bit < 0) {
            if (!q.empty()) {
                tx_frame = (uint16_t)(0x200 | (q.front() << 1));   // start 0, data, stop 1
                q.pop_front();
                tx_bit = 0; tx_cnt = div;
            }
        } else if (--tx_cnt == 0) {
            tx_cnt = div;
            if (++tx_bit == 10) tx_bit = -1;
        }
        // receive what the SoC sends
        if (rx_bit < 0) {
            if (last == 1 && txd == 0) { rx_bit = 0; rx_cnt = div / 2; }
        } else if (--rx_cnt == 0) {
            rx_cnt = div;
            if (rx_bit >= 1 && rx_bit <= 8) rx_sh = (uint8_t)((rx_sh >> 1) | (txd << 7));
            if (rx_bit == 9) {
                if (fd >= 0) { ssize_t w = write(fd, &rx_sh, 1); (void)w; }
                if (loop) q.push_back(rx_sh);
                rx_bit = -1;
            } else {
                rx_bit++;
            }
        }
        last = txd;
    }
    void open_pty() {
        fd = posix_openpt(O_RDWR | O_NOCTTY);
        grantpt(fd);
        unlockpt(fd);
        struct termios t;
        int s = open(ptsname(fd), O_RDWR | O_NOCTTY);   // keep the slave open so reads don't EIO
        tcgetattr(s, &t);
        cfmakeraw(&t);
        tcsetattr(s, TCSANOW, &t);
        fcntl(fd, F_SETFL, O_NONBLOCK);
        printf("UART pty: %s\n", ptsname(fd));
        fflush(stdout);
    }
};

int main(int argc, char **argv) {
    auto ctx = std::make_unique<VerilatedContext>();
    ctx->commandArgs(argc, argv);
    auto top = std::make_unique<Vsoc_top>(ctx.get());

    unsigned long long max_cycles = 50000000ull;
    unsigned sw = 0x8000;                       // SW15 = simulation/batch mode
    bool trace = false;
    const char *cov_file = nullptr;
    UartModel uart;
    for (int i = 1; i < argc; i++) {
        if (!strncmp(argv[i], "+cycles=", 8)) max_cycles = strtoull(argv[i] + 8, nullptr, 0);
        if (!strncmp(argv[i], "+sw=", 4))     sw = strtoul(argv[i] + 4, nullptr, 0);
        if (!strcmp(argv[i], "+trace"))       trace = true;
        if (!strcmp(argv[i], "+pty"))         uart.fd = 0;
        if (!strncmp(argv[i], "+uart_div=", 10)) uart.div = atoi(argv[i] + 10);
        if (!strcmp(argv[i], "+uart_loop"))   uart.loop = true;
        if (!strncmp(argv[i], "+cov=", 5))    cov_file = argv[i] + 5;
    }
#if VM_TRACE
    std::unique_ptr<VerilatedVcdC> tfp;
    if (trace) {
        ctx->traceEverOn(true);
        tfp = std::make_unique<VerilatedVcdC>();
        top->trace(tfp.get(), 99);
        tfp->open("soc.vcd");
    }
#endif
    if (uart.fd == 0) uart.open_pty();
    top->sw = sw;
    top->uart_rxd = 1;
    top->btn = 0;
    top->clk = 0;
    top->rst_n = 0;
    top->eval();

    unsigned long long cyc = 0;
    int result = -1;
    for (; cyc < max_cycles && !ctx->gotFinish(); cyc++) {
        if (cyc == 5) top->rst_n = 1;
        top->clk = 1; top->eval();
#if VM_TRACE
        if (tfp) tfp->dump(ctx->time());
#endif
        ctx->timeInc(5);
        top->clk = 0; top->eval();
#if VM_TRACE
        if (tfp) tfp->dump(ctx->time());
#endif
        ctx->timeInc(5);
        uart.tick(top->uart_txd);
        top->uart_rxd = uart.line_to_soc();
        if (top->console_we) { putchar(top->console_data); fflush(stdout); }
        if (top->scratch_we) { result = top->scratch; break; }
    }
    top->final();
#if VM_COVERAGE
    if (cov_file) ctx->coveragep()->write(cov_file);
#else
    (void)cov_file;
#endif
#if VM_TRACE
    if (tfp) tfp->close();
#endif
    if (result == 1) { printf("SIM PASS after %llu cycles\n", cyc); return 0; }
    if (result < 0)  printf("SIM TIMEOUT after %llu cycles\n", cyc);
    else             printf("SIM FAIL (scratch=0x%x) after %llu cycles\n", result, cyc);
    return 1;
}
