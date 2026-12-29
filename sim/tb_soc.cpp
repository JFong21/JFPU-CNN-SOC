// Verilator testbench for the whole SoC running real firmware.
//   soc_sim [+cycles=N] [+sw=0xHHHH] [+trace] [+pty] [+tcp=PORT] [+udp=PORT] [+uart_div=N]
//           [+uart_loop] [+cov=FILE] [+eth1x]
// +pty connects the SoC's UART to a pseudo-terminal and prints its path, so a real
// host program (host/cnn_host.py --port /dev/pts/N) can talk to the simulated board.
// +tcp=PORT does the same on a TCP socket at 127.0.0.1:PORT (pyserial "socket://..."), for
// systems whose ptys can't be put in raw mode (WSL1). A host can reconnect any number of times.
// +udp=PORT puts a PC on the Ethernet side (RMII, see EthModel) and a control channel on UDP
// 127.0.0.1:PORT; scripts/sys_test.py drives both.
// uart_div must match the UART_DIV the model was built with (the Makefile uses 16).
// +uart_loop sends every byte the SoC transmits straight back to it (fw/systest.c).
// A clause 22 PHY model answers MDIO reads (MdioModel). eth_clk runs at half the clock, or at the
// clock with +eth1x (the 50 MHz WireGuard board build, make wg-soc-test-50).
// +cov=FILE writes Verilator coverage there when the model was built with VCOV=1.
// +pdm=FILE plays a PDM microphone on pdm_dat[0] (the keyword spotter's mic, PROG=kws): one hex
// digit per mic clock, bit 0 = the line while pdm_clk is high, bit 1 = while it is low, each
// driven 20 ns after the clock edge (a MEMS mic's output delay). After the file the line holds 0.
// Prints the firmware's console output, ends when firmware writes SCRATCH
// (1 = pass, anything else = fail) or on timeout. Exit code 0 only on pass.
// SVAs in wb_checker / accel_top stop the run with an error if they fire.
// +tap=NAME puts a Linux TAP device (which must exist: `ip tuntap add NAME mode tap`) on the RMII
// pins instead (the Ethernet build, NIC=1, guide 45): every frame Linux sends out of NAME goes to
// the SoC, FCS added, and every frame the SoC sends with a good FCS goes to Linux. So Linux's
// own ping, nc or Python sockets talk to the program in the model (scripts/xv6_net_sim.py).
// Frames of EtherType 0x88B5 (IEEE "local experimental") are for the testbench, not the SoC:
// their payload is a tag and a frame, for the frames Linux can't send through a TAP device:
//   RAW! frame    exactly these bytes, FCS added, no padding to 60 (runts)
//   BAD! frame    padded to 60 as usual, with a broken FCS
//   CUT! n frame  the frame with its FCS, cut off after n (u16) bytes: carrier lost mid-frame
//   RST!          pulse the SoC's reset
// +jtag=PORT puts the SoC's JTAG pins on an OpenOCD remote_bitbang port (127.0.0.1:PORT), so
// OpenOCD + GDB can debug the running firmware (guide 36, dv/scripts/gdb_soc_test.sh). The run
// then goes on until OpenOCD quits (or +cycles), whatever the firmware writes to SCRATCH.
// +vga=DIR grabs every whole VGA frame off the pins (the graphics build, PROG=gfx, guide 39) into
// DIR/frameNNN.ppm, 640x480, each 4-bit colour x 17. vga_sof is high while pixel (0, 0) is out;
// a pixel lasts 4 clocks (25 MHz), so pixel (x, y) is sampled 4 (800 y + x) clocks after it rose.
// Built with -DDDR_CLK (the WMEM=1 detector, Makefile): ui_clk, the MIG's user clock that runs
// the DDR2 model, toggles at 81.25 MHz between the 100 MHz clk edges (DDR_UI_HALF_PS).
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <deque>
#include <algorithm>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <string>
#include <vector>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <linux/if_tun.h>
#include "Vsoc_top.h"
#include "verilated.h"
#include "jtag_bitbang.hpp"      // ip/riscv-core/tb
#include "tb_models.hpp"
#if VM_TRACE
#include "verilated_vcd_c.h"
#endif

// SIGUSR1 prints the cycle count and carries on: a host script that drives the model (xv6_sim.py)
// asks it when something it waits for shows up
static volatile sig_atomic_t g_report = 0;
static void on_usr1(int) { g_report = 1; }

int main(int argc, char **argv) {
    signal(SIGUSR1, on_usr1);
    auto ctx = std::make_unique<VerilatedContext>();
    ctx->commandArgs(argc, argv);
    auto top = std::make_unique<Vsoc_top>(ctx.get());

    unsigned long long max_cycles = 50000000ull;
    unsigned sw = 0x8000;                       // SW15 = simulation/batch mode
    bool trace = false;
    const char *cov_file = nullptr;
    UartModel uart;
    EthModel eth;
    int tcp_port = 0;
    MdioModel mdio;
    PdmModel pdm;
    bool pdm_on = false;
    JtagBitbang jtag;
    VgaGrab vga;
    bool max_set = false;
    bool eth1x = false;                         // +eth1x: eth_clk = clk (a 50 MHz board build, -clk_mhz 50)
    for (int i = 1; i < argc; i++) {
        if (!strncmp(argv[i], "+jtag=", 6))   jtag.listen_on(atoi(argv[i] + 6));
        if (!strncmp(argv[i], "+pdm=", 5))    { if (!pdm.open(argv[i] + 5)) return 2; pdm_on = true; }
        if (!strncmp(argv[i], "+tcp=", 5))    tcp_port = atoi(argv[i] + 5);
        if (!strncmp(argv[i], "+udp=", 5))    eth.open(atoi(argv[i] + 5));
        if (!strncmp(argv[i], "+tap=", 5))    eth.open_tap(argv[i] + 5);
        if (!strncmp(argv[i], "+cycles=", 8)) { max_cycles = strtoull(argv[i] + 8, nullptr, 0); max_set = true; }
        if (!strncmp(argv[i], "+sw=", 4))     sw = strtoul(argv[i] + 4, nullptr, 0);
        if (!strcmp(argv[i], "+trace"))       trace = true;
        if (!strcmp(argv[i], "+eth1x"))       eth1x = true;
        if (!strcmp(argv[i], "+pty"))         uart.fd = 0;
        if (!strncmp(argv[i], "+uart_div=", 10)) uart.div = atoi(argv[i] + 10);
        if (!strcmp(argv[i], "+uart_loop"))   uart.loop = true;
        if (!strncmp(argv[i], "+cov=", 5))    cov_file = argv[i] + 5;
        if (!strncmp(argv[i], "+vga=", 5))    { vga.dir = argv[i] + 5; vga.on = true; }
    }
    if (jtag.lfd >= 0 && !max_set) max_cycles = ~0ull;      // until the debugger is done
    jtag.hold = 6;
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
    if (tcp_port) uart.open_tcp(tcp_port);
    top->sw = sw;
    top->mav_rxd = 1;                 // the SAR slot's MAVLink line idles high
    top->mdio_i = 1;
    uint8_t digits[8];
    memset(digits, 0xFF, sizeof digits);
    top->uart_rxd = 1;
    top->btn = 0;
    top->mdio_i = 1;
    top->clk = 0;
    top->rst_n = 0;
    top->eval();

    unsigned long long cyc = 0;
    int result = -1;
#ifdef DDR_CLK
    const unsigned long long DDR_UI_HALF_PS = 6154;     // 12.308 ns: 81.25 MHz
    unsigned long long ui_next = DDR_UI_HALF_PS;
    top->ui_clk = 0;
    // every ui_clk edge up to and including time t (ps), before the clk edge at t
    auto ui_until = [&](unsigned long long t) {
        while (ui_next <= t) { top->ui_clk = !top->ui_clk; top->eval(); ui_next += DDR_UI_HALF_PS; }
    };
#else
    auto ui_until = [](unsigned long long) {};
#endif
    for (; cyc < max_cycles && !ctx->gotFinish(); cyc++) {
        if (g_report) { g_report = 0; printf("[cycle %llu]\n", cyc); fflush(stdout); }
        if (cyc == 5) top->rst_n = 1;
        if (eth.rst && --eth.rst == 0) top->rst_n = 1;
        else if (eth.rst) top->rst_n = 0;
        top->btn = eth.btn_hold > 0 ? (eth.btn_hold--, eth.btn) : 0;
        if (eth.sw >= 0) { top->sw = eth.sw; eth.sw = -1; }
        // 50 MHz: rising with every other clk edge, or with every one (+eth1x: clk is 50 MHz too)
        const bool eth_edge = eth1x || !(cyc & 1);
        top->eth_clk = eth_edge;
        if (eth.fd < 0 && eth.tap < 0) {             // no host: a few preamble-only dibits (no SFD, so no frame), then idle
            top->rmii_crs_dv = cyc >= 100 && cyc < 120;
            top->rmii_rxd = (cyc >= 100 && cyc < 120) ? ((cyc & 2) ? 1 : 2) : 0;
        }
        ui_until(cyc * 10000ULL);
        top->clk = 1; top->eval();
        if (eth_edge) eth.tx_sample(top->rmii_tx_en, top->rmii_txd);
        vga.tick(cyc, top->vga_sof, top->vga_r, top->vga_g, top->vga_b);
#if VM_TRACE
        if (tfp) tfp->dump(ctx->time());
#endif
        ctx->timeInc(5);
        ui_until(cyc * 10000ULL + 5000);
        top->clk = 0; if (eth1x) top->eth_clk = 0; top->eval();
#if VM_TRACE
        if (tfp) tfp->dump(ctx->time());
#endif
        ctx->timeInc(5);
        uart.tick(top->uart_txd);
        top->uart_rxd = uart.line_to_soc();
        if (jtag.lfd >= 0) {
            jtag.tick(top->jtag_tdo);
            top->jtag_tck = jtag.tck; top->jtag_tms = jtag.tms; top->jtag_tdi = jtag.tdi;
            if (jtag.quit) { result = 1; break; }
        }
        if (eth.fd >= 0 || eth.tap >= 0) {
            // RMII inputs change between eth_clk rising edges
            if (eth1x || (cyc & 1)) {
                uint8_t d = 0;
                if (!eth.rxq.empty()) { d = eth.rxq.front(); eth.rxq.pop_front(); }
                top->rmii_crs_dv = d >> 2;
                top->rmii_rxd = d & 3;
            }
            eth.rx_poll();
            for (int k = 0; k < 8; k++) if (!((top->an_n >> k) & 1)) digits[k] = top->seg_n;
            if (eth.get_pending) {
                eth.get_pending = false;
                std::string s = "ST";
                s += (char)(top->leds & 0xFF); s += (char)(top->leds >> 8);
                s.append((const char *)digits, 8);
                for (int k = 0; k < 8; k++) s += (char)(cyc >> (8 * k));
                eth.reply(s);
            }
            if (eth.end) { result = 1; break; }
        }
        mdio.tick(top->mdc, top->mdio_o, top->mdio_oe);
        top->mdio_i = mdio.line;
        if (pdm_on) top->pdm_dat = pdm.tick(top->pdm_clk);
        if (top->console_we) { putchar(top->console_data); fflush(stdout); }
        // with a host on +udp only END! ends the run: a stray 'Z' in a frame's pixels mustn't
        if (top->scratch_we && eth.fd < 0) {
            result = top->scratch;
            if (jtag.lfd < 0) break;
            printf("[scratch 0x%x at cycle %llu]\n", top->scratch, cyc); fflush(stdout);
        }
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
