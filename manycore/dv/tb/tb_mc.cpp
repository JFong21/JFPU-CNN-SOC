// Verilator testbench for the many-core chip (mc_soc): runs the clock, turns the UART pin into
// text on stdout, and stops at "DONE" or after +cycles=N (default 200 M).
//   +cycles=N    give up after N clocks (exit 2)
//   +trace       write mc.fst (built with --trace-fst)
#include "Vmc_soc.h"
#include "verilated.h"
#if VM_TRACE
#include "verilated_fst_c.h"
#endif
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#ifndef UART_DIV
#define UART_DIV 8
#endif

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    auto *m = new Vmc_soc;
    uint64_t maxc = 200000000ull;
    if (const char *a = Verilated::commandArgsPlusMatch("cycles="); a && a[0]) maxc = strtoull(a + 8, 0, 0);
#if VM_TRACE
    VerilatedFstC *tf = nullptr;
    if (Verilated::commandArgsPlusMatch("trace")[0]) {
        Verilated::traceEverOn(true);
        tf = new VerilatedFstC; m->trace(tf, 99); tf->open("mc.fst");
    }
#endif
    m->clk = 0; m->rst_n = 0; m->uart_rxd = 1;
    std::string line;
    int rx_state = 0, rx_cnt = 0, rx_bit = 0, rx_byte = 0;
    uint64_t cyc = 0;
    int rc = 2;
    for (; cyc < maxc; cyc++) {
        if (cyc == 10) m->rst_n = 1;
        m->clk = 1; m->eval();
#if VM_TRACE
        if (tf) tf->dump(cyc * 2);
#endif
        m->clk = 0; m->eval();
#if VM_TRACE
        if (tf) tf->dump(cyc * 2 + 1);
#endif
        // UART receiver: 8N1, UART_DIV clocks a bit, sampled mid-bit
        int txd = m->uart_txd;
        if (rx_state == 0) {
            if (!txd) { rx_state = 1; rx_cnt = UART_DIV / 2; }
        } else if (--rx_cnt == 0) {
            rx_cnt = UART_DIV;
            if (rx_state == 1) { if (txd) rx_state = 0; else { rx_state = 2; rx_bit = 0; rx_byte = 0; } }
            else if (rx_state == 2) {
                rx_byte |= txd << rx_bit;
                if (++rx_bit == 8) rx_state = 3;
            } else {
                rx_state = 0;
                putchar(rx_byte); fflush(stdout);
                if (rx_byte == '\n') {
                    if (line.find("DONE") != std::string::npos) { rc = 0; break; }
                    line.clear();
                } else line += (char)rx_byte;
            }
        }
    }
    fprintf(stderr, "\n[tb_mc] %s after %llu cycles\n", rc == 0 ? "DONE" : "TIMEOUT",
            (unsigned long long)cyc);
#if VM_TRACE
    if (tf) tf->close();
#endif
    m->final();
    delete m;
    return rc;
}
