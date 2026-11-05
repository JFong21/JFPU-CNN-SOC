// Verilator testbench for the whole SoC running real firmware.
//   soc_sim [+cycles=N] [+sw=0xHHHH] [+trace]
// Prints the firmware's console output, ends when firmware writes SCRATCH
// (1 = pass, anything else = fail) or on timeout. Exit code 0 only on pass.
// SVAs in wb_checker / accel_top stop the run with an error if they fire.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include "Vsoc_top.h"
#include "verilated.h"
#if VM_TRACE
#include "verilated_vcd_c.h"
#endif

int main(int argc, char **argv) {
    auto ctx = std::make_unique<VerilatedContext>();
    ctx->commandArgs(argc, argv);
    auto top = std::make_unique<Vsoc_top>(ctx.get());

    unsigned long long max_cycles = 50000000ull;
    unsigned sw = 0x8000;                       // SW15 = simulation/batch mode
    bool trace = false;
    for (int i = 1; i < argc; i++) {
        if (!strncmp(argv[i], "+cycles=", 8)) max_cycles = strtoull(argv[i] + 8, nullptr, 0);
        if (!strncmp(argv[i], "+sw=", 4))     sw = strtoul(argv[i] + 4, nullptr, 0);
        if (!strcmp(argv[i], "+trace"))       trace = true;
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
    top->sw = sw;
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
        if (top->console_we) { putchar(top->console_data); fflush(stdout); }
        if (top->scratch_we) { result = top->scratch; break; }
    }
    top->final();
#if VM_TRACE
    if (tfp) tfp->close();
#endif
    if (result == 1) { printf("SIM PASS after %llu cycles\n", cyc); return 0; }
    if (result < 0)  printf("SIM TIMEOUT after %llu cycles\n", cyc);
    else             printf("SIM FAIL (scratch=0x%x) after %llu cycles\n", result, cyc);
    return 1;
}
