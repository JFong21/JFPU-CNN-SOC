// main() for the coverage build of bf_tb (BF_VCOV=1 in dv/test_bf.py). It is Verilator's
// --binary main plus one thing: Verilator 5.020's generated main never writes coverage, so
// this one writes it to the file named by +cov=<file> once the simulation ends.
// The model class defaults to Vbf_tb; -CFLAGS -DVTOP=... -DVTOP_H=... picks another top.
#include "verilated.h"
#include "verilated_cov.h"
#ifndef VTOP
#define VTOP Vbf_tb
#define VTOP_H Vbf_tb.h
#endif
#define STR_(x) #x
#define STR(x) STR_(x)
#include STR(VTOP_H)

#include <cstring>
#include <memory>

int main(int argc, char** argv, char**) {
    const std::unique_ptr<VerilatedContext> contextp{new VerilatedContext};
    contextp->commandArgs(argc, argv);
    const std::unique_ptr<VTOP> topp{new VTOP{contextp.get()}};
    while (!contextp->gotFinish()) {
        topp->eval();
        if (!topp->eventsPending()) break;
        contextp->time(topp->nextTimeSlot());
    }
    topp->final();
    const char* arg = contextp->commandArgsPlusMatch("cov=");
    contextp->coveragep()->write(arg && *arg ? arg + std::strlen("+cov=") : "coverage.dat");
    return 0;
}
