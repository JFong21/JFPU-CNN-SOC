// Verilator harness for gps_core alone: plays a recording into the sample port and runs a
// script of register accesses (what the firmware would do), printing what it reads. The
// Python tests (gps/dv/test_gps.py) write the scripts and check the output against the
// bit-exact model (gps/model/gpshw.py).
//
//   tb_gps_core RECORDING.bin SCRIPT
// script lines:
//   w ADDR DATA      register write
//   r ADDR           register read, prints "r ADDR DATA"
//   wait             until the acquisition engine and the snapshot capture are idle
//   run N            take samples (CTRL.run = 1) until N have been taken, reading every nav
//                    record ("rec HI LO") and measurement latch ("meas N {MEAS0 MEAS1} x 12")
//                    as they come; then CTRL.run = 0
//   clocks N         just clock
// Prints "clocks C" at the end.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <vector>
#include "Vgps_core.h"
#include "verilated.h"

static std::unique_ptr<Vgps_core> top;
static std::vector<unsigned char> rec;
static size_t rpos = 0;
static unsigned long long clocks = 0;

static void tick() {
    top->s_valid = rpos < rec.size();
    top->s_data = rpos < rec.size() ? rec[rpos] : 0;
    top->clk = 0;
    top->eval();
    bool took = top->s_ready;
    top->clk = 1;
    top->eval();
    if (took) rpos++;
    clocks++;
}

static unsigned rd(unsigned a) {
    top->stb = 1; top->we = 0; top->adr = a;
    tick();
    top->stb = 0;
    unsigned d = top->dat_r;        // with ack, for this one clock
    tick();
    return d;
}

static void wr(unsigned a, unsigned d) {
    top->stb = 1; top->we = 1; top->adr = a; top->dat_w = d;
    tick();
    top->stb = 0; top->we = 0;
    tick();
}

static void drain() {
    unsigned st = rd(0x008);
    while (st & 8) {
        unsigned hi = rd(0x080), lo = rd(0x084);
        printf("rec %08x %08x\n", hi, lo);
        st = rd(0x008);
    }
    if (st & 4) {
        unsigned n = rd(0x020);
        printf("meas %u", n);
        for (int k = 0; k < 12; k++) printf(" %08x %u", rd(0x104 + 16 * k), rd(0x108 + 16 * k));
        printf("\n");
        wr(0x01C, 1);
    }
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    if (argc < 3) { fprintf(stderr, "usage: tb_gps_core REC SCRIPT\n"); return 2; }
    FILE *f = fopen(argv[1], "rb");
    if (!f) { perror(argv[1]); return 2; }
    unsigned char buf[65536];
    size_t n;
    while ((n = fread(buf, 1, sizeof buf, f)) > 0) rec.insert(rec.end(), buf, buf + n);
    fclose(f);
    FILE *sc = fopen(argv[2], "r");
    if (!sc) { perror(argv[2]); return 2; }
    top.reset(new Vgps_core);
    top->src_can_wait = 1;
    top->rst_n = 0;
    for (int i = 0; i < 4; i++) tick();
    top->rst_n = 1;
    tick();
    char line[256];
    while (fgets(line, sizeof line, sc)) {
        char cmd[32];
        unsigned long long a = 0, d = 0;
        int k = sscanf(line, "%31s %lli %lli", cmd, &a, &d);
        if (k < 1 || cmd[0] == '#') continue;
        if (!strcmp(cmd, "w")) wr(a, d);
        else if (!strcmp(cmd, "r")) printf("r %llx %08x\n", a, rd(a));
        else if (!strcmp(cmd, "wait")) { while (rd(0x008) & 3) for (int i = 0; i < 64; i++) tick(); }
        else if (!strcmp(cmd, "clocks")) { for (unsigned long long i = 0; i < a; i++) tick(); }
        else if (!strcmp(cmd, "run")) {
            wr(0x004, 1);
            for (;;) {
                for (int i = 0; i < 256; i++) tick();
                drain();
                unsigned lo = rd(0x00C);
                if (lo >= a) break;
                if (rpos >= rec.size()) { fprintf(stderr, "recording ended\n"); break; }
            }
            wr(0x004, 0);
            for (int i = 0; i < 400; i++) tick();
            drain();
        }
        fflush(stdout);
    }
    printf("clocks %llu\n", clocks);
    top->final();
    top.reset();
    return 0;
}
