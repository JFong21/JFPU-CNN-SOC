// jfpu SoC port of CoreMark (fw/coremark/README.md): the wrapper around core_main.c's main,
// which fw/Makefile builds with -Dmain=coremark_main. It watches the benchmark's output for the
// three checksums of the standard 2K performance run (list, matrix, state), so a simulation
// run ends in SIM PASS only if they came out right. (CoreMark's own "Correct operation
// validated." never appears here: a run this short also fails its 10-second rule.) At the end
// it prints the cycles and the cache counters (guide 37).
#include "../soc.h"

int coremark_main(void);

static const char *const want[3] = {
    "[0]crclist       : 0xe714", "[0]crcmatrix     : 0x1fd7", "[0]crcstate      : 0x8e3a"
};
static char line[64];
static int len, ok_seen;

static int same(const char *a, const char *b) {
    while (*a && *a == *b) { a++; b++; }
    return *a == *b;
}

void cm_putc(char c) {
    putc_(c);
    if (c != '\n') {
        if (len < (int)sizeof line - 1) line[len++] = c;
        return;
    }
    line[len] = 0;
    len = 0;
    for (int i = 0; i < 3; i++) if (same(line, want[i])) ok_seen++;
}

void main(void) {
    REG(GPIO_BASE + 0x40) = 0;              // clear the cache counters
    uint32_t t0 = CYCLES;
    coremark_main();
    uint32_t t1 = CYCLES;
    puts_("cycles "); putdec(t1 - t0);
    puts_(" ifetch "); putdec(REG(GPIO_BASE + 0x40)); puts_(" imiss "); putdec(REG(GPIO_BASE + 0x44));
    puts_(" daccess "); putdec(REG(GPIO_BASE + 0x48)); puts_(" dmiss "); putdec(REG(GPIO_BASE + 0x4C));
    puts_(" dwb "); putdec(REG(GPIO_BASE + 0x50)); putc_('\n');
    SCRATCH = ok_seen == 3 ? SIM_PASS : SIM_FAIL;
    for (;;) ;
}
