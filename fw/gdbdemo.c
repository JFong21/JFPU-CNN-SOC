// The program GDB debugs over JTAG in `make gdb-test` (guide 36). It never ends:
// the debugger always has something running to halt. The same symbols as the core repo's
// tests/debug/gdb_demo.c, so the same GDB script (ip/riscv-core/tests/debug/gdb_test.py) checks
// it. The LEDs show the pass count, so on the board you can see it stop and go.
#include "soc.h"

volatile uint32_t counter;          // bumped every pass
volatile uint32_t watched;          // written every 8th pass: a watchpoint target
volatile uint32_t poked;            // the debugger writes this, the program copies it out
volatile uint32_t copy;
uint32_t table[8];

__attribute__((noinline)) uint32_t mix(uint32_t x)
{
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return x;
}

__attribute__((noinline)) void bump(uint32_t i)
{
    counter = counter + 1;
    table[i & 7] = mix(i);
    if ((i & 7) == 7)
        watched = i;
    copy = poked;
    LEDS = i;
}

int main(void)
{
    for (uint32_t i = 0;; i++)
        bump(i);
}
