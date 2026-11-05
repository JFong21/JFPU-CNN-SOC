// M0 bring-up: count on the 7-segment display and the LEDs, and check the bus.
// The display shows a decimal count, about 10 per second on the board. In
// simulation (SW15 up) it checks every slave answers and then ends the run.
#include "soc.h"

static uint32_t to_bcd(uint32_t v) {          // 8 BCD digits by double dabble
    uint32_t bcd = 0;
    for (int i = 31; i >= 0; i--) {
        for (int d = 0; d < 8; d++)
            if (((bcd >> (4 * d)) & 0xF) >= 5) bcd += 3u << (4 * d);
        bcd = (bcd << 1) | ((v >> i) & 1);
    }
    return bcd;
}

static int bus_check(void) {
    int bad = 0;
    LEDS = 0xA5A5;
    if (LEDS != 0xA5A5) { puts_("LEDS readback\n"); bad++; }
    SCRATCH;                                         // no-op read
    if (REG(0x10F00000u) != 0xDEADBEEFu) { puts_("default slave\n"); bad++; }
    if (REG(GPIO_BASE + 0x1000) != 0xDEADBEEFu) { puts_("gpio window\n"); bad++; }
    uint32_t t0 = CYCLES, t1 = CYCLES;
    if (t1 == t0) { puts_("cycle counter\n"); bad++; }
    ACC_W_BASE = 0x123;
    if (ACC_W_BASE != 0x123) { puts_("accel csr\n"); bad++; }
    ACC_W_BASE = 0;
    if (ACC_STATUS & STATUS_BUSY) { puts_("accel busy\n"); bad++; }
    return bad;
}

void main(void) {
    int sim = (SWITCHES >> 15) & 1;
    int bad = bus_check();
    if (sim) {
        puts_(bad ? "count: FAIL\n" : "count: bus check ok\n");
        SEG7 = to_bcd(1234);
        SCRATCH = bad ? SIM_FAIL : SIM_PASS;
        for (;;) ;
    }
    uint32_t n = 0, last = CYCLES;
    SEG7_BLANK = 0;
    for (;;) {
        if (CYCLES - last >= 10000000u) {            // 100 ms at 100 MHz
            last += 10000000u;
            n++;
            SEG7 = to_bcd(n);
            LEDS = bad ? 0x8000u : (n & 0xFFFF);
        }
    }
}
