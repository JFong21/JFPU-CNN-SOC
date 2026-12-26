// Interrupts on the SoC: the first firmware here that reacts to events instead of polling.
//
// One trap handler (a C function, see irq.h) takes:
//   timer     a periodic tick from the core's timer, re-armed each time: uptime and the LEDs
//   external  the UART's "byte received": the handler drains the RX FIFO into a ring buffer
//   software  msip, raised by the program itself
//   ecall / illegal instruction   counted and stepped over
//
// In simulation (make run PROG=irqdemo, +uart_loop) it checks each of those and ends with
// SCRATCH = PASS. On the board it then keeps going: the 7-segment display counts seconds from
// the timer tick, LED 0 blinks at 1 Hz, and every byte typed at the UART is echoed back
// (from the main loop, which only ever looks at the ring buffer the interrupt filled).
#include "soc.h"
#include "irq.h"

#define TICK_US   100u                  // 10 kHz tick
#define RING      64u

static volatile uint32_t ticks, soft_hits, ecalls, illegals, last_tval;
static volatile uint32_t rx_count, rx_head, rx_tail, rx_dropped;
static volatile uint8_t  ring[RING];
static uint64_t next_tick;
static int errors;

static void fail(const char *what, uint32_t got, uint32_t want) {
    puts_("FAIL "); puts_(what); puts_(" got "); puthex(got); puts_(" want "); puthex(want);
    putc_('\n');
    errors++;
}
static void check(const char *what, uint32_t got, uint32_t want) {
    if (got != want) fail(what, got, want);
}

__attribute__((interrupt("machine"), aligned(4)))
static void trap_handler(void) {
    uint32_t cause = csr_read(mcause);
    if (cause & MCAUSE_IRQ) {
        switch (cause & 0xF) {
        case IRQ_TIMER:
            ticks++;
            next_tick += TICK_US;
            timer_at(next_tick);                    // also what clears the interrupt
            break;
        case IRQ_EXT:
            while (UART_STATUS & UART_RX_VALID) {   // reading DATA pops, and drops the line
                uint8_t c = (uint8_t)UART_DATA;
                if (rx_head - rx_tail == RING) {    // full: drop it rather than overwrite
                    rx_dropped++;
                    continue;
                }
                ring[rx_head % RING] = c;
                rx_head++;
                rx_count++;
            }
            break;
        case IRQ_SOFT:
            soft_hits++;
            MSIP = 0;
            break;
        }
    } else {
        if (cause == EXC_ECALL) ecalls++;
        else if (cause == EXC_ILLEGAL) { illegals++; last_tval = csr_read(mtval); }
        csr_write(mepc, csr_read(mepc) + 4);        // step over it
    }
}

static int ring_get(void) {
    if (rx_tail == rx_head) return -1;
    int c = ring[rx_tail % RING];
    rx_tail++;
    return c;
}

// noipa: gcc may not see that the result never changes and call it only once, so the loop
// below really does work for the interrupts to land in
__attribute__((noipa)) static uint32_t busy_work(uint32_t n) {            // something for the interrupts to land in
    uint32_t sum = 0;
    for (uint32_t i = 1; i <= n; i++) sum += i ^ (sum >> 3);
    return sum;
}

int main(void) {
    csr_write(mtvec, (uint32_t)&trap_handler);

    // synchronous traps: they don't care about MIE
    __asm__ volatile("ecall");
    __asm__ volatile("ecall");
    check("ecall", ecalls, 2);
    __asm__ volatile(".word 0x04b50533");           // R-type, funct7 0000010: no such extension
    check("illegal", illegals, 1);
    check("mtval", last_tval, 0x04b50533);
    puts_("traps ok\n");

    // software interrupt
    csr_write(mie, MIE_MSIE);
    irq_enable();
    MSIP = 1;
    for (volatile int i = 0; i < 4; i++) ;
    check("msip", soft_hits, 1);

    // the timer tick, while the main loop does work it must get right regardless
    uint32_t want = busy_work(3000);
    uint64_t t0 = mtime_now();
    next_tick = t0 + TICK_US;
    timer_at(next_tick);
    csr_set(mie, MIE_MTIE);
    uint32_t c0 = csr_read(mcycle), i0 = csr_read(minstret);
    uint32_t got = 0;
    while (ticks < 10) got = busy_work(3000);
    uint32_t c1 = csr_read(mcycle), i1 = csr_read(minstret);
    check("work under interrupts", got, want);
    uint32_t us = (uint32_t)(mtime_now() - t0);
    if (us < 10 * TICK_US) fail("10 ticks too soon, us", us, 10 * TICK_US);
    puts_("timer ok: "); putdec(ticks); puts_(" ticks in "); putdec(us); puts_(" us, ");
    putdec(c1 - c0); puts_(" cycles, "); putdec(i1 - i0); puts_(" instructions\n");

    // UART receive by interrupt: what we send comes back through the loopback
    csr_set(mie, MIE_MEIE);
    static const char msg[] = "interrupts!";
    for (const char *p = msg; *p; p++) uart_putc((uint8_t)*p);
    uint64_t deadline = mtime_now() + 5000;
    while (rx_count < sizeof msg - 1 && mtime_now() < deadline) ;
    check("rx count", rx_count, sizeof msg - 1);
    check("rx dropped", rx_dropped, 0);
    for (unsigned i = 0; i < sizeof msg - 1; i++) check("rx byte", (uint32_t)ring_get(), (uint8_t)msg[i]);
    puts_("uart rx ok\n");

    // csr_read(mip) shows a line that is high but not enabled
    csr_clear(mie, MIE_MSIE);
    MSIP = 1;
    (void)MSIP;                                     // read it back: the store has landed (a
                                                    // nop isn't enough on the dual-issue CPU, guide 48:
                                                    // the store and the nop go as a pair)
    check("mip.MSIP", csr_read(mip) & MIE_MSIE, MIE_MSIE);
    MSIP = 0;
    check("no soft irq while masked", soft_hits, 1);

    if (errors) { puts_("irqdemo FAIL\n"); SCRATCH = SIM_FAIL; }
    else        { puts_("irqdemo PASS\n"); SCRATCH = SIM_PASS; }

    // the board from here on (simulation has stopped at the SCRATCH write)
    uint32_t sec = 0, last = ticks;
    for (;;) {
        if (ticks - last >= 1000000u / TICK_US) {           // a second of ticks
            last += 1000000u / TICK_US;
            sec++;
            SEG7 = sec;
            LEDS ^= 1u;
        }
        int c = ring_get();
        if (c >= 0) uart_putc((uint8_t)c);
        __asm__ volatile("wfi");                            // a nop on this core
    }
}
