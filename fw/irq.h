// Machine-mode traps, interrupts and the timer on jfpu_riscv (ip/riscv-core/docs/interrupts.md).
//
//   csr_read(mcause), csr_write(mtvec, x), csr_set(mie, MIE_MTIE), csr_clear(mstatus, MSTATUS_MIE)
//   irq_enable() / irq_disable()      mstatus.MIE, the global switch
//   mtime_now()                       the 64-bit microsecond counter (rv32i_timer)
//   timer_at(t)                       raise the timer interrupt once mtime >= t
//
// A handler is a plain C function with __attribute__((interrupt("machine"))): gcc saves every
// register it uses and ends it with mret. Put its address in mtvec (direct mode). Firmware
// built with this header needs _zicsr in its -march (fw/Makefile: rv32im_zicsr).
#pragma once
#include <stdint.h>

#define csr_read(csr) ({ uint32_t v_; __asm__ volatile("csrr %0, " #csr : "=r"(v_)); v_; })
// "memory": gcc may not move ordinary loads and stores across a CSR write, so code between
// irq_disable() and irq_enable() really runs with interrupts off
#define csr_write(csr, v) __asm__ volatile("csrw " #csr ", %0" :: "rK"(v) : "memory")
#define csr_set(csr, v)   __asm__ volatile("csrs " #csr ", %0" :: "rK"(v) : "memory")
#define csr_clear(csr, v) __asm__ volatile("csrc " #csr ", %0" :: "rK"(v) : "memory")

#define MSTATUS_MIE  (1u << 3)
#define MIE_MSIE     (1u << 3)          // software (msip)
#define MIE_MTIE     (1u << 7)          // timer (mtime >= mtimecmp)
#define MIE_MEIE     (1u << 11)         // external: the UART's RX_VALID on this SoC
#define MCAUSE_IRQ   0x80000000u
#define IRQ_SOFT     3u
#define IRQ_TIMER    7u
#define IRQ_EXT      11u
#define EXC_ILLEGAL  2u
#define EXC_EBREAK   3u
#define EXC_ECALL    11u

// the core's timer, CLINT layout at 0x1F00_0000. mtime counts microseconds on this SoC
// (soc_top sets TIMER_DIV = CLK_HZ / 1e6)
#define TIMER_BASE   0x1F000000u
#define MSIP         (*(volatile uint32_t *)(TIMER_BASE + 0x0000))
#define MTIMECMP_LO  (*(volatile uint32_t *)(TIMER_BASE + 0x4000))
#define MTIMECMP_HI  (*(volatile uint32_t *)(TIMER_BASE + 0x4004))
#define MTIME_LO     (*(volatile uint32_t *)(TIMER_BASE + 0xBFF8))
#define MTIME_HI     (*(volatile uint32_t *)(TIMER_BASE + 0xBFFC))

static inline void irq_enable(void)  { csr_set(mstatus, MSTATUS_MIE); }
static inline void irq_disable(void) { csr_clear(mstatus, MSTATUS_MIE); }

static inline uint64_t mtime_now(void) {
    uint32_t hi, lo;
    do {                                // the high word can tick between the two reads
        hi = MTIME_HI;
        lo = MTIME_LO;
    } while (hi != MTIME_HI);
    return ((uint64_t)hi << 32) | lo;
}

// the usual three-write sequence: never a moment where mtimecmp is below both values.
// Call it from the timer handler, or with the timer interrupt off: a handler that also writes
// mtimecmp could land between the three writes.
static inline void timer_at(uint64_t t) {
    MTIMECMP_HI = 0xFFFFFFFFu;
    MTIMECMP_LO = (uint32_t)t;
    MTIMECMP_HI = (uint32_t)(t >> 32);
}
static inline void timer_off(void) { MTIMECMP_HI = 0xFFFFFFFFu; }
