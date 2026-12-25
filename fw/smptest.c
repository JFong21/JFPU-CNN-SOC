// Two-hart self-test (guide 42): runs from DDR2 on both harts of the HARTS = 2 SoC, through
// their coherent caches (rv32i_coh), and checks what makes the two harts one machine:
//
//   alive    hart 1 starts (fw/ddrboot.c parks it until main below writes its msip)
//   mp       message passing: data, then a flag, read by the other hart, which held old copies
//            of the data in its cache (invalidation must drop them); both directions
//   amoadd   both harts amoadd.w one counter
//   lrsc     both harts lr.w/sc.w one counter
//   mix      one hart lr.w/sc.w increments a counter while the other amoadd.w's it, with a
//            varying gap to sweep the race windows (each amo must kill the reservation),
//            then the other way round
//   lock     a spinlock (amoswap.w.aq, sw with release) around plain loads and stores
//   bytes    each hart stores to its own bytes of the same 16-byte line (write-through masks)
//   ipi      each hart interrupts the other through the CLINT's msip (inter-processor interrupt)
//   timer    each hart's own mtimecmp, at its own period
//   code     hart 0 rewrites a function hart 1 has already run; hart 1 runs the new one without
//            a fence.i (its instruction cache is snooped too)
//   speedup  one checksum over 64 KB: one hart, then both, cycles for each
//
// Hart 0 prints the results and ends the simulation (SCRATCH): SIM PASS if every check held.
#include "soc.h"
#include "irq.h"

#define NHARTS      2
#define CLINT_MSIP(h)       (*(volatile uint32_t *)(TIMER_BASE + 4u * (h)))
#define CLINT_CMP_LO(h)     (*(volatile uint32_t *)(TIMER_BASE + 0x4000u + 8u * (h)))
#define CLINT_CMP_HI(h)     (*(volatile uint32_t *)(TIMER_BASE + 0x4004u + 8u * (h)))

static inline uint32_t hartid(void) { return csr_read(mhartid); }

// ---- shared state (DDR2, cached on both harts)
static volatile uint32_t alive;
static volatile uint32_t errors[NHARTS];
static volatile uint32_t bar_cnt, bar_gen;

static void barrier(void) {
    uint32_t g = __atomic_load_n(&bar_gen, __ATOMIC_ACQUIRE);
    if (__atomic_fetch_add(&bar_cnt, 1, __ATOMIC_ACQ_REL) == NHARTS - 1) {
        bar_cnt = 0;
        __atomic_store_n(&bar_gen, g + 1, __ATOMIC_RELEASE);
    } else {
        while (__atomic_load_n(&bar_gen, __ATOMIC_ACQUIRE) == g) ;
    }
}

static void fail(uint32_t code) { errors[hartid()]++; (void)code; }

// ---- mp
#define MP_WORDS  64
#define MP_ROUNDS 200
static volatile uint32_t mp_data[MP_WORDS];
static volatile uint32_t mp_flag;

static void t_mp(uint32_t me) {
    for (uint32_t r = 0; r < MP_ROUNDS; r++) {
        uint32_t writer = r & 1, base = (r * 7) % (MP_WORDS - 4);
        if (me != writer) {                     // hold copies of what is about to change
            uint32_t s = 0;
            for (int i = 0; i < MP_WORDS; i++) s += mp_data[i];
            (void)s;
        }
        barrier();
        if (me == writer) {
            for (uint32_t i = 0; i < 4; i++) mp_data[base + i] = r * 1000u + i;
            __atomic_store_n(&mp_flag, r + 1, __ATOMIC_RELEASE);
        } else {
            while (__atomic_load_n(&mp_flag, __ATOMIC_ACQUIRE) != r + 1) ;
            for (uint32_t i = 0; i < 4; i++)
                if (mp_data[base + i] != r * 1000u + i) fail(0x100 + r);
        }
        barrier();
    }
}

// ---- amoadd, lrsc, lock, bytes
#define N_ATOM 2000
static volatile uint32_t cnt_amo, cnt_lrsc, cnt_lock, lock_word;
static volatile uint32_t pair_a, pair_b;
static volatile uint8_t  bytes[16] __attribute__((aligned(16)));

static void t_amo(void) {
    for (int i = 0; i < N_ATOM; i++) __atomic_fetch_add(&cnt_amo, 1, __ATOMIC_RELAXED);
}

static void t_lrsc(void) {
    for (int i = 0; i < N_ATOM; i++) {
        uint32_t v, fail_;
        __asm__ volatile(
            "1: lr.w   %0, (%2)\n"
            "   addi   %0, %0, 1\n"
            "   sc.w   %1, %0, (%2)\n"
            "   bnez   %1, 1b\n"
            : "=&r"(v), "=&r"(fail_) : "r"(&cnt_lrsc) : "memory");
    }
}

// ---- mix: lr/sc on one hart against amoadd on the other, the same word
static volatile uint32_t cnt_mix, mix_retry;
static inline void spin(uint32_t n) {
    __asm__ volatile("1: beqz %0, 2f\n addi %0, %0, -1\n j 1b\n 2:" : "+r"(n));
}
static void t_mix(uint32_t me, uint32_t lrsc_hart) {
    for (uint32_t i = 0; i < N_ATOM; i++) {
        if (me == lrsc_hart) {
            uint32_t v, fail_, n = 0;
            __asm__ volatile(
                "1: lr.w   %0, (%3)\n"
                "   addi   %0, %0, 1\n"
                "   sc.w   %1, %0, (%3)\n"
                "   beqz   %1, 2f\n"
                "   addi   %2, %2, 1\n"
                "   j      1b\n"
                "2:"
                : "=&r"(v), "=&r"(fail_), "+r"(n) : "r"(&cnt_mix) : "memory");
            mix_retry += n;
            spin(i % 5);
        } else {
            __atomic_fetch_add(&cnt_mix, 1, __ATOMIC_RELAXED);
            spin((i * 3) % 7);
        }
    }
}

static void t_lock(void) {
    for (int i = 0; i < N_ATOM; i++) {
        while (__sync_lock_test_and_set(&lock_word, 1)) ;
        // plain loads and stores, only safe under the lock: the pair must always agree
        uint32_t a = pair_a, b = pair_b;
        if (a != b) fail(0x200);
        cnt_lock = cnt_lock + 1;
        pair_a = a + 1;
        pair_b = b + 1;
        __sync_lock_release(&lock_word);
    }
}

static void t_bytes(uint32_t me) {
    for (int i = 0; i < N_ATOM; i++) bytes[me * 8 + (i & 7)]++;
}

// ---- ipi and timer: one trap handler for both
static volatile uint32_t ipi_cnt[NHARTS], tmr_cnt[NHARTS], tmr_bad[NHARTS];
static uint32_t tmr_period[NHARTS] = {37, 53};          // microseconds
static volatile uint32_t tmr_on[NHARTS];

static uint64_t mtime_now_(void) {
    uint32_t hi, lo;
    do { hi = MTIME_HI; lo = MTIME_LO; } while (MTIME_HI != hi);
    return ((uint64_t)hi << 32) | lo;
}
static void cmp_set(uint32_t h, uint64_t t) {
    CLINT_CMP_LO(h) = 0xFFFFFFFFu;
    CLINT_CMP_HI(h) = (uint32_t)(t >> 32);
    CLINT_CMP_LO(h) = (uint32_t)t;
}

__attribute__((interrupt("machine"), aligned(4)))
static void trap(void) {
    uint32_t me = hartid(), cause = csr_read(mcause);
    if (cause == (MCAUSE_IRQ | IRQ_SOFT)) {
        CLINT_MSIP(me) = 0;
        ipi_cnt[me]++;
    } else if (cause == (MCAUSE_IRQ | IRQ_TIMER)) {
        tmr_cnt[me]++;
        if (tmr_cnt[me] >= 5) { cmp_set(me, ~0ull); csr_clear(mie, MIE_MTIE); }
        else cmp_set(me, mtime_now_() + tmr_period[me]);
    } else {
        tmr_bad[me]++;
        for (;;) ;
    }
}

#define N_IPI 20
static void t_ipi(uint32_t me) {
    uint32_t other = me ^ 1;
    csr_set(mie, MIE_MSIE);
    barrier();
    // hart 0 sends first, then hart 1; each waits for the other to have taken each one
    for (uint32_t s = 0; s < NHARTS; s++) {
        if (me == s) {
            for (uint32_t k = 1; k <= N_IPI; k++) {
                CLINT_MSIP(other) = 1;
                while (ipi_cnt[other] != k) ;
            }
        }
        barrier();
    }
    csr_clear(mie, MIE_MSIE);
}

static void t_timer(uint32_t me) {
    tmr_cnt[me] = 0;
    cmp_set(me, mtime_now_() + tmr_period[me]);
    csr_set(mie, MIE_MTIE);
    while (tmr_cnt[me] < 5) ;
}

// ---- code: a function in DDR2 that returns N
static volatile uint32_t code[4] __attribute__((aligned(16)));
static void code_put(uint32_t n) {
    code[0] = 0x00000513u | (n << 20);      // addi a0, zero, n
    code[1] = 0x00008067u;                  // ret
}
static uint32_t code_call(void) { return ((uint32_t (*)(void))(uintptr_t)code)(); }
static volatile uint32_t code_seen[3];

// ---- speedup
#define SUM_WORDS (64 * 1024 / 4)
static uint32_t sum_buf[SUM_WORDS];
static volatile uint32_t sum_part[NHARTS];
static uint32_t sum_range(uint32_t lo, uint32_t hi) {
    uint32_t s = 0;
    for (uint32_t i = lo; i < hi; i++) s = (s << 1 | s >> 31) ^ (sum_buf[i] + i);
    return s;
}

static void check(const char *name, int ok) {
    puts_("smptest: "); puts_(name); puts_(ok ? " ok\n" : " FAIL\n");
    if (!ok) errors[0]++;
}

void main(uint32_t me) {
    csr_write(mtvec, (uint32_t)&trap);
    csr_set(mstatus, MSTATUS_MIE);          // each test turns on its own sources in mie
    if (me == 0) {
        puts_("smptest: two harts\n");
        for (uint32_t i = 0; i < SUM_WORDS; i++) sum_buf[i] = i * 2654435761u;
        __asm__ volatile ("fence w, w" ::: "memory");
        CLINT_MSIP(1) = 1;                  // let hart 1 out of fw/ddrboot.c
        while (alive != 0x1111u) ;
        check("alive", 1);
    } else {
        alive = 0x1111u;
    }

    barrier(); t_mp(me);    barrier();
    if (me == 0) check("mp", errors[0] == 0 && errors[1] == 0);
    barrier(); t_amo();     barrier();
    if (me == 0) check("amoadd", cnt_amo == NHARTS * N_ATOM);
    barrier(); t_lrsc();    barrier();
    if (me == 0) check("lrsc", cnt_lrsc == NHARTS * N_ATOM);
    barrier(); t_mix(me, 0); barrier(); t_mix(me, 1); barrier();
    if (me == 0) {
        check("mix", cnt_mix == 2 * NHARTS * N_ATOM);
        puts_("smptest: mix, sc failed and retried "); putdec(mix_retry); puts_(" times\n");
    }
    barrier(); t_lock();    barrier();
    if (me == 0) check("lock", cnt_lock == NHARTS * N_ATOM && pair_a == NHARTS * N_ATOM &&
                               errors[0] == 0 && errors[1] == 0);
    barrier(); t_bytes(me); barrier();
    if (me == 0) {
        int ok = 1;
        for (int i = 0; i < 16; i++) ok &= bytes[i] == (uint8_t)(N_ATOM / 8);
        check("bytes", ok);
    }
    barrier(); t_ipi(me);   barrier();
    if (me == 0) check("ipi", ipi_cnt[0] == N_IPI && ipi_cnt[1] == N_IPI);
    barrier(); t_timer(me); barrier();
    if (me == 0) check("timer", tmr_cnt[0] == 5 && tmr_cnt[1] == 5 && !tmr_bad[0] && !tmr_bad[1]);

    // code
    if (me == 0) { code_put(1); __asm__ volatile ("fence.i" ::: "memory"); }
    barrier();
    if (me == 1) { __asm__ volatile ("fence.i" ::: "memory"); code_seen[0] = code_call(); }
    barrier();
    if (me == 0) code_put(2);
    barrier();
    if (me == 1) code_seen[1] = code_call();     // no fence.i: the snoop dropped the old line
    barrier();
    if (me == 0) check("code", code_seen[0] == 1 && code_seen[1] == 2);

    // speedup: one hart, then both halves at once
    uint32_t t0 = 0, t1 = 0, t2 = 0, whole = 0;
    barrier();
    if (me == 0) { t0 = CYCLES; whole = sum_range(0, SUM_WORDS); t1 = CYCLES; }
    barrier();
    if (me == 0) t1 = CYCLES - t0, t2 = CYCLES;
    sum_part[me] = sum_range(me * SUM_WORDS / 2, (me + 1) * SUM_WORDS / 2);
    barrier();
    if (me == 0) {
        t2 = CYCLES - t2;
        // the two halves recombine: rotating the first half's sum by the second's length
        uint32_t s = sum_part[0];
        for (uint32_t i = 0; i < SUM_WORDS / 2; i++) s = s << 1 | s >> 31;
        // (the second half started from 0, so xor in its own sum)
        check("speedup", (s ^ sum_part[1]) == whole);
        puts_("smptest: 64 KB checksum, one hart "); putdec(t1);
        puts_(" cycles, two harts "); putdec(t2); puts_(" cycles\n");
    }

    barrier();
    if (me == 0) {
        int ok = errors[0] == 0 && errors[1] == 0;
        puts_(ok ? "smptest: PASS\n" : "smptest: FAIL\n");
        SCRATCH = ok ? SIM_PASS : SIM_FAIL;
    }
    for (;;) ;
}
