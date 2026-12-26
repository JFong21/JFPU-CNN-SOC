// FreeRTOS on jfpu_riscv: several tasks sharing the core on the CNN SoC, switched by the CLINT
// timer's tick and by the UART's interrupt (docs/learn/33-freertos.md).
//
//   priority 4  monitor   (simulation) waits for the others, checks everything, ends the run
//   priority 3  uart      bytes from the UART interrupt through a queue: the self-test's lines
//                         in simulation, a tiny shell on the board ('s' stats, 'r' rerun)
//   priority 2  beat      wakes every 10 ms on the dot (xTaskDelayUntil), blinks LED 0
//   priority 2  sender    (simulation) sends "ping N" lines out of the UART, +uart_loop
//                         brings them back in
//   priority 1  infer     the 100 MNIST ROM images through the accelerator, scores checked
//                         bit exact against the integer model
//   priority 1  hog       CRC-32 of the whole image ROM, bit by bit: pure CPU, never blocks
//   priority 1  regtest_yield, regtest_preempt   every register checked forever (rtos/regtest.S)
//   priority 1  fregtest_yield, fregtest_preempt   rtos_f only (the F build: RTOS_FPU, and the
//                         port's configENABLE_FPU): every FP register, frm and fflags checked
//                         forever (rtos/fregtest.S)
//   priority 0  idle      the kernel's
//
// infer, hog and regtest_preempt never block, so at priority 1 the only thing that moves the
// CPU between them is the 1 ms tick (configUSE_TIME_SLICING): each gets a turn, round robin.
// Everything above them preempts them the moment it has work.
//
// Simulation: make run PROG=rtos (SW15 up, +uart_loop). Board: SW15 down, UART at 1 Mbaud;
// the 7-segment display shows correct/100 and inference rounds, LED 0 blinks at 2 Hz.
#include "soc.h"
#include "irq.h"
#include "model_params.h"
#include "golden_scores.h"
#include "accel.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#define PRIO_MON    4
#define PRIO_UART   3
#define PRIO_BEAT   2
#define PRIO_SEND   2
#define PRIO_WORK   1

#define BEAT_MS     10
#define PINGS       12
#define BEATS_MIN   20                  // the monitor wants at least this many on-time beats

// stack sizes in words (fw/rtos.c's own high-water marks: the stats table, 'free' column)
#define STK_MON     160
#define STK_UART    192
#define STK_BEAT    128
#define STK_SEND    128
#define STK_INFER   192
#define STK_HOG     128
#define STK_REG     96

static int sim;                         // SW15 at boot: the self-test, else the board

// ---- output: the simulation console, or the UART on the board, one task at a time -------
static StaticSemaphore_t out_lock_buf;
static SemaphoreHandle_t out_lock;

static void out_c(char c) {
    if (sim) CONSOLE = (uint8_t)c;
    else {
        if (c == '\n') uart_putc('\r');
        uart_putc((uint8_t)c);
    }
}
static void out_s(const char *s) { while (*s) out_c(*s++); }
static void out_d(uint32_t v) {
    char b[10];
    int n = 0;
    do { b[n++] = (char)('0' + v % 10); v /= 10; } while (v);
    while (n) out_c(b[--n]);
}
static void out_x(uint32_t v) {
    for (int i = 28; i >= 0; i -= 4) out_c("0123456789abcdef"[(v >> i) & 0xF]);
}
static void out_pad(uint32_t v, int width) {    // right-aligned decimal
    int n = 1;
    for (uint32_t t = v; t >= 10; t /= 10) n++;
    while (n++ < width) out_c(' ');
    out_d(v);
}
static void lock(void)   { xSemaphoreTake(out_lock, portMAX_DELAY); }
static void unlock(void) { xSemaphoreGive(out_lock); }

// ---- failures: the kernel's assert, stack overflow, an unexpected trap --------------------
static void die(void) {
    if (sim) SCRATCH = SIM_FAIL;
    taskDISABLE_INTERRUPTS();
    for (;;) LEDS = 0xDEAD;
}

void rtos_assert_failed(const char *file, int line) {
    taskDISABLE_INTERRUPTS();
    out_s("ASSERT "); out_s(file); out_c(':'); out_d((uint32_t)line); out_c('\n');
    die();
}

void vApplicationStackOverflowHook(TaskHandle_t t, char *name) {
    (void)t;
    out_s("STACK OVERFLOW in "); out_s(name); out_c('\n');
    die();
}

// called by the port's trap handler for every exception but ecall (which is the yield),
// on the interrupt stack, with interrupts off
void freertos_risc_v_application_exception_handler(uint32_t mcause) {
    out_s("TRAP mcause "); out_x(mcause); out_s(" mepc "); out_x(csr_read(mepc));
    out_s(" mtval "); out_x(csr_read(mtval)); out_c('\n');
    die();
}

// ---- the UART interrupt: received bytes into a queue, stamped with the cycle counter --------
typedef struct { uint32_t stamp; uint32_t c; } rx_item_t;
#define RXQ_LEN 32
static StaticQueue_t rxq_buf;
static uint8_t rxq_store[RXQ_LEN * sizeof(rx_item_t)];
static QueueHandle_t rxq;
static volatile uint32_t rx_dropped, stray_irqs;

// the port calls this for every interrupt that isn't its own timer tick (a0 = mcause)
void freertos_risc_v_application_interrupt_handler(uint32_t mcause) {
    BaseType_t woken = pdFALSE;
    if ((mcause & 0xF) == IRQ_EXT) {
        uint32_t now = csr_read(mcycle);
        while (UART_STATUS & UART_RX_VALID) {           // reading DATA pops and drops the line
            rx_item_t it = { now, UART_DATA & 0xFF };
            if (xQueueSendFromISR(rxq, &it, &woken) != pdPASS) rx_dropped++;
        }
    } else {                                            // msip: nobody here raises it
        stray_irqs++;
        MSIP = 0;
    }
    // a task waiting on the queue outranks whoever was interrupted: switch straight to it
    // (the port's trap handler restores whatever pxCurrentTCB is now)
    portYIELD_FROM_ISR(woken);
}

// ---- tasks ---------------------------------------------------------------------------------
static TaskHandle_t h_mon, h_uart, h_beat, h_send, h_infer, h_hog, h_rty, h_rtp;
#ifdef RTOS_FPU
static TaskHandle_t h_frp;
#endif
#define DONE_INFER  0x1u                // monitor's notification bits
#define DONE_HOG    0x2u
#define DONE_UART   0x4u
#define DONE_BEAT   0x8u
static void tell_monitor(uint32_t bit) { if (h_mon) xTaskNotify(h_mon, bit, eSetBits); }

// context switches; how often a task that never blocks mid-work lost the CPU anyway (to the
// tick, or to a higher priority task an interrupt woke); and time slices: the CPU going
// straight from one of those busy priority 1 tasks to another priority 1 task. Only the tick's
// time slicing does that: a higher priority task waking would come in between, and
// regtest_yield's own yields don't count (it isn't busy-flagged)
static volatile uint32_t switches, pre_infer, pre_hog, pre_rtp, slices;
#ifdef RTOS_FPU
static volatile uint32_t pre_frp;                       // fregtest_preempt's switches out
#endif
static volatile int infer_busy, hog_busy;
static void *out_busy;                                  // the busy task just switched out, if any
#ifdef RTOS_FPU
static TaskHandle_t h_fry;
static int work(void *tcb) { return tcb == h_infer || tcb == h_hog || tcb == h_rtp || tcb == h_rty ||
                                    tcb == h_frp || tcb == h_fry; }
#else
static int work(void *tcb) { return tcb == h_infer || tcb == h_hog || tcb == h_rtp || tcb == h_rty; }
#endif
void rtos_switched_out(void *tcb) {
    out_busy = 0;
    if (tcb == h_infer && infer_busy) { pre_infer++; out_busy = tcb; }
    if (tcb == h_hog && hog_busy)     { pre_hog++;   out_busy = tcb; }
    if (tcb == h_rtp)                 { pre_rtp++;   out_busy = tcb; }
#ifdef RTOS_FPU
    if (tcb == h_frp)                 { pre_frp++; }
#endif
}
void rtos_switched_in(void *tcb) {
    switches++;
    if (out_busy && tcb != out_busy && work(tcb)) slices++;
}

// -- infer: the accelerator, image by image ------------------------------------------------
static const layer_desc_t L_CONV1 = CONV1_DESC;
static const layer_desc_t L_CONV2 = CONV2_DESC;
static const layer_desc_t L_FC    = FC_DESC;
static volatile uint32_t inf_done, inf_correct, inf_mismatch, inf_errors, inf_rounds, inf_us;

static void maxpool_2x2(uint32_t src, uint32_t dst, int h, int w, int c) {
    volatile int8_t *in = (volatile int8_t *)src, *out = (volatile int8_t *)dst;
    for (int ch = 0; ch < c; ch++, in += h * w)
        for (int oy = 0; oy < h / 2; oy++)
            for (int ox = 0; ox < w / 2; ox++) {
                volatile int8_t *p = in + 2 * oy * w + 2 * ox;
                int8_t m = p[0];
                if (p[1] > m) m = p[1];
                if (p[w] > m) m = p[w];
                if (p[w + 1] > m) m = p[w + 1];
                *out++ = m;
            }
}

static void infer_task(void *arg) {
    (void)arg;
    for (;;) {
        uint32_t t0 = MTIME_LO, correct = 0, mismatch = 0;
        infer_busy = 1;
        for (uint32_t i = 0; i < N_IMAGES; i++) {
            volatile uint32_t *s = (volatile uint32_t *)(IMG_ROM + i * IMG_BYTES);
            volatile uint32_t *d = (volatile uint32_t *)ACT_BUF0;
            for (int k = 0; k < IMG_BYTES / 4; k++) d[k] = s[k];
            // a layer takes ~40 us: polled. Yielding here would hand the rest of a 1 ms time
            // slice to hog or regtest_preempt every layer (guide 33: why accelerators want
            // a done interrupt)
            if (run_layer(&L_CONV1)) inf_errors++;
            maxpool_2x2(ACT_BUF1, ACT_BUF0, 26, 26, 8);
            if (run_layer(&L_CONV2)) inf_errors++;
            maxpool_2x2(ACT_BUF1, ACT_BUF0, 11, 11, 16);
            if (run_layer(&L_FC)) inf_errors++;
            int best = 0, same = 1;
            for (int k = 0; k < N_CLASSES; k++) {
                int32_t sc = (int32_t)ACC_SCORE(k);
                if (sc != golden_scores[i][k]) same = 0;
                if (sc > (int32_t)ACC_SCORE(best)) best = k;
            }
            if (!same) mismatch++;
            if (best == test_labels[i]) correct++;
            inf_done = i + 1;
            SEG7 = (inf_rounds << 16) | (inf_done << 8) | (correct & 0xFF);
        }
        infer_busy = 0;
        inf_us = MTIME_LO - t0;
        inf_correct = correct;
        inf_mismatch = mismatch;
        inf_rounds++;
        tell_monitor(DONE_INFER);
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);        // the shell's 'r' runs it again
    }
}

// -- hog: pure CPU ----------------------------------------------------------------------------
#define ROM_WORDS (N_IMAGES * IMG_BYTES / 4)
static uint32_t crc_ref;
static volatile uint32_t hog_passes, hog_bad, hog_last, hog_us;

static uint32_t crc32_rom(void) {                    // bit by bit, on purpose: ~6M cycles
    volatile uint32_t *p = (volatile uint32_t *)IMG_ROM;
    uint32_t c = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < ROM_WORDS; i++) {
        uint32_t w = p[i];
        for (int b = 0; b < 4; b++, w >>= 8) {
            c ^= w & 0xFF;
            for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & -(c & 1));
        }
    }
    return ~c;
}

static void hog_task(void *arg) {
    (void)arg;
    for (;;) {
        uint32_t t0 = MTIME_LO;
        hog_busy = 1;
        uint32_t c = crc32_rom();
        hog_busy = 0;
        hog_us = MTIME_LO - t0;
        hog_last = c;
        if (c != crc_ref) hog_bad++;
        hog_passes++;
        tell_monitor(DONE_HOG);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

// -- regtest: rtos/regtest.S -------------------------------------------------------------------
typedef struct { volatile uint32_t passes, errors; } regtest_t;
static regtest_t rt_yield, rt_preempt;
void regtest_yield(void *);
void regtest_preempt(void *);
#ifdef RTOS_FPU
typedef struct { volatile uint32_t passes, errors, got, want; } fregtest_t;
static fregtest_t frt_yield, frt_preempt;
void fregtest_yield(void *);
void fregtest_preempt(void *);
#define STK_FREG    (STK_REG + 40)      // + the port's FP context: f0-f31 and fcsr
#endif

// -- beat: a periodic task, and how late it wakes ------------------------------------------
static volatile uint32_t beats, beat_late_max;

extern uint64_t ullNextTime;                            // the port's (port.c)
// one tick in mtime counts: the port's own step (configCPU_CLOCK_HZ is mtime's rate, 1 MHz)
#define TICK_MTIME  (configCPU_CLOCK_HZ / configTICK_RATE_HZ)

static void beat_task(void *arg) {
    (void)arg;
    // when tick 0 was, in mtime: the port keeps ullNextTime two ticks ahead of the tick count
    // (mtimecmp holds the next tick, ullNextTime the one after), so tick k is at
    // base + k * TICK_MTIME. Read both with interrupts off so no tick lands in between
    taskENTER_CRITICAL();
    uint32_t base = (uint32_t)ullNextTime - (2u + xTaskGetTickCount()) * TICK_MTIME;
    taskEXIT_CRITICAL();
    TickType_t last = xTaskGetTickCount();
    for (uint32_t n = 1;; n++) {
        xTaskDelayUntil(&last, pdMS_TO_TICKS(BEAT_MS));
        // how long after its tick's interrupt this task got the CPU: the tick handler, the
        // switch, and anything of higher priority that was running (uart)
        uint32_t late = MTIME_LO - (base + last * TICK_MTIME);
        if (late > beat_late_max) beat_late_max = late;
        beats = n;
        if (n % 25 == 0) LEDS ^= 1u;                    // 4 toggles a second: 2 Hz blink
        if (n == BEATS_MIN) tell_monitor(DONE_BEAT);
    }
}

// -- uart: the queue's consumer ----------------------------------------------------------------
static volatile uint32_t rx_bytes, rx_lines, rx_bad, rx_lat_max, rx_lat_sum, rx_first;

static int fmt_ping(char *b, uint32_t n) {             // "ping <n>\n"
    int k = 0;
    const char *p = "ping ";
    while (*p) b[k++] = *p++;
    char t[10];
    int m = 0;
    do { t[m++] = (char)('0' + n % 10); n /= 10; } while (n);
    while (m) b[k++] = t[--m];
    b[k++] = '\n';
    return k;
}

static void print_stats(void);

static void uart_task(void *arg) {
    (void)arg;
    char want[16];
    int wlen = fmt_ping(want, 0), pos = 0;
    for (;;) {
        rx_item_t it;
        xQueueReceive(rxq, &it, portMAX_DELAY);
        uint32_t lat = csr_read(mcycle) - it.stamp;     // interrupt -> this task, in cycles
        rx_bytes++;
        if (sim) {
            // the first byte of a line comes alone (sender_task) and finds this task asleep
            // and the queue empty: it measures the interrupt -> queue -> switch -> task path.
            // The rest arrive every 160 cycles (UART_DIV = 16 in simulation), faster than one
            // byte's trip through the kernel, so they queue up behind each other
            if (pos == 0) {
                rx_first++;
                rx_lat_sum += lat;
                if (lat > rx_lat_max) rx_lat_max = lat;
            }                                      // the sender's lines, back through the loop
            if (pos >= wlen || (char)it.c != want[pos]) rx_bad++;
            if (++pos == wlen) {
                pos = 0;
                rx_lines++;
                wlen = fmt_ping(want, rx_lines);
                if (rx_lines == PINGS) tell_monitor(DONE_UART);
            }
        } else if (it.c == 's') {
            print_stats();
        } else if (it.c == 'r') {
            xTaskNotifyGive(h_infer);
        } else {
            lock(); out_c((char)it.c); unlock();        // echo
        }
    }
}

static void sender_task(void *arg) {
    (void)arg;
    char b[16];
    for (uint32_t n = 0; n < PINGS; n++) {
        int len = fmt_ping(b, n);
        // the first byte alone, then the rest a tick later: the uart task times that lone
        // byte's trip from the interrupt with nothing else in the way
        uart_putc((uint8_t)b[0]);
        vTaskDelay(1);
        for (int i = 1; i < len; i++) uart_putc((uint8_t)b[i]);
        vTaskDelay(pdMS_TO_TICKS(7));                   // lands at a different phase each time
    }
    vTaskSuspend(NULL);
}

// ---- the stats table -----------------------------------------------------------------------
#ifdef RTOS_FPU
#define MAX_TASKS 12
#else
#define MAX_TASKS 10
#endif
static TaskStatus_t ts[MAX_TASKS];

static void print_stats(void) {
    uint32_t total;
    UBaseType_t n = uxTaskGetSystemState(ts, MAX_TASKS, &total);
    total /= 1000;                                      // per mille, in 32 bits (no libgcc divide)
    if (!total) total = 1;
    lock();
    out_s("task      prio   cpu us    cpu%  stack free (words)\n");
    for (UBaseType_t i = 0; i < n; i++) {
        const char *nm = ts[i].pcTaskName;
        int len = 0;
        out_s(nm);
        while (nm[len]) len++;
        while (len++ < 10) out_c(' ');
        out_pad(ts[i].uxCurrentPriority, 4);
        out_pad(ts[i].ulRunTimeCounter, 9);
        uint32_t pm = ts[i].ulRunTimeCounter / total;
        out_pad(pm / 10, 6); out_c('.'); out_d(pm % 10);
        out_pad(ts[i].usStackHighWaterMark, 8);
        out_c('\n');
    }
    out_s("ticks "); out_d(xTaskGetTickCount()); out_s(", context switches "); out_d(switches);
    out_s(", preempted while busy: infer "); out_d(pre_infer); out_s(" hog "); out_d(pre_hog);
    out_s(" regtest_preempt "); out_d(pre_rtp); out_s(", time slices "); out_d(slices); out_c('\n');
    unlock();
}

// -- the interrupt stack: main()'s old stack, painted before the scheduler starts ----------------
// Every trap switches to the top of RAM (__freertos_irq_stack_top = _stack_top, fw/Makefile), so
// the space between the end of .bss and main's frame is what the handlers have. main paints it;
// the deepest byte that changed shows how much was ever used, by main or by any handler
extern char _end[], _stack_top[];
#define PAINT 0xEEu
static uint32_t isr_stack_used(void) {
    volatile uint8_t *p = (volatile uint8_t *)_end;
    while (p < (volatile uint8_t *)_stack_top && *p == PAINT) p++;
    return (uint32_t)(_stack_top - (char *)p);
}

// -- does a critical section really keep the tick out? ---------------------------------------------
// Everything the kernel does to its lists relies on taskENTER_CRITICAL masking interrupts. A port
// that got that wrong would still pass almost everything else here (a race needs an interrupt in
// a window of a few instructions), so ask directly: spin 1.5 ticks with interrupts off and the
// tick count must not move. On leaving, the pending tick comes in and the count catches up
static uint32_t crit_ticks_moved(void) {
    taskENTER_CRITICAL();
    TickType_t t0 = xTaskGetTickCount();
    uint32_t m0 = MTIME_LO;
    while (MTIME_LO - m0 < TICK_MTIME * 3 / 2) ;
    TickType_t t1 = xTaskGetTickCount();
    taskEXIT_CRITICAL();
    return t1 - t0;
}

// -- monitor: the self-test's verdict ------------------------------------------------------------
static int errors;
static uint32_t golden_correct(void) {              // what the integer model gets right
    uint32_t n = 0;
    for (int i = 0; i < N_IMAGES; i++) n += golden_preds[i] == test_labels[i];
    return n;
}
static void check(int ok, const char *what, uint32_t got) {
    out_s(ok ? "  ok   " : "  FAIL "); out_s(what); out_s(": "); out_d(got); out_c('\n');
    if (!ok) errors++;
}

static void monitor_task(void *arg) {
    (void)arg;
    uint32_t got = 0, bits;
    const uint32_t all = DONE_INFER | DONE_HOG | DONE_UART | DONE_BEAT;
    // everything takes ~220 ms of simulated time; give up at 600 ms and report what's missing
    TickType_t start = xTaskGetTickCount(), limit = pdMS_TO_TICKS(600);
    while ((got & all) != all) {
        TickType_t used = xTaskGetTickCount() - start;
        if (used >= limit || xTaskNotifyWait(0, all, &bits, limit - used) != pdPASS) break;
        got |= bits;
        lock();
        if (bits & DONE_HOG)   { out_s("hog: ROM CRC "); out_x(hog_last); out_s(" in "); out_d(hog_us); out_s(" us\n"); }
        if (bits & DONE_INFER) { out_s("infer: 100 images in "); out_d(inf_us); out_s(" us\n"); }
        if (bits & DONE_UART)  { out_s("uart: all lines back\n"); }
        if (bits & DONE_BEAT)  { out_s("beat: "); out_d(BEATS_MIN); out_s(" beats\n"); }
        unlock();
    }
    // let the priority 1 tasks run a few more slices so both regtests are seen going
    uint32_t y0 = rt_yield.passes, p0 = rt_preempt.passes;
#ifdef RTOS_FPU
    uint32_t fy0 = frt_yield.passes, fp0 = frt_preempt.passes;
#endif
    vTaskDelay(pdMS_TO_TICKS(5));
    print_stats();
    uint32_t late_max = beat_late_max;              // before the critical section test delays it
    TickType_t c0 = xTaskGetTickCount();
    uint32_t crit_moved = crit_ticks_moved();
    vTaskDelay(1);
    uint32_t crit_after = xTaskGetTickCount() - c0; // 1.5 ticks spun + 1 slept: 2 or 3

    lock();
    out_s("checks:\n");
    check((got & all) == all, "every task finished (bits)", got);
    check(inf_correct == golden_correct(), "infer correct labels", inf_correct);
    check(inf_mismatch == 0, "infer score mismatches vs integer model", inf_mismatch);
    check(inf_errors == 0, "infer accelerator errors", inf_errors);
    check(pre_infer > 10, "infer preempted while busy", pre_infer);
    check(hog_passes >= 1 && hog_bad == 0, "hog CRC passes, all equal to the reference", hog_passes);
    check(pre_hog > 10, "hog preempted while busy", pre_hog);
    check(rt_yield.errors == 0 && rt_yield.passes > y0, "regtest_yield passes, no register lost", rt_yield.passes);
    check(rt_preempt.errors == 0 && rt_preempt.passes > p0, "regtest_preempt passes, no register lost", rt_preempt.passes);
    check(pre_rtp > 10, "regtest_preempt preempted mid-check", pre_rtp);
#ifdef RTOS_FPU
    check(frt_yield.errors == 0 && frt_yield.passes > fy0, "fregtest_yield passes, no FP register lost", frt_yield.passes);
    check(frt_preempt.errors == 0 && frt_preempt.passes > fp0, "fregtest_preempt passes, no FP register lost", frt_preempt.passes);
    if (frt_yield.errors || frt_preempt.errors) {
        out_s("  fregtest mismatch: yield read "); out_x(frt_yield.got); out_s(" want "); out_x(frt_yield.want);
        out_s(", preempt read "); out_x(frt_preempt.got); out_s(" want "); out_x(frt_preempt.want); out_c('\n');
    }
    check(pre_frp > 10, "fregtest_preempt preempted mid-check", pre_frp);
#endif
    check(slices > 100, "time slices between busy priority 1 tasks", slices);
    check(rx_lines == PINGS && rx_bad == 0 && rx_dropped == 0, "uart lines back intact", rx_lines);
    check(rx_first == PINGS && rx_lat_max < 3000, "uart interrupt -> task worst latency, cycles", rx_lat_max);
    check(beats >= BEATS_MIN && late_max < 200, "beat worst lateness, us", late_max);
    check(crit_moved == 0, "ticks counted inside a 1.5-tick critical section", crit_moved);
    check(crit_after >= 2 && crit_after <= 3, "ticks counted once it ended (+1 slept)", crit_after);
    check(stray_irqs == 0, "stray interrupts", stray_irqs);
    uint32_t room = (uint32_t)(_stack_top - _end), used = isr_stack_used();
    check(used + 128 <= room, "interrupt stack deepest use, bytes (128 spare wanted)", used);
    out_s("  (interrupt stack: "); out_d(room); out_s(" bytes between .bss and the top of RAM)\n");
    out_s("uart interrupt -> task mean latency "); out_d(rx_lat_sum / (rx_first ? rx_first : 1));
    out_s(" cycles over "); out_d(rx_first); out_s(" lines ("); out_d(rx_bytes); out_s(" bytes)\n");
    if (errors) { out_s("rtos FAIL\n"); SCRATCH = SIM_FAIL; }
    else        { out_s("rtos PASS\n"); SCRATCH = SIM_PASS; }
    unlock();
    vTaskSuspend(NULL);
}

// ---- boot ------------------------------------------------------------------------------------
extern void freertos_risc_v_trap_handler(void);

#define TASK(fn, name, stk, prio, param, handle)                                     \
    do {                                                                             \
        static StackType_t stack_[stk];                                              \
        static StaticTask_t tcb_;                                                    \
        handle = xTaskCreateStatic(fn, name, stk, param, prio, stack_, &tcb_);       \
    } while (0)

int main(void) {
    {   // paint the free RAM below this frame (see isr_stack_used)
        volatile uint8_t *p = (volatile uint8_t *)_end;
        volatile uint8_t *top = (volatile uint8_t *)__builtin_frame_address(0) - 64;
        while (p < top) *p++ = PAINT;
    }
    sim = (SWITCHES >> 15) & 1;
    csr_write(mtvec, (uint32_t)&freertos_risc_v_trap_handler);
    while (UART_STATUS & UART_RX_VALID) (void)UART_DATA;
    UART_IRQ_EN = UART_IE_RX;

    out_s("FreeRTOS " tskKERNEL_VERSION_NUMBER " on jfpu_riscv, ");
    out_s(sim ? "simulation self-test\n" : "board (UART: s = stats, r = rerun)\n");
    // the reference CRC, before any task exists: hog must get the same answer under preemption
    crc_ref = crc32_rom();
    out_s("ROM CRC-32 "); out_x(crc_ref); out_c('\n');

    out_lock = xSemaphoreCreateMutexStatic(&out_lock_buf);
    rxq = xQueueCreateStatic(RXQ_LEN, sizeof(rx_item_t), rxq_store, &rxq_buf);
    if (sim) {
        TASK(monitor_task, "monitor", STK_MON, PRIO_MON, NULL, h_mon);
        TASK(sender_task, "sender", STK_SEND, PRIO_SEND, NULL, h_send);
    }
    TASK(uart_task, "uart", STK_UART, PRIO_UART, NULL, h_uart);
    TASK(beat_task, "beat", STK_BEAT, PRIO_BEAT, NULL, h_beat);
    TASK(infer_task, "infer", STK_INFER, PRIO_WORK, NULL, h_infer);
    TASK(hog_task, "hog", STK_HOG, PRIO_WORK, NULL, h_hog);
    TASK(regtest_yield, "rt_yld", STK_REG, PRIO_WORK, &rt_yield, h_rty);
    TASK(regtest_preempt, "rt_pre", STK_REG, PRIO_WORK, &rt_preempt, h_rtp);
#ifdef RTOS_FPU
    TASK(fregtest_yield, "frt_yld", STK_FREG, PRIO_WORK, &frt_yield, h_fry);
    TASK(fregtest_preempt, "frt_pre", STK_FREG, PRIO_WORK, &frt_preempt, h_frp);
#endif
    (void)h_send; (void)h_beat; (void)h_uart; (void)h_rty;

    // mtime from 0, so the run-time stats count from here (the CRC above isn't anyone's)
    MTIME_HI = 0;
    MTIME_LO = 0;
    vTaskStartScheduler();                              // never returns
    out_s("scheduler returned\n");
    die();
    return 0;
}
