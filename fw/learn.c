// The digit network that learns on the chip (LEARN build, guide 50).
//
// The accelerator runs conv1 and conv2 as always; the last layer (fc, 400 features -> 10 scores)
// runs on the on-device learning engine (learn/rtl/odl.sv), which can also train it. A person
// teaches the board their handwriting a few digits at a time over the UART; the board stores
// each digit's 400 features in a sample slot, and on 'L' the engine trains on those digits plus
// 30 rehearsal digits from MNIST's training set (ROM images 100..129) so it doesn't forget the
// digits it already knew.
//
//   slots 0..29   rehearsal digits (features computed at boot)
//   slots 30..62  the person's digits, in the order they were taught
//   slot  63      scratch: the digit being classified
//
// UART protocol (1 Mbaud; 'P', 'I' and 'Z' are fw/infer.c's, so host/cnn_host.py and
// host/draw_digit.py work unchanged):
//   PC -> board                              board -> PC
//   'P'                                      'p' "ODL1"
//   'I' + 784 pixels + sum8                  'R' pred, 10 x int32 scores, cycles, conv1/conv2/fc
//                                                cycles (58 bytes, as fw/infer.c)
//   'T' label + 784 pixels + sum8            't' slot, prediction before learning it, digits taught
//   'L' epochs flags                         'l' cycles, right, steps, layer checksum (4 x uint32)
//       epochs 0 = LEARN_EPOCHS; flags bit 0: train on the CPU instead (fw/odl_sw.h, same result,
//       for the speed comparison), bit 1: without the rehearsal digits
//   'W'                                      'w' 4000 x int16 weights (class-major) + 10 x int32 biases
//   'U' 4000 x int16 + 10 x int32 + cksum32  'u' cksum32: a layer saved with 'W' put back (guide 51).
//       The checksum is layer_cksum() of the layer sent; a wrong one leaves the engine as it was
//   'X'                                      'x': back to the shipped weights, taught digits dropped
//   'Z'                                      'z', and ends a simulation run
// Errors: 'E' code: 1 bad checksum, 2 timeout, 3 overrun, 4 unknown command, 6 label > 9,
// 7 nothing to train on. (5, no free slot, is gone: once 33 digits are kept, a new one replaces
// the oldest.) After 1, 2 or 3 the board throws bytes away until the line has been quiet for
// 20 ms, so the rest of a broken command can't be read as commands.
//
// Board: 7-seg digit 7 "C" + images classified over the UART, digits 3-2 digits taught, 0 the
// last prediction; LEDs 9-0 the prediction one-hot, 12 UART mode. BTNU: all 100 ROM test images
// through the current weights, correct count on the display ("A"). BTNC: forget (as 'X').
//
// Simulation (SW15 up): the self-test below, then the UART loop (make learn-test drives it).
#include "soc.h"
#include "model_params.h"
#include "golden_scores.h"
#include "accel.h"
#include "odl.h"
#include "odl_sw.h"
#include "learn_params.h"

static const layer_desc_t L_CONV1 = CONV1_DESC;
static const layer_desc_t L_CONV2 = CONV2_DESC;
static const layer_desc_t L_FC    = FC_DESC;

#define SLOT_USER0   LEARN_N_REPLAY
#define SLOT_SCRATCH (ODL_NSLOT - 1)
#define MAX_USER     (SLOT_SCRATCH - SLOT_USER0)

static uint32_t layer_cycles[3];
static int32_t  scores[N_CLASSES];
static uint32_t n_user;                     // digits kept (at most MAX_USER)
static uint32_t next_user;                  // the user slot the next taught digit goes into
static osw_layer_t sw;                      // the CPU's copy, for training without the engine
static int8_t xbuf[ODL_IN];

static void copy_image(uint32_t idx) {
    volatile uint32_t *s = (volatile uint32_t *)IMG_ROM + idx * (IMG_BYTES / 4);
    volatile uint32_t *d = (volatile uint32_t *)ACT_BUF0;
    for (int i = 0; i < IMG_BYTES / 4; i++) d[i] = s[i];
}

// 2x2 max pool, stride 2 (fw/infer.c's)
static void maxpool_2x2(uint32_t src, uint32_t dst, int h, int w, int c) {
    volatile int8_t *in = (volatile int8_t *)src;
    volatile int8_t *out = (volatile int8_t *)dst;
    int ho = h >> 1, wo = w >> 1;
    for (int ch = 0; ch < c; ch++) {
        volatile int8_t *row = in;
        for (int oy = 0; oy < ho; oy++) {
            volatile int8_t *p0 = row, *p1 = row + w;
            for (int ox = 0; ox < wo; ox++) {
                int8_t m = p0[0];
                if (p0[1] > m) m = p0[1];
                if (p1[0] > m) m = p1[0];
                if (p1[1] > m) m = p1[1];
                *out++ = m;
                p0 += 2; p1 += 2;
            }
            row += w + w;
        }
        in += h * w;
    }
}

static int err;

// conv1 -> pool -> conv2 -> pool on the image in act buf 0; the 400 features go into a slot
static void features(uint32_t slot) {
    if (run_layer(&L_CONV1)) err++;
    layer_cycles[0] = ACC_CYCLES;
    maxpool_2x2(ACT_BUF1, ACT_BUF0, 26, 26, 8);
    if (run_layer(&L_CONV2)) err++;
    layer_cycles[1] = ACC_CYCLES;
    maxpool_2x2(ACT_BUF1, ACT_BUF0, 11, 11, 16);
    odl_put_x(slot, ACT_BUF0);
}

// the whole network on the image in act buf 0, fc on the engine with its current weights
static int infer_loaded(void) {
    features(SLOT_SCRATCH);
    odl_run(ODL_FWD, SLOT_SCRATCH, 1, 1);
    layer_cycles[2] = ODL_CYCLES;
    for (int k = 0; k < N_CLASSES; k++) scores[k] = (int32_t)ODL_SCORE(k);
    return (int)ODL_PRED;
}

// the accelerator's own fc weights and biases (int8, int32) -> master copies in the engine and in
// the CPU's buffer: W = w8 << 7, B = b << 7
static void restore(void) {
    uint32_t K = (uint32_t)L_FC.shape_in >> 16;                 // C_in
    K = K * ((L_FC.shape_k & 0xF) * ((L_FC.shape_k >> 4) & 0xF));
    for (int k = 0; k < ODL_OUT; k++) {
        for (uint32_t i = 0; i < K; i++) {
            int8_t w8 = *(volatile int8_t *)(WBUF + 8 * (L_FC.w_base + (uint32_t)(k >> 3) * K + i) + (k & 7));
            int16_t w = (int16_t)(w8 * 128);
            ODL_W(k, i) = (uint32_t)(int32_t)w;
            sw.w[k][i] = w;
        }
        int32_t b = *(volatile int32_t *)(BIAS_RAM + 4 * (L_FC.b_base + (uint32_t)k));
        ODL_BIAS(k) = (uint32_t)(b * 128);
        sw.b[k] = b * 128;
    }
    n_user = 0;
    next_user = 0;
}

static void set_rates(void) {
    ODL_KM = LEARN_KM;   ODL_KS = LEARN_KS;
    ODL_LRM = LEARN_LRM; ODL_LRS = LEARN_LRS;
    ODL_BLRM = LEARN_BLRM; ODL_BLRS = LEARN_BLRS;
}

static const osw_rates_t sw_rates = {LEARN_KM, LEARN_KS, LEARN_LRM, LEARN_LRS, LEARN_BLRM, LEARN_BLRS};

// rotl5-xor over the engine's weights (two int16 a word) and biases (learn/ml/export.py layer_cksum)
static uint32_t layer_cksum(void) {
    uint32_t h = 0;
    for (int k = 0; k < ODL_OUT; k++)
        for (int i = 0; i < ODL_IN; i += 2) {
            uint32_t v = (ODL_W(k, i) & 0xFFFF) | (ODL_W(k, i + 1) << 16);
            h = ((h << 5) | (h >> 27)) ^ v;
        }
    for (int k = 0; k < ODL_OUT; k++) h = ((h << 5) | (h >> 27)) ^ ODL_BIAS(k);
    return h;
}

// the same checksum over the CPU's copy (an uploaded layer, before it goes into the engine)
static uint32_t sw_cksum(void) {
    uint32_t h = 0;
    for (int k = 0; k < ODL_OUT; k++)
        for (int i = 0; i < ODL_IN; i += 2) {
            uint32_t v = ((uint32_t)sw.w[k][i] & 0xFFFF) | ((uint32_t)sw.w[k][i + 1] << 16);
            h = ((h << 5) | (h >> 27)) ^ v;
        }
    for (int k = 0; k < ODL_OUT; k++) h = ((h << 5) | (h >> 27)) ^ (uint32_t)sw.b[k];
    return h;
}

// rehearsal digits: ROM images 100..129 -> slots 0..29
static void load_rehearsal(void) {
    for (int j = 0; j < LEARN_N_REPLAY; j++) {
        copy_image(LEARN_REPLAY_IMG0 + (uint32_t)j);
        features((uint32_t)j);
        ODL_LABEL(j) = learn_replay_labels[j];
    }
}

// train over slots [first, first + count) epochs times, on the engine or on the CPU. Returns the
// clocks it took; *right = predicted right (before their update) in the last epoch.
// The CPU version starts from the engine's weights and leaves its result there, so either way
// the engine ends up holding the trained layer (the copying in and out isn't timed).
static uint32_t train(uint32_t first, uint32_t count, uint32_t epochs, int on_cpu, uint32_t *right) {
    if (!on_cpu) {
        uint32_t t0 = CYCLES;
        odl_run(ODL_TRAIN, first, count, epochs);
        uint32_t t = CYCLES - t0;
        *right = ODL_RIGHT;
        return t;
    }
    for (int k = 0; k < ODL_OUT; k++) {
        for (int i = 0; i < ODL_IN; i++) sw.w[k][i] = (int16_t)ODL_W(k, i);
        sw.b[k] = (int32_t)ODL_BIAS(k);
    }
    uint32_t t0 = CYCLES, n = 0;
    for (uint32_t e = 0; e < epochs; e++) {
        n = 0;
        for (uint32_t s = first; s < first + count; s++) {
            volatile uint32_t *src = (volatile uint32_t *)ODL_X(s);
            uint32_t *dst = (uint32_t *)xbuf;
            for (int j = 0; j < ODL_IN / 4; j++) dst[j] = src[j];
            int y = (int)ODL_LABEL(s);
            if (osw_train_step(&sw, xbuf, y, &sw_rates) == y) n++;
        }
    }
    uint32_t t = CYCLES - t0;
    for (int k = 0; k < ODL_OUT; k++) {
        for (int i = 0; i < ODL_IN; i++) ODL_W(k, i) = (uint32_t)(int32_t)sw.w[k][i];
        ODL_BIAS(k) = (uint32_t)sw.b[k];
    }
    *right = n;
    return t;
}

// ---- UART ------------------------------------------------------------------------------------
#define UART_TIMEOUT 10000000u          // 100 ms at 100 MHz

static int uart_getc_timeout(uint32_t *c) {
    uint32_t t0 = CYCLES;
    while (!(UART_STATUS & UART_RX_VALID))
        if (CYCLES - t0 > UART_TIMEOUT) return -1;
    *c = UART_DATA & 0xFF;
    return 0;
}

#define UART_QUIET   2000000u           // 20 ms: the end of a broken command

static void uart_error(uint8_t code) {
    if (code <= 3) {                    // a broken payload: drop whatever is still arriving
        uint32_t t0 = CYCLES;
        while (CYCLES - t0 < UART_QUIET)
            if (UART_STATUS & UART_RX_VALID) { (void)UART_DATA; t0 = CYCLES; }
        UART_STATUS = UART_RX_OVERRUN;
    }
    uart_putc('E');
    uart_putc(code);
}

// 'U': a layer into the CPU's copy, checked, then into the engine; 0 or an error code
static int uart_layer(uint32_t *ck) {
    uint32_t c, v = 0, want = 0;
    UART_STATUS = UART_RX_OVERRUN;
    for (int k = 0; k < ODL_OUT; k++)
        for (int i = 0; i < ODL_IN; i++) {
            if (uart_getc_timeout(&c)) return 2;
            if (uart_getc_timeout(&v)) return 2;
            sw.w[k][i] = (int16_t)(c | (v << 8));
        }
    for (int k = 0; k < ODL_OUT + 1; k++) {
        uint32_t w = 0;
        for (int j = 0; j < 4; j++) {
            if (uart_getc_timeout(&c)) return 2;
            w |= c << (8 * j);
        }
        if (k < ODL_OUT) sw.b[k] = (int32_t)w; else want = w;
    }
    if (UART_STATUS & UART_RX_OVERRUN) { UART_STATUS = UART_RX_OVERRUN; return 3; }
    *ck = sw_cksum();
    if (*ck != want) return 1;
    for (int k = 0; k < ODL_OUT; k++) {
        for (int i = 0; i < ODL_IN; i++) ODL_W(k, i) = (uint32_t)(int32_t)sw.w[k][i];
        ODL_BIAS(k) = (uint32_t)sw.b[k];
    }
    return 0;
}

// 784 pixels + sum8 into act buf 0 (>> 1, like the ROM); 0 or an error code
static int uart_image(void) {
    volatile uint8_t *d = (volatile uint8_t *)ACT_BUF0;
    uint32_t sum = 0, c;
    UART_STATUS = UART_RX_OVERRUN;
    for (int i = 0; i < IMG_BYTES; i++) {
        if (uart_getc_timeout(&c)) return 2;
        sum += c;
        d[i] = (uint8_t)(c >> 1);
    }
    if (uart_getc_timeout(&c)) return 2;
    if (UART_STATUS & UART_RX_OVERRUN) { UART_STATUS = UART_RX_OVERRUN; return 3; }
    if ((sum & 0xFF) != c) return 1;
    return 0;
}

static uint32_t uart_images, uart_pred = 0xF;

static int uart_poll(void) {
    if (!(UART_STATUS & UART_RX_VALID)) return 0;
    uint32_t cmd = UART_DATA & 0xFF, a, b;
    int e;
    if (cmd == 'P') {
        uart_putc('p'); uart_putc('O'); uart_putc('D'); uart_putc('L'); uart_putc('1');
    } else if (cmd == 'Z') {
        uart_putc('z');
        while (!(UART_STATUS & UART_TX_IDLE)) ;
        SCRATCH = SIM_PASS;
    } else if (cmd == 'I') {
        if ((e = uart_image())) { uart_error((uint8_t)e); return 1; }
        uint32_t t0 = CYCLES;
        int pred = infer_loaded();
        uint32_t cyc = CYCLES - t0;
        uart_putc('R');
        uart_putc((uint8_t)pred);
        for (int i = 0; i < N_CLASSES; i++) uart_put32((uint32_t)scores[i]);
        uart_put32(cyc);
        for (int i = 0; i < 3; i++) uart_put32(layer_cycles[i]);
        uart_images++;
        uart_pred = (uint32_t)pred;
    } else if (cmd == 'T') {
        if (uart_getc_timeout(&a)) { uart_error(2); return 1; }
        if ((e = uart_image())) { uart_error((uint8_t)e); return 1; }
        if (a > 9) { uart_error(6); return 1; }
        uint32_t slot = SLOT_USER0 + next_user;      // when all are kept, the oldest one goes
        features(slot);
        ODL_LABEL(slot) = a;
        odl_run(ODL_FWD, slot, 1, 1);
        next_user = next_user + 1 == MAX_USER ? 0 : next_user + 1;
        if (n_user < MAX_USER) n_user++;
        uart_putc('t');
        uart_putc((uint8_t)slot);
        uart_putc((uint8_t)ODL_PRED);
        uart_putc((uint8_t)n_user);
    } else if (cmd == 'L') {
        if (uart_getc_timeout(&a) || uart_getc_timeout(&b)) { uart_error(2); return 1; }
        uint32_t first = (b & 2) ? SLOT_USER0 : 0, count = n_user + ((b & 2) ? 0 : LEARN_N_REPLAY);
        if (n_user == 0) { uart_error(7); return 1; }
        uint32_t epochs = a ? a : LEARN_EPOCHS, right;
        uint32_t t = train(first, count, epochs, (int)(b & 1), &right);
        uart_putc('l');
        uart_put32(t);
        uart_put32(right);
        uart_put32(count * epochs);
        uart_put32(layer_cksum());
    } else if (cmd == 'W') {
        uart_putc('w');
        for (int k = 0; k < ODL_OUT; k++)
            for (int i = 0; i < ODL_IN; i++) { uint32_t v = ODL_W(k, i); uart_putc((uint8_t)v); uart_putc((uint8_t)(v >> 8)); }
        for (int k = 0; k < ODL_OUT; k++) uart_put32(ODL_BIAS(k));
    } else if (cmd == 'U') {
        uint32_t ck;
        if ((e = uart_layer(&ck))) { uart_error((uint8_t)e); return 1; }
        uart_putc('u');
        uart_put32(ck);
    } else if (cmd == 'X') {
        restore();
        uart_putc('x');
    } else {
        uart_error(4);
    }
    return 1;
}

// ---- the simulation self-test ----------------------------------------------------------------
static int check(const char *what, int ok) {
    puts_(what);
    puts_(ok ? " ok\n" : " FAIL\n");
    return ok ? 0 : 1;
}

static int self_test(void) {
    int fails = 0;
    fails += check("engine id", ODL_ID == 0x4F444C31u);
    restore();
    fails += check("shipped layer copied", layer_cksum() == LEARN_CKSUM0);
    // the engine's forward pass is the accelerator's fc, exactly, on every ROM test image
    int mism = 0, correct = 0;
    for (uint32_t i = 0; i < N_IMAGES; i++) {
        copy_image(i);
        int pred = infer_loaded();
        for (int k = 0; k < N_CLASSES; k++) if (scores[k] != golden_scores[i][k]) mism++;
        if (pred == test_labels[i]) correct++;
    }
    puts_("100 ROM images: "); putdec((uint32_t)correct); puts_(" right, fc cycles ");
    putdec(layer_cycles[2]); putc_('\n');
    fails += check("engine scores == accelerator fc scores", mism == 0);
    // train: rehearsal + ROM test images 0..9, on the engine, then on the CPU from the same start
    load_rehearsal();
    for (uint32_t j = 0; j < LEARN_ST_USER; j++) {
        copy_image(j);
        features(SLOT_USER0 + j);
        ODL_LABEL(SLOT_USER0 + j) = test_labels[j];
    }
    uint32_t n = LEARN_N_REPLAY + LEARN_ST_USER, right;
    uint32_t t_hw = train(0, n, LEARN_ST_EPOCHS, 0, &right);
    uint32_t ck = layer_cksum();
    puts_("engine: "); putdec(n * LEARN_ST_EPOCHS); puts_(" steps in "); putdec(t_hw);
    puts_(" cycles, right "); putdec(right); puts_(", layer "); puthex(ck); putc_('\n');
    fails += check("engine training == reference", ck == LEARN_ST_CKSUM && right == LEARN_ST_RIGHT);
    int pm = 0;
    for (int j = 0; j < 10; j++) {
        copy_image(LEARN_ST_PROBE + (uint32_t)j);
        infer_loaded();
        for (int k = 0; k < N_CLASSES; k++) if (scores[k] != learn_st_probe[j][k]) pm++;
    }
    fails += check("trained layer's scores == reference", pm == 0);
    restore();
    uint32_t t_sw = train(0, n, LEARN_ST_EPOCHS, 1, &right);
    uint32_t ck2 = layer_cksum();
    puts_("CPU:    "); putdec(n * LEARN_ST_EPOCHS); puts_(" steps in "); putdec(t_sw);
    puts_(" cycles, right "); putdec(right); puts_(", layer "); puthex(ck2); putc_('\n');
    fails += check("CPU training == engine training", ck2 == ck && right == LEARN_ST_RIGHT);
    puts_("cycles per step: engine "); putdec(t_hw / (n * LEARN_ST_EPOCHS)); puts_(", CPU ");
    putdec(t_sw / (n * LEARN_ST_EPOCHS)); puts_(", speedup x"); putdec(t_sw / t_hw); putc_('\n');
    restore();
    fails += check("accelerator errors", err == 0);
    return fails;
}

static uint32_t to_bcd(uint32_t v) {
    uint32_t bcd = 0;
    for (int i = 31; i >= 0; i--) {
        for (int d = 0; d < 8; d++)
            if (((bcd >> (4 * d)) & 0xF) >= 5) bcd += 3u << (4 * d);
        bcd = (bcd << 1) | ((v >> i) & 1);
    }
    return bcd;
}

void main(void) {
    set_rates();
    if ((SWITCHES >> 15) & 1) {
        int f = self_test();
        puts_(f ? "self-test FAILED\n" : "self-test passed\n");
        if (f || !((SWITCHES >> 14) & 1)) {      // SW14: carry on into the UART loop
            SCRATCH = f ? SIM_FAIL : SIM_PASS;
            for (;;) ;
        }
    }
    restore();
    load_rehearsal();
    uint32_t all_correct = 0;
    int show_all = 0;
    BUTTONS = BTN_PRESSED(0x1F);
    for (;;) {
        if (uart_poll()) {
            show_all = 0;
            LEDS = (uart_pred < 10 ? (1u << uart_pred) : 0) | 0x1000u;
        }
        uint32_t b = BUTTONS;
        if (b & BTN_PRESSED(BTN_L | BTN_R | BTN_D)) BUTTONS = BTN_PRESSED(BTN_L | BTN_R | BTN_D);
        if (b & BTN_PRESSED(BTN_C)) {
            BUTTONS = BTN_PRESSED(BTN_C);
            restore();
            show_all = 0;
        }
        if (b & BTN_PRESSED(BTN_U)) {
            BUTTONS = BTN_PRESSED(BTN_U);
            all_correct = 0;
            for (uint32_t i = 0; i < N_IMAGES; i++) {
                copy_image(i);
                if ((uint32_t)infer_loaded() == test_labels[i]) all_correct++;
            }
            show_all = 1;
        }
        if (show_all) {
            SEG7_BLANK = 0x08;
            SEG7 = (0xAu << 28) | (to_bcd(all_correct) & 0xFFF) << 16;
        } else {
            // "C", images classified over the UART (6-4), digits taught (3-2), last prediction (0)
            SEG7_BLANK = 0x02;
            SEG7 = (0xCu << 28) | (to_bcd(uart_images) & 0xFFF) << 16 | (to_bcd(n_user) & 0xFF) << 8 | (uart_pred & 0xF);
        }
    }
}
