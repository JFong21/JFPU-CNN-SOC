// Iteration 1 inference on the 100 ROM images (spec 8).
//
// Per image: copy the image into act buf 0, conv1 (buf0 -> buf1), pool into buf0,
// conv2 (buf0 -> buf1), pool into buf0, fc (buf0 -> SCORE), argmax.
//
// Board UI:
//   7-seg  digits 7-6 image index, 5 prediction, 4 true label, 2-0 correct count
//          (SW0 up: cycles of the last inference instead)
//   LEDs   9-0 one-hot prediction, 13 prediction == label,
//          15 scores match the integer model exactly, 14 they don't
//   BTNC   next image      BTNU  run all 100, show correct count and mismatches
//   BTND   diagnostics: per-layer checksums of image 0 against the golden dump
//
//   UART   a PC can send images at any time (host/cnn_host.py); the display then shows
//          "C" + images received + prediction, and LED12 lights. Any button returns
//
// Simulation (SW15 up): diagnostics, then all 100 images, scores compared with
// the integer model's, results printed, then the run ends pass/fail.
#include "soc.h"
#include "model_params.h"
#include "golden_scores.h"
#include "accel.h"

static const layer_desc_t L_CONV1 = CONV1_DESC;
static const layer_desc_t L_CONV2 = CONV2_DESC;
static const layer_desc_t L_FC    = FC_DESC;

static uint32_t layer_cycles[3];
static int32_t  scores[N_CLASSES];

static void copy_image(uint32_t idx) {
    volatile uint32_t *s = (volatile uint32_t *)IMG_ROM;
    volatile uint32_t *d = (volatile uint32_t *)ACT_BUF0;
    uint32_t off = 0;
    for (uint32_t i = 0; i < idx; i++) off += IMG_BYTES / 4;
    s += off;
    for (int i = 0; i < IMG_BYTES / 4; i++) d[i] = s[i];
}

// 2x2 max pool, stride 2, floor: an odd last row/column is dropped (spec 3).
// No multiplies: everything walks by pointer increments.
static void maxpool_2x2(uint32_t src, uint32_t dst, int h, int w, int c) {
    volatile int8_t *in = (volatile int8_t *)src;
    volatile int8_t *out = (volatile int8_t *)dst;
    int ho = h >> 1, wo = w >> 1;
    int hw = 0;
    for (int i = 0; i < h; i++) hw += w;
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
        in += hw;
    }
}

static int argmax(const int32_t *v, int n) {
    int best = 0;
    for (int i = 1; i < n; i++) if (v[i] > v[best]) best = i;    // first max wins
    return best;
}

static uint32_t cksum(uint32_t base, uint32_t bytes) {
    volatile uint32_t *p = (volatile uint32_t *)base;
    uint32_t h = 0;
    for (uint32_t i = 0; i < ((bytes + 3) >> 2); i++) h = ((h << 5) | (h >> 27)) ^ p[i];
    return h;
}

// cksum over a byte count that isn't a multiple of 4 must ignore the tail's
// stale bytes, so zero them first (export.py pads with zeros)
static void zero_tail(uint32_t base, uint32_t bytes) {
    volatile uint8_t *p = (volatile uint8_t *)base;
    for (uint32_t i = bytes; i & 3; i++) p[i] = 0;
}

static int err;

// the network on whatever image is in act buf 0, from whatever source
static int infer_loaded(void) {
    if (run_layer(&L_CONV1)) err++;
    layer_cycles[0] = ACC_CYCLES;
    maxpool_2x2(ACT_BUF1, ACT_BUF0, 26, 26, 8);
    if (run_layer(&L_CONV2)) err++;
    layer_cycles[1] = ACC_CYCLES;
    maxpool_2x2(ACT_BUF1, ACT_BUF0, 11, 11, 16);
    if (run_layer(&L_FC)) err++;
    layer_cycles[2] = ACC_CYCLES;
    for (int i = 0; i < N_CLASSES; i++) scores[i] = (int32_t)ACC_SCORE(i);
    return argmax(scores, N_CLASSES);
}

static int infer(uint32_t idx, uint32_t *cycles) {
    uint32_t t0 = CYCLES;
    copy_image(idx);
    int pred = infer_loaded();
    *cycles = CYCLES - t0;
    return pred;
}

// ---- UART image protocol (iteration 2) -----------------------------------------
//   PC -> board                         board -> PC
//   'P'                                 'p' "CNN1"
//   'I' + 784 pixels (uint8) + sum8     'R' pred, 10 x int32 scores, cycles, 3 x layer cycles
//                                       (all little-endian, 58 bytes) or 'E' code
//   'Z'                                 'z', and ends a simulation run (no effect on hardware)
// Pixels are raw MNIST 0..255; the board quantizes them (>> 1) as it stores them,
// exactly like the ROM images, so every image source fills act buf 0 the same way.
// sum8 is the sum of the 784 pixel bytes mod 256. Error codes: 1 bad checksum,
// 2 timeout (no byte for 100 ms mid-image), 3 receive overrun, 4 unknown command.
#define UART_TIMEOUT 10000000u          // 100 ms at 100 MHz

static int uart_getc_timeout(uint32_t *c) {
    uint32_t t0 = CYCLES;
    while (!(UART_STATUS & UART_RX_VALID))
        if (CYCLES - t0 > UART_TIMEOUT) return -1;
    *c = UART_DATA & 0xFF;
    return 0;
}

static void uart_error(uint8_t code) {
    uart_putc('E');
    uart_putc(code);
}

static uint32_t uart_images, uart_pred = 0xF;

// returns 1 if a command was handled
static int uart_poll(void) {
    if (!(UART_STATUS & UART_RX_VALID)) return 0;
    uint32_t cmd = UART_DATA & 0xFF;
    if (cmd == 'P') {
        uart_putc('p'); uart_putc('C'); uart_putc('N'); uart_putc('N'); uart_putc('1');
    } else if (cmd == 'Z') {
        uart_putc('z');
        while (!(UART_STATUS & UART_TX_IDLE)) ;
        SCRATCH = SIM_PASS;
    } else if (cmd == 'I') {
        volatile uint8_t *d = (volatile uint8_t *)ACT_BUF0;
        uint32_t sum = 0, c;
        UART_STATUS = UART_RX_OVERRUN;      // an overrun from before this frame isn't this frame's error
        for (int i = 0; i < IMG_BYTES; i++) {
            if (uart_getc_timeout(&c)) { uart_error(2); return 1; }
            sum += c;
            d[i] = (uint8_t)(c >> 1);
        }
        if (uart_getc_timeout(&c)) { uart_error(2); return 1; }
        if (UART_STATUS & UART_RX_OVERRUN) { UART_STATUS = UART_RX_OVERRUN; uart_error(3); return 1; }
        if ((sum & 0xFF) != c) { uart_error(1); return 1; }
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
    } else {
        uart_error(4);
    }
    return 1;
}

static int scores_match(uint32_t idx) {
    for (int i = 0; i < N_CLASSES; i++) if (scores[i] != golden_scores[idx][i]) return 0;
    return 1;
}

// 1 = all three layer checksums of image 0 match the golden dump
static int diagnostics(int verbose) {
    int ok = 1;
    copy_image(0);
    run_layer(&L_CONV1);
    zero_tail(ACT_BUF1, L_CONV1.out_bytes);
    uint32_t c1 = cksum(ACT_BUF1, L_CONV1.out_bytes);
    maxpool_2x2(ACT_BUF1, ACT_BUF0, 26, 26, 8);
    run_layer(&L_CONV2);
    zero_tail(ACT_BUF1, L_CONV2.out_bytes);
    uint32_t c2 = cksum(ACT_BUF1, L_CONV2.out_bytes);
    maxpool_2x2(ACT_BUF1, ACT_BUF0, 11, 11, 16);
    run_layer(&L_FC);
    int32_t s0 = (int32_t)ACC_SCORE(0);
    if (c1 != GOLDEN_IMG0_CONV1_CKSUM) ok = 0;
    if (c2 != GOLDEN_IMG0_CONV2_CKSUM) ok = 0;
    if (s0 != GOLDEN_IMG0_SCORE0) ok = 0;
    if (verbose) {
        puts_("diag conv1 "); puthex(c1); puts_(c1 == GOLDEN_IMG0_CONV1_CKSUM ? " ok\n" : " BAD\n");
        puts_("diag conv2 "); puthex(c2); puts_(c2 == GOLDEN_IMG0_CONV2_CKSUM ? " ok\n" : " BAD\n");
        puts_("diag fc s0 "); puthex((uint32_t)s0); puts_(s0 == GOLDEN_IMG0_SCORE0 ? " ok\n" : " BAD\n");
    }
    return ok;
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

static int run_sim(void) {
    int fails = 0, correct = 0;
    if (!diagnostics(1)) fails++;
    for (uint32_t i = 0; i < N_IMAGES; i++) {
        uint32_t cyc;
        int pred = infer(i, &cyc);
        int ok = scores_match(i) && pred == golden_preds[i];
        if (pred == test_labels[i]) correct++;
        if (!ok) fails++;
        puts_("img "); putdec(i); puts_(" pred "); putdec(pred);
        puts_(" label "); putdec(test_labels[i]);
        puts_(ok ? " match" : " MISMATCH");
        puts_(" cycles "); putdec(cyc);
        puts_(" accel "); putdec(layer_cycles[0]); putc_('/'); putdec(layer_cycles[1]);
        putc_('/'); putdec(layer_cycles[2]); putc_('\n');
        if (!ok) {
            puts_("  scores");
            for (int k = 0; k < N_CLASSES; k++) { putc_(' '); puthex((uint32_t)scores[k]); }
            putc_('\n');
        }
    }
    puts_("correct "); putdec(correct); puts_("/100, mismatches vs intmodel "); putdec(fails);
    puts_(", accel errors "); putdec(err); putc_('\n');
    return fails == 0 && err == 0;
}

void main(void) {
    if ((SWITCHES >> 15) & 1) {
        SCRATCH = run_sim() ? SIM_PASS : SIM_FAIL;
        for (;;) ;
    }

    uint32_t idx = 0, correct = 0, cyc = 0, pred = 0;
    uint32_t all_correct = 0, all_mismatch = 0;
    int show_all = 0, run = 1;
    BUTTONS = BTN_PRESSED(0x1F);
    int uart_mode = 0;
    for (;;) {
        if (uart_poll()) {
            uart_mode = 1;
            LEDS = (uart_pred < 10 ? (1u << uart_pred) : 0) | 0x1000u;   // LED12: UART mode
        }
        uint32_t b = BUTTONS;
        if (b & BTN_PRESSED(0x1F)) { uart_mode = 0; LEDS &= ~0x1000u; }   // LED12 off with it (L/R set no LEDs)
        // L and R have no action, but their sticky bits would hold uart_mode at 0 forever
        if (b & BTN_PRESSED(BTN_L | BTN_R)) BUTTONS = BTN_PRESSED(BTN_L | BTN_R);
        if (b & BTN_PRESSED(BTN_C)) {
            BUTTONS = BTN_PRESSED(BTN_C);
            idx = (idx == N_IMAGES - 1) ? 0 : idx + 1;
            run = 1;
        }
        if (b & BTN_PRESSED(BTN_U)) {
            BUTTONS = BTN_PRESSED(BTN_U);
            all_correct = all_mismatch = 0;
            for (uint32_t i = 0; i < N_IMAGES; i++) {
                uint32_t p = (uint32_t)infer(i, &cyc);
                if (p == test_labels[i]) all_correct++;
                if (!scores_match(i) || p != golden_preds[i]) all_mismatch++;
            }
            LEDS = all_mismatch ? 0x4000u : 0x8000u;
            show_all = 1;
        }
        if (b & BTN_PRESSED(BTN_D)) {
            BUTTONS = BTN_PRESSED(BTN_D);
            int ok = diagnostics(0);
            SEG7_BLANK = 0;
            SEG7 = ok ? 0xD1A9600Du : 0xD1A90BADu;          // "diag good" / "diag bad"
            LEDS = ok ? 0x8000u : 0x4000u;
            while (!(BUTTONS & BTN_PRESSED(0x1F))) ;        // hold until any button
            run = 1;
        }
        if (run) {
            pred = (uint32_t)infer(idx, &cyc);
            int match = scores_match(idx) && pred == golden_preds[idx];
            if (pred == test_labels[idx]) correct++;
            LEDS = (1u << pred) | ((uint32_t)(pred == test_labels[idx]) << 13) |
                   (match ? 0x8000u : 0x4000u);
            show_all = 0;
            run = 0;
        }
        if (SWITCHES & 1) {
            SEG7_BLANK = 0;
            SEG7 = to_bcd(cyc);
        } else if (uart_mode) {
            // digit 7 "C", 5-2 images received over the UART, 0 the last prediction
            SEG7_BLANK = 0x42;
            SEG7 = (0xCu << 28) | (to_bcd(uart_images) & 0xFFFF) << 8 | uart_pred;
        } else if (show_all) {
            // "A" (all), correct count in digits 6-4, mismatches vs intmodel in 2-0
            SEG7_BLANK = 0x08;
            SEG7 = (0xAu << 28) | (to_bcd(all_correct) & 0xFFF) << 16 | (to_bcd(all_mismatch) & 0xFFF);
        } else {
            SEG7_BLANK = 0x08;
            SEG7 = (to_bcd(idx) & 0xFF) << 24 | pred << 20 | (uint32_t)test_labels[idx] << 16 |
                   (to_bcd(correct) & 0xFFF);
        }
    }
}
