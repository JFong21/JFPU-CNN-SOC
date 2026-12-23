// Keyword spotter (docs/learn/29-keyword-spotting.md): listen to the board's microphone and
// recognize ten spoken words (yes no up down left right on off stop go), on the MNIST-size SoC
// with kws_io in slot 8 (board/nexys_a7_kws_top.sv).
//
// kws_io turns the mic into a new row of 24 log band energies every 21 ms (the feature RAM keeps
// the last 64). Every INF_HOP new rows, this program takes the newest 48 (1.007 s), subtracts
// their mean (so the mic's gain doesn't matter), and runs the CNN on the accelerator:
//   conv1 (buf0 -> buf1), pool into buf0, conv2, pool, conv3, pool, fc -> 12 int32 scores
// (classes: silence, unknown word, then the ten words). The scores of the last N_AVG windows are
// summed; a word is detected when it leads that sum by DET_MARGIN and wasn't detected in the
// last HOLD_FRAMES rows (one utterance is seen by many overlapping windows).
//
// Board:
//   LED9..0    the word just detected (held ~1 s): yes no up down left right on off stop go
//   LED15..12  mic level, a bar of the loudest sample's bit length / 4
//   7-seg      digit 7: the last word's number (0 = yes .. 9 = go), digits 3..0: words detected
//   UART       each detected word as a line of text ("yes\n"), 1 Mbaud (host/kws_listen.py)
//   SW0        listen in the other half of the mic clock (kws_io CTRL.CH0)
//   SW1        also send every window's scores over the UART ("s" + 12 numbers)
//
// Simulation (SW15 up):
//   SW14 down  ROM test: the 64 test windows in the image ROM (raw feature bytes, from the
//              official Speech Commands test set) through the network, every score against the
//              integer model (fw/kws_golden.h); pass when all match
//   SW14 up    live: listen through the mic pin until SW7..0 x 4 feature rows are in (0: 96),
//              printing every window's top class and every detection; then pass
#define MODEL_PARAMS_H "kws_params.h"
#include "soc.h"
#include "accel.h"
#include "kws_golden.h"

#define KWS_BASE      0x18000000u
#define KWS_ID        REG(KWS_BASE + 0x00)
#define KWS_CTRL      REG(KWS_BASE + 0x04)
#define KWS_FRAMES    REG(KWS_BASE + 0x08)
#define KWS_STATUS    REG(KWS_BASE + 0x0C)
#define KWS_SAMPLES   REG(KWS_BASE + 0x10)
#define KWS_FEAT      (KWS_BASE + 0x800u)
#define KWS_ID_VALUE  0x4B575331u
#define CTRL_RUN      0x1u
#define CTRL_CH0      0x2u

#define RING          64                 // feature rows kept by kws_io
#define WIN_BYTES     (KWS_T * KWS_NMEL)

static const layer_desc_t L_CONV1 = CONV1_DESC;
static const layer_desc_t L_CONV2 = CONV2_DESC;
static const layer_desc_t L_CONV3 = CONV3_DESC;
static const layer_desc_t L_FC    = FC_DESC;

static int32_t scores[N_CLASSES];
static int err;

// 2x2 max pool, stride 2, floor (fw/infer.c's): [c][h][w] -> [c][h/2][w/2]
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

static int argmax(const int32_t *v, int n) {
    int best = 0;
    for (int i = 1; i < n; i++) if (v[i] > v[best]) best = i;    // first max wins
    return best;
}

// ---- the network's input ------------------------------------------------------------------
// A window of feature bytes, row t (oldest first) at word pointer rows[t] (6 words = 24 bytes),
// into act buf 0 as int8 [48][24]: x = clamp(f - mean, -128, 127), mean rounded
// (kws/model/kwsmodel.py net_input()).
static void load_window(volatile uint32_t *const *rows) {
    static uint32_t w[KWS_T][KWS_NMEL / 4];
    uint32_t sum = 0;
    for (int t = 0; t < KWS_T; t++)
        for (int i = 0; i < KWS_NMEL / 4; i++) {
            uint32_t v = rows[t][i];
            w[t][i] = v;
            sum += (v & 0xFF) + ((v >> 8) & 0xFF) + ((v >> 16) & 0xFF) + (v >> 24);
        }
    int32_t mean = (int32_t)((sum + WIN_BYTES / 2) / WIN_BYTES);
    volatile uint32_t *d = (volatile uint32_t *)ACT_BUF0;
    for (int t = 0; t < KWS_T; t++)
        for (int i = 0; i < KWS_NMEL / 4; i++) {
            uint32_t v = w[t][i], o = 0;
            for (int b = 0; b < 4; b++) {
                int32_t x = (int32_t)((v >> (8 * b)) & 0xFF) - mean;
                if (x > 127) x = 127;
                if (x < -128) x = -128;
                o |= ((uint32_t)x & 0xFF) << (8 * b);
            }
            *d++ = o;
        }
}

static volatile uint32_t *rows[KWS_T];

// the newest 48 rows of the feature RAM; newest = the last row kws_io finished
static void load_live(uint32_t newest) {
    for (int t = 0; t < KWS_T; t++) {
        uint32_t s = (newest - (KWS_T - 1) + (uint32_t)t) & (RING - 1);
        rows[t] = (volatile uint32_t *)(KWS_FEAT + 32u * s);
    }
    load_window(rows);
}

// ROM window i: 1152 feature bytes, rows of 24
static void load_rom(uint32_t i) {
    for (int t = 0; t < KWS_T; t++)
        rows[t] = (volatile uint32_t *)(IMG_ROM + i * WIN_BYTES + (uint32_t)t * KWS_NMEL);
    load_window(rows);
}

// ---- the network ----------------------------------------------------------------------------
static uint32_t inf_cycles;

static int infer_loaded(void) {
    uint32_t t0 = CYCLES;
    if (run_layer(&L_CONV1)) err++;
    maxpool_2x2(ACT_BUF1, ACT_BUF0, L_CONV1.h_out, L_CONV1.w_out, L_CONV1.c_out);
    if (run_layer(&L_CONV2)) err++;
    maxpool_2x2(ACT_BUF1, ACT_BUF0, L_CONV2.h_out, L_CONV2.w_out, L_CONV2.c_out);
    if (run_layer(&L_CONV3)) err++;
    maxpool_2x2(ACT_BUF1, ACT_BUF0, L_CONV3.h_out, L_CONV3.w_out, L_CONV3.c_out);
    if (run_layer(&L_FC)) err++;
    for (int i = 0; i < N_CLASSES; i++) scores[i] = (int32_t)ACC_SCORE(i);
    inf_cycles = CYCLES - t0;
    return argmax(scores, N_CLASSES);
}

// ---- detection --------------------------------------------------------------------------------
static int32_t hist[N_AVG][N_CLASSES];
static uint32_t n_hist;
static uint32_t last_det_frame;
static int last_word = -1;
static uint32_t n_det;

// after each window: returns the class detected now (2..11), or -1
static int detect(uint32_t frame, int32_t *margin_out) {
    for (int i = 0; i < N_CLASSES; i++) hist[n_hist % N_AVG][i] = scores[i];
    n_hist++;
    if (n_hist < N_AVG) return -1;
    int32_t sum[N_CLASSES];
    for (int i = 0; i < N_CLASSES; i++) {
        sum[i] = 0;
        for (int k = 0; k < N_AVG; k++) sum[i] += hist[k][i];
    }
    int top = argmax(sum, N_CLASSES);
    int32_t second = -2147483647 - 1;
    for (int i = 0; i < N_CLASSES; i++) if (i != top && sum[i] > second) second = sum[i];
    int32_t margin = sum[top] - second;
    *margin_out = margin;
    if (top < 2 || margin < DET_MARGIN) return -1;
    if (last_word >= 0 && frame - last_det_frame < HOLD_FRAMES) return -1;
    last_det_frame = frame;
    last_word = top;
    n_det++;
    return top;
}

static void uart_puts(const char *s) { while (*s) uart_putc((uint8_t)*s++); }

static void uart_putdec(int32_t v) {
    char b[12];
    int n = 0;
    uint32_t u = v < 0 ? (uint32_t)(-v) : (uint32_t)v;
    if (v < 0) uart_putc('-');
    do { b[n++] = (char)('0' + u % 10); u /= 10; } while (u);
    while (n) uart_putc((uint8_t)b[--n]);
}

static void putsdec(int32_t v) {
    if (v < 0) { putc_('-'); v = -v; }
    putdec((uint32_t)v);
}

static uint32_t to_bcd(uint32_t v) {
    uint32_t bcd = 0;
    for (int d = 0; d < 8; d++) {
        bcd |= (v % 10) << (4 * d);
        v /= 10;
    }
    return bcd;
}

// ---- simulation -------------------------------------------------------------------------------
static int rom_test(void) {
    uint32_t correct = 0, mismatch = 0, cyc_max = 0;
    for (uint32_t i = 0; i < N_ROM; i++) {
        load_rom(i);
        int pred = infer_loaded();
        if (inf_cycles > cyc_max) cyc_max = inf_cycles;
        int ok = 1;
        for (int c = 0; c < N_CLASSES; c++) if (scores[c] != kws_golden_scores[i][c]) ok = 0;
        if (!ok || pred != rom_golden_preds[i]) {
            mismatch++;
            puts_("mismatch "); putdec(i); putc_('\n');
        }
        if (pred == rom_labels[i]) correct++;
    }
    puts_("kws rom: "); putdec(correct); putc_('/'); putdec(N_ROM);
    puts_(" correct, mismatches vs intmodel "); putdec(mismatch);
    puts_(", accel errors "); putdec((uint32_t)err);
    puts_(", cycles/window "); putdec(cyc_max); putc_('\n');
    return mismatch == 0 && err == 0 && correct == ROM_GOLDEN_CORRECT;
}

static int live(uint32_t stop_frames, int sim) {
    uint32_t done = 0;
    for (;;) {
        uint32_t sw = SWITCHES;
        KWS_CTRL = CTRL_RUN | ((sw & 1) && !sim ? CTRL_CH0 : 0);
        uint32_t f = KWS_FRAMES;
        if (sim && f >= stop_frames) return 1;
        uint32_t lvl = (KWS_STATUS >> 8) & 0x1F;
        uint32_t held = last_word >= 0 && f - last_det_frame < HOLD_FRAMES;
        LEDS = (held ? 1u << (last_word - 2) : 0) | (((1u << (lvl >> 2)) - 1) << 12);
        SEG7_BLANK = last_word >= 0 ? 0x70 : 0xF0;
        SEG7 = (last_word >= 0 ? (uint32_t)(last_word - 2) << 28 : 0) | (to_bcd(n_det) & 0xFFFF);
        if (f < KWS_T || f - done < INF_HOP) continue;
        done = f;
        load_live(f - 1);
        int top = infer_loaded();
        int32_t margin = 0;
        int w = detect(f, &margin);
        if (sim) {
            puts_("inf "); putdec(f); puts_(" top "); putdec((uint32_t)top);
            puts_(" margin "); putsdec(margin); puts_(" cycles "); putdec(inf_cycles); putc_('\n');
            if (w >= 0) { puts_("KW "); puts_(class_names[w]); putc_('\n'); }
        }
        if (w >= 0) { uart_puts(class_names[w]); uart_putc('\n'); }
        if ((sw & 2) && !sim) {
            uart_putc('s');
            for (int i = 0; i < N_CLASSES; i++) { uart_putc(' '); uart_putdec(scores[i]); }
            uart_putc('\n');
        }
        if (KWS_FRAMES - f >= RING - KWS_T) err++;    // fell so far behind the window moved
    }
}

void main(void) {
    BUTTONS = BTN_PRESSED(0x1F);
    if (KWS_ID != KWS_ID_VALUE) {
        if ((SWITCHES >> 15) & 1) { puts_("no kws_io\n"); SCRATCH = SIM_FAIL; }
        for (;;) LEDS = 0x5555;
    }
    KWS_CTRL = CTRL_RUN;
    if ((SWITCHES >> 15) & 1) {
        int ok;
        if ((SWITCHES >> 14) & 1) {
            uint32_t n = SWITCHES & 0xFF;
            ok = live(n ? 4 * n : 96, 1) && err == 0;
            puts_("kws live: words "); putdec(n_det); puts_(", errors "); putdec((uint32_t)err);
            putc_('\n');
        } else {
            ok = rom_test();
        }
        SCRATCH = ok ? SIM_PASS : SIM_FAIL;
        for (;;) ;
    }
    live(0, 0);
}
