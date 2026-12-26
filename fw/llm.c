// The tiny language model generating Shakespeare-like text (guide 46), on the language-model
// build (LLM = 1): the matrix engine (llm/rtl/mve.sv, slot 8) does every matrix-vector product
// straight out of DDR2; the core does the rest in integer fixed point (fw/llm_model.h): norms,
// attention scores into a softmax, the key/value cache bookkeeping, sampling. The int8 matrices
// and the embeddings are in DDR2 (mem/llm/model.hex); the core reads the embeddings through its
// data cache. The per-row multipliers and norm gains are in fw/llm_params.h, in this program.
//
// Switches: SW0 = 1 runs every product on the core instead (the neural-network instructions,
// weights through the data cache): the software-only baseline, the same text. SW15..8 = how
// many characters to generate (0: until the context is full). SW1 = 1: greedy (argmax) instead
// of sampling at temperature 0.8.
// Output: the text on the UART (and the simulation console) as it is made, then one line of
// numbers; the PC reference (llm/model/llm_ref.c) prints the same text.
#include <stdint.h>
#include "soc.h"
#include "nn.h"
#ifdef LLM_PROF
static uint32_t prof[16], prof_t;
#define LLM_MARK(k) do { uint32_t t_ = CYCLES; prof[k] += t_ - prof_t; prof_t = t_; } while (0)
#endif
#include "llm_hw.h"

static const char PROMPT[] = "JULIET:\n";

static llm_state S;
static uint32_t chars, t_first, t_last;

static void emit(char c) {
    uint32_t t = CYCLES;
    if (!chars) t_first = t;        // the prompt's tokens are all before the first character
    t_last = t;
    chars++;
    uart_putc((uint8_t)c);
    putc_(c);
}

int main(void) {
    uint32_t sw = SWITCHES;
    int soft = sw & 1;
    int n = (int)((sw >> 8) & 0xFF);
    const llm_backend *b = soft ? &SW : &HW;
    puts_(soft ? "llm: software only (nn.mac)\n" : "llm: matrix engine\n");
    for (const char *p = PROMPT; *p; p++) { uart_putc((uint8_t)*p); putc_(*p); }
    if (!soft) hw_init();
    uint32_t e0 = MVE_TOTAL, w0 = MVE_BEATS;
    uint32_t t0 = CYCLES;
#ifdef LLM_PROF
    prof_t = t0;
#endif
    llm_generate(b, &S, PROMPT, n ? n : LLM_CTX, (sw & 2) != 0, 20261226u, emit);
    uint32_t t1 = CYCLES;
    while (!(UART_STATUS & UART_TX_IDLE)) ;
    // after the first character every character is one token through the model
    puts_("\nllm: chars ");
    putdec(chars);
    puts_(" cycles ");
    putdec(t1 - t0);
    puts_(" prompt+first ");
    putdec(t_first - t0);
    puts_(" per_token ");
    putdec(chars > 1 ? (t_last - t_first) / (chars - 1) : 0);
    puts_(" engine_busy ");
    putdec(MVE_TOTAL - e0);
    puts_(" ddr_words ");
    putdec(MVE_BEATS - w0);
    puts_(" errors ");
    putdec((uint32_t)mve_err);
    putc_('\n');
#ifdef LLM_PROF
    static const char *const names[P_N] = {"emb", "norm", "mv", "scale", "kv", "score", "softmax", "av", "ffn", "head+sample"};
    for (int k = 0; k < P_N; k++) { puts_("prof "); puts_(names[k]); putc_(' '); putdec(prof[k]); putc_('\n'); }
#endif
    SCRATCH = mve_err ? SIM_FAIL : SIM_PASS;
    for (;;) ;
}
