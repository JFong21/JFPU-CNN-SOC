// The PC reference for the language-model demo (guide 46): fw/llm_model.h, the code the SoC
// runs, compiled for the PC with a C model of the matrix engine, reading the same DDR2 image.
// Its text must equal the SoC's character for character (make llm-test).
//
//   cc -O2 -I../../fw llm_ref.c -o llm_ref
//   llm_ref <model.hex> [n_chars (0: until the context is full)] [greedy (1)]
//   llm_ref <model.hex> <n_chars> <greedy> <seed> <prompt> story
//       the board chat program's story (fw/llmchat.c): llm_story, which slides the context
//       when it fills, so n_chars may be any length; the prompt and seed as the PC sent them
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "llm_model.h"

static uint8_t *img;
static int8_t xbuf[4096];

static void put_x(int off, const int8_t *v, int n) { memcpy(xbuf + off, v, (size_t)n); }
static int32_t mv(uint32_t base, uint32_t stride, int rows, int cols, int xoff, int32_t *y, const llm_rq *rq) {
    uint32_t mx = 0;
    for (int r = 0; r < rows; r++) {
        const int8_t *w = (const int8_t *)(img + base + (uint32_t)r * stride);
        int32_t a = 0;
        for (int c = 0; c < cols; c++) a += (int32_t)w[c] * xbuf[xoff + c];
        y[r] = llm_post(a, rq, r, &mx);
    }
    return (int32_t)mx;
}
static void st(uint32_t base, uint32_t stride, int n, int xoff) {
    for (int i = 0; i < n; i++) img[base + (uint32_t)i * stride] = (uint8_t)xbuf[xoff + i];
}
static void emit(char c) { putchar(c); }
static int emit_story(char c) { putchar(c); return 0; }

static llm_state S;

int main(int argc, char **argv) {
    if (argc < 2) { fprintf(stderr, "usage: llm_ref model.hex [n] [greedy]\n"); return 2; }
    size_t size = LLM_KV + 2 * LLM_KV_BYTES;
    img = calloc(1, size);
    FILE *f = fopen(argv[1], "r");
    if (!f) { perror(argv[1]); return 1; }
    char line[64];
    size_t w = 0;
    while (fgets(line, sizeof line, f) && strlen(line) >= 32) {
        for (int b = 0; b < 16; b++) {          // the line's last two digits are byte 0
            unsigned v;
            sscanf(line + 30 - 2 * b, "%2x", &v);
            img[16 * w + b] = (uint8_t)v;
        }
        w++;
    }
    fclose(f);
    int n = argc > 2 ? atoi(argv[2]) : 0;
    int greedy = argc > 3 ? atoi(argv[3]) : 0;
    uint32_t seed = argc > 4 ? (uint32_t)strtoul(argv[4], 0, 0) : 20261226u;
    const char *prompt = argc > 5 ? argv[5] : "JULIET:\n";
    llm_backend b = {put_x, mv, st, img, LLM_KV};
    fputs(prompt, stdout);
    if (argc > 6 && !strcmp(argv[6], "story"))
        llm_story(&b, &S, prompt, n, greedy, seed, emit_story);
    else
        llm_generate(&b, &S, prompt, n ? n : LLM_CTX, greedy, seed, emit);
    putchar('\n');
    return 0;
}
