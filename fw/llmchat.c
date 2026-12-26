// The tiny language model as a chat program for the Nexys A7 board (guide 47): the board top
// board/nexys_a7_llm_top.sv (the LLM = 1 SoC with the real DDR2 behind the MIG) runs this, and
// host/llm_chat.py on the PC sends it a prompt and prints the story as each character arrives.
//
// DDR2 starts out empty on a board, so the PC sends the model image first (897 KiB, ~9 s at
// 1 Mbaud). It stays there across CPU resets and reloads of this program, as long as the FPGA
// stays configured: the program checks it at reset and the PC asks before sending it again.
//
// The UART protocol (1 Mbaud 8N1). Replies are text lines starting with '#', so a terminal shows
// them too; the story itself is plain text.
//   'S'                         -> "#sum XXXXXXXX ok|bad\n"   DDR2's image checksum (fw/mkllmsum.py's)
//   'L' len(u32 LE) + len bytes -> "#load XXXXXXXX ok|bad\n"  stored at DDR2 byte 0; the checksum
//                                  of those bytes, and whether the whole model is now good
//                                  len: a multiple of 4, at most the image (else "#err len\n",
//                                  after the bytes that follow it are thrown away)
//   'G' flags(u8) n(u16 LE) seed(u32 LE) prompt '\0'
//                               -> the prompt's continuation, n characters, as it is written,
//                                  then 0x04 and "#stats chars C cycles T per_char P slides S\n"
//                                  flags: bit 0 greedy (else temperature 0.8), bit 1 software only
//                                  (the core's nn.mac, ~10x slower). Any byte sent while it writes
//                                  stops it (the byte is dropped). Without a good model:
//                                  "#err nomodel\n" and nothing else
//   A command whose bytes stop for more than 50 ms is dropped: "#err timeout\n" (a lost byte in a
//   load: the model is then not good, and the PC sends it again)
// The prompt may be any length (the last 255 bytes are kept); characters outside the model's
// 65 are read as '\n' (llm_index). Text longer than the 128-character context slides it
// (llm_story, fw/llm_model.h): the PC reference, llm/model/llm_ref.c "story", prints the same.
//
// LEDs: 0 checking, 1 waiting with a good model, 2 waiting without one, 4 loading, 8 writing;
// LED15..8 count characters. The 7-segment display shows the last story's characters per second.
#include <stdint.h>
#include "soc.h"
#include "nn.h"
#include "llm_hw.h"
#include "llm_sum.h"

#define PROMPT_MAX 255

static llm_state S;
static char prompt[PROMPT_MAX + 1];
static int model_ok;
static uint32_t chars, t_first, t_last;
static int stopped;

// Every byte of a command must follow the one before within GAP_CYCLES (50 ms; the PC sends a
// command in one write). A longer gap means bytes were lost on the line, or the PC program was
// stopped half way: the command is dropped with "#err timeout" and the board waits for the next
// one, instead of reading the next command's bytes as this one's (which only the CPU reset
// button would end).
#define GAP_CYCLES (CLK_HZ / 20)
static int getc_to(void) {
    uint32_t t0 = CYCLES;
    while (!(UART_STATUS & UART_RX_VALID))
        if (CYCLES - t0 > GAP_CYCLES) return -1;
    return (uint8_t)UART_DATA;
}

static uint8_t getc_(void) {
    while (!(UART_STATUS & UART_RX_VALID)) ;
    return (uint8_t)UART_DATA;
}

// Throw away whatever the PC is still sending (the rest of a rejected command), until a gap
static void drain_rx(void) {
    while (getc_to() >= 0) ;
    UART_STATUS = UART_RX_OVERRUN;
}


static void puts_u(const char *s) {
    while (*s) uart_putc((uint8_t)*s++);
}

static void err_timeout(void) {
    drain_rx();
    puts_u("#err timeout\n");
}

static void puthex_u(uint32_t v) {
    for (int i = 28; i >= 0; i -= 4) uart_putc((uint8_t)"0123456789abcdef"[(v >> i) & 15]);
}

static void putdec_u(uint32_t v) {
    char b[11];
    int i = 0;
    do { b[i++] = (char)('0' + v % 10); v /= 10; } while (v);
    while (i) uart_putc((uint8_t)b[--i]);
}

static uint32_t to_bcd(uint32_t v) {
    uint32_t r = 0;
    for (int s = 0; s < 32 && v; s += 4) { r |= (v % 10) << s; v /= 10; }
    return r;
}

// ddrboot's checksum (fw/ddrboot.c, fw/mkllmsum.py) over DDR2's first n words, through the cache
static uint32_t ddr_sum(uint32_t n) {
    const volatile uint32_t *w = (const volatile uint32_t *)DDR;
    uint32_t s = 0;
    for (uint32_t i = 0; i < n; i++) s = ((s << 1) | (s >> 31)) + w[i];
    return s;
}

static void check_model(void) {
    model_ok = ddr_sum(LLM_IMAGE_BYTES / 4) == LLM_IMAGE_SUM;
}

static void cmd_sum(void) {
    uint32_t s = ddr_sum(LLM_IMAGE_BYTES / 4);
    model_ok = s == LLM_IMAGE_SUM;
    puts_u("#sum ");
    puthex_u(s);
    puts_u(model_ok ? " ok\n" : " bad\n");
}

// The bytes go into DDR2 through the write-back data cache; fence.i writes every dirty line
// back, so the matrix engine (which reads DDR2 itself, not through the cache) sees them
static void cmd_load(void) {
    uint32_t len = 0;
    for (int i = 0; i < 4; i++) {
        int c = getc_to();
        if (c < 0) { err_timeout(); return; }
        len |= (uint32_t)c << (8 * i);
    }
    if ((len & 3) || len > LLM_IMAGE_BYTES) {
        drain_rx();                         // the image that follows is not commands
        puts_u("#err len\n");
        return;
    }
    LEDS = 4;
    volatile uint8_t *p = (volatile uint8_t *)DDR;
    uint32_t i = 0;
    for (int c; i < len && (c = getc_to()) >= 0; i++) p[i] = (uint8_t)c;
    __asm__ volatile ("fence.i" ::: "memory");
    if (i < len) {                          // bytes lost: whatever was stored is not the model
        check_model();
        err_timeout();
        return;
    }
    uint32_t s = ddr_sum(len / 4);
    check_model();
    puts_u("#load ");
    puthex_u(s);
    puts_u(model_ok ? " ok\n" : " bad\n");
}

static int emit(char c) {
    uint32_t t = CYCLES;
    if (!chars) t_first = t;
    t_last = t;
    chars++;
    LEDS = 8 | (chars & 0xFF) << 8;
    uart_putc((uint8_t)c);
    putc_(c);
    if (UART_STATUS & UART_RX_VALID) {      // the PC asked to stop
        (void)UART_DATA;
        stopped = 1;
        return 1;
    }
    return 0;
}

static void cmd_generate(void) {
    uint8_t h[7];                           // flags, n (2), seed (4)
    for (int i = 0; i < 7; i++) {
        int c = getc_to();
        if (c < 0) { err_timeout(); return; }
        h[i] = (uint8_t)c;
    }
    uint32_t flags = h[0];
    uint32_t n = h[1] | (uint32_t)h[2] << 8;
    uint32_t seed = h[3] | (uint32_t)h[4] << 8 | (uint32_t)h[5] << 16 | (uint32_t)h[6] << 24;
    int len = 0;
    for (int c; (c = getc_to()) != 0; ) {
        if (c < 0) { err_timeout(); return; }
        if (len == PROMPT_MAX) {            // keep the last PROMPT_MAX bytes
            for (int i = 1; i < PROMPT_MAX; i++) prompt[i - 1] = prompt[i];
            len--;
        }
        prompt[len++] = (char)c;
    }
    prompt[len] = 0;
    if (!model_ok) {
        puts_u("#err nomodel\n");
        return;
    }
    const llm_backend *b = (flags & 2) ? &SW : &HW;
    chars = 0;
    stopped = 0;
    puts_(prompt);
    uint32_t e0 = MVE_TOTAL, t0 = CYCLES;
    llm_story(b, &S, prompt, (int)n, flags & 1, seed, emit);
    uint32_t t1 = CYCLES;
    // the story's length sets how often the context slid: once at the first full context, then
    // every LLM_CTX - LLM_SLIDE + 1 positions
    int fed = len > 0 ? len - 1 : 0;
    uint32_t pos = (uint32_t)fed + chars, slides = 0;
    if (pos > LLM_CTX) slides = 1 + (pos - LLM_CTX - 1) / (LLM_CTX - LLM_SLIDE + 1);
    uart_putc(4);
    puts_u("#stats chars ");
    putdec_u(chars);
    puts_u(" cycles ");
    putdec_u(t1 - t0);
    puts_u(" per_char ");
    putdec_u(chars > 1 ? (t_last - t_first) / (chars - 1) : 0);
    puts_u(" engine ");
    putdec_u(MVE_TOTAL - e0);
    puts_u(" slides ");
    putdec_u(slides);
    puts_u(stopped ? " stopped\n" : "\n");
    if (t1 != t0) SEG7 = to_bcd((uint32_t)((uint64_t)chars * CLK_HZ / (t1 - t0)));
    puts_("\nllmchat: chars ");
    putdec(chars);
    puts_(" cycles ");
    putdec(t1 - t0);
    putc_('\n');
}

int main(void) {
    LEDS = 0;
    SEG7_BLANK = 0;
    SEG7 = 0;
    hw_init();
    check_model();
    puts_u(model_ok ? "llmchat: model ok\n" : "llmchat: no model in DDR2, run host/llm_chat.py --load\n");
    puts_(model_ok ? "llmchat: model ok\n" : "llmchat: no model\n");
    for (;;) {
        LEDS = model_ok ? 1 : 2;
        switch (getc_()) {
            case 'S': cmd_sum(); break;
            case 'L': cmd_load(); break;
            case 'G': cmd_generate(); break;
            default: break;                 // anything else (a stop byte arriving late): ignored
        }
    }
}
