// Secure boot ROM (guide 49): the boot loader of the SECURE build. Like fw/ddrboot.c it starts a
// program from DDR2 (0x8010_0000, fw/link_ddr.ld), but only one signed with the key whose hash the
// secure boot unit holds (sboot/rtl/sbu.sv, KEYHASH):
//
//   1. The image in DDR2 (the simulation's model starts with it; a board after a reset still has
//      it): its header, then the signature block after it (sboot/host/sbsign.py): the public key
//      must hash to KEYHASH, the HSS signature (RFC 8554) must verify over the image and the
//      block's header, and its security version must be at least MIN_SVN.
//   2. Refused, or nothing there: wait for one on the UART, 'L' + length (u32 LE) + the signed
//      file. The length must be exactly what the file's own fields add up to (a cut-off transfer
//      is refused). Answer 'K', or 'E' and the reason ('1' header, '2' signature block or length,
//      '3' wrong key, '4' bad signature, '5' rollback), and wait again.
//   3. Good: record what it starts (MEASURE = the signature's message digest Q, SVN), set
//      VERIFIED, DBG_EN if the image allows JTAG debug, and LOCKED, all in one write, so nothing
//      the image does can change them until the next reset. fence.i, jump to the entry point.
//      DBG_EN only takes on a board built to allow it (CONFIG.DBG_OK, enforced by the hardware):
//      a debug-signed image runs anywhere the key is trusted, so production boards keep JTAG shut.
//
// It trusts nothing in the writable data memory: there are no tables, every constant is an
// immediate in the code (instruction memory, which only the debugger could write, and the debugger
// is held off until a signed image allows it). fw/link_sboot.ld fails the link if any constant
// data or initialised variable appears; the only exception is the text it prints.
// SB_SW: the same ROM with SHA-256 in software, to measure what the engine is worth.
// One hart: the SECURE build has no second one.
#include "soc.h"
#include "hss_verify.h"

#define DDR_IMG   0x80100000u
#define IMG_MAX   (3u << 20)
#define SIG_MAX   16384u
#define IMG_MAGIC 0x5550464Au
#define SB_MAGIC  0x4253464Au          // "JFSB" as a little-endian word
#define SBU       0x1A000000u
#define SB_KEYHASH(k) REG(SBU + 0x100 + 4 * (k))
#define SB_MIN_SVN    REG(SBU + 0x120)
#define SB_CONFIG     REG(SBU + 0x124)  // bit 0: this board lets a debug-signed image open JTAG
#define SB_BOOT       REG(SBU + 0x140)
#define SB_SVN        REG(SBU + 0x144)
#define SB_MEASURE(k) REG(SBU + 0x160 + 4 * (k))
#define SB_VERIFIED   0x1u
#define SB_DBG_EN     0x2u
#define SB_LOCKED     0x80000000u
#define FLAG_DEBUG    0x1u

static void say(const char *s) { while (*s) putc_(*s++); }
static void say_hex(uint32_t v) {
    for (int i = 28; i >= 0; i -= 4) {
        uint32_t d = (v >> i) & 0xF;
        putc_((char)(d < 10 ? '0' + d : 'a' + d - 10));
    }
}
static void say_dec(uint32_t v) {
    char b[10];
    int n = 0;
    do { b[n++] = (char)('0' + v % 10); v /= 10; } while (v);
    while (n) putc_(b[--n]);
}
static uint32_t cycles(void) {
    uint32_t c;
    __asm__ volatile ("csrr %0, mcycle" : "=r"(c));
    return c;
}
static uint32_t le32(const uint8_t *p) {
    return p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

enum { OK = 0, E_HEADER = 1, E_SIGBLOCK = 2, E_KEY = 3, E_SIG = 4, E_ROLLBACK = 5 };

static const char *why(int r) {
    if (r == E_HEADER)   return "no image or a bad header";
    if (r == E_SIGBLOCK) return "no signature block, or the wrong length";
    if (r == E_KEY)      return "signed with another key";
    if (r == E_SIG)      return "the signature does not match (altered image?)";
    return "older than the minimum security version (rollback)";
}

typedef struct {
    uint32_t entry, svn, flags;
    uint8_t  q[32];
} boot_info;

// The checks, in order. n = the bytes the UART brought, 0 when the image was already in DDR2.
static int check(uint32_t n, boot_info *bi) {
    const uint8_t *b = (const uint8_t *)DDR_IMG;
    uint32_t len = le32(b + 4);
    bi->entry = le32(b + 8);
    if (le32(b) != IMG_MAGIC || len < 32 || len > IMG_MAX - 76 || (len & 15) ||
        bi->entry < DDR_IMG || bi->entry >= DDR_IMG + len)
        return E_HEADER;
    const uint8_t *blk = b + len;
    if (le32(blk) != SB_MAGIC) return E_SIGBLOCK;
    bi->flags = le32(blk + 4);
    bi->svn   = le32(blk + 8);
    uint32_t siglen = le32(blk + 12);
    if (siglen > SIG_MAX || len + 76 + siglen > IMG_MAX || (n && n != len + 76 + siglen))
        return E_SIGBLOCK;

    // the public key in the block must be the one the hardware trusts
    uint8_t h[32];
    sb_ctx c;
    sb_init(&c);
    sb_update(&c, blk + 16, 60);
    sb_final(&c, h);
    uint32_t diff = 0;
    for (int k = 0; k < 8; k++) diff |= le32(h + 4 * k) ^ SB_KEYHASH(k);
    if (diff) return E_KEY;

    // the signature, over the image and the block's first 16 bytes (magic, flags, svn, siglen)
    if (hss_verify(blk + 16, 60, b, len + 16, blk + 76, siglen, bi->q)) return E_SIG;
    if (bi->svn < SB_MIN_SVN) return E_ROLLBACK;
    return OK;
}

static uint8_t uart_getc(void) {
    while (!(UART_STATUS & UART_RX_VALID)) ;
    return (uint8_t)UART_DATA;
}

static uint32_t load_over_uart(void) {
    volatile uint8_t *p = (volatile uint8_t *)DDR_IMG;
    for (;;) {
        while (uart_getc() != 'L') ;
        uint32_t len = 0;
        for (int i = 0; i < 4; i++) len |= (uint32_t)uart_getc() << (8 * i);
        if (len > IMG_MAX) { uart_putc('E'); uart_putc('0' + E_SIGBLOCK); continue; }
        for (uint32_t i = 0; i < len; i++) p[i] = uart_getc();
        // whatever was in DDR2 after it is not part of this image
        for (uint32_t i = len; i < len + 16 && i < IMG_MAX; i++) p[i] = 0;
        return len;
    }
}

void main(void) {
    uint32_t hart;
    __asm__ volatile ("csrr %0, mhartid" : "=r"(hart));
    if (hart) for (;;) __asm__ volatile ("wfi");
    uint32_t t0 = cycles();
    LEDS = 0x1;
    say("sboot: ");
    if (REG(SBU) != 0x53423031u || (SB_BOOT & SB_LOCKED)) {
        say("no secure boot unit, or it is already locked: stopping\n");
        LEDS = 0x80;
        for (;;) ;
    }
    boot_info bi;
    uint32_t n = 0;
    for (;;) {
        int r = check(n, &bi);
        if (r == OK) break;
        say("REFUSED: ");
        say(why(r));
        say("\n");
        LEDS = 0x80 | (uint32_t)r;
        if (n) { uart_putc('E'); uart_putc((uint8_t)('0' + r)); }
        say("sboot: waiting on the UART\n");
        n = load_over_uart();
        t0 = cycles();
    }
    uint32_t t1 = cycles();
    for (int k = 0; k < 8; k++) SB_MEASURE(k) = le32(bi.q + 4 * k);
    SB_SVN  = bi.svn;
    SB_BOOT = SB_VERIFIED | ((bi.flags & FLAG_DEBUG) ? SB_DBG_EN : 0) | SB_LOCKED;
    if (n) uart_putc('K');
    say("verified in ");
    say_dec(t1 - t0);
    say(" cycles, svn ");
    say_dec(bi.svn);
    if (bi.flags & FLAG_DEBUG)
        say((SB_CONFIG & 1u) ? ", JTAG debug allowed" : ", debug flag ignored (this board keeps JTAG shut)");
    say(", starting at 0x");
    say_hex(bi.entry);
    say("\n");
    LEDS = 0x4;
    __asm__ volatile ("fence.i" ::: "memory");
    ((void (*)(void))bi.entry)();
    for (;;) ;
}
