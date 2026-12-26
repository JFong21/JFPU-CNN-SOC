// The boot ROM's signature check on the real hardware (guide 49): fw/hss_verify.h with the secure
// boot unit's engine, run on RFC 8554's two test cases (fw/sb_rfc_vectors.h, from
// sboot/vectors/rfc8554_appendix_f.txt): each must verify, and must fail with one bit of the
// message, the signature or the public key changed. Test case 2's top tree is LMOTS W4, so this
// covers the parameter set the boot images (W8) don't. Prints the cycles of each good check.
// A DDR2 program, started by the secure boot ROM like any other (make sb-test).
#include "soc.h"
#include "hss_verify.h"
#include "sb_rfc_vectors.h"

static uint32_t cycles(void) {
    uint32_t c;
    __asm__ volatile ("csrr %0, mcycle" : "=r"(c));
    return c;
}

static uint8_t msg[256], sig[4096], pub[64];

static int run(const char *name, const uint8_t *p, const uint8_t *m, uint32_t ml,
               const uint8_t *s, uint32_t sl) {
    int bad = 0;
    for (uint32_t i = 0; i < 60; i++) pub[i] = p[i];
    for (uint32_t i = 0; i < ml; i++) msg[i] = m[i];
    for (uint32_t i = 0; i < sl; i++) sig[i] = s[i];
    uint32_t t0 = cycles();
    int r = hss_verify(pub, 60, msg, ml, sig, sl, 0);
    uint32_t t1 = cycles();
    puts_("sbtest: "); puts_(name); puts_(r ? " REFUSED" : " verifies"); puts_(" in ");
    putdec(t1 - t0); puts_(" cycles\n");
    bad |= r != 0;
    msg[ml / 2] ^= 0x10;
    bad |= hss_verify(pub, 60, msg, ml, sig, sl, 0) == 0;
    msg[ml / 2] ^= 0x10;
    sig[sl - 7] ^= 0x01;                  // in the bottom tree's path
    bad |= hss_verify(pub, 60, msg, ml, sig, sl, 0) == 0;
    sig[sl - 7] ^= 0x01;
    sig[100] ^= 0x80;                     // in the top level's one-time signature
    bad |= hss_verify(pub, 60, msg, ml, sig, sl, 0) == 0;
    sig[100] ^= 0x80;
    pub[59] ^= 0x04;
    bad |= hss_verify(pub, 60, msg, ml, sig, sl, 0) == 0;
    pub[59] ^= 0x04;
    bad |= hss_verify(pub, 60, msg, ml, sig, sl - 1, 0) == 0;
    return bad;
}

void main(void) {
    int bad = run("RFC 8554 test case 1", tc1_pub, tc1_msg, sizeof tc1_msg, tc1_sig, sizeof tc1_sig);
    bad |= run("RFC 8554 test case 2", tc2_pub, tc2_msg, sizeof tc2_msg, tc2_sig, sizeof tc2_sig);
    puts_(bad ? "sbtest: FAIL\n" : "sbtest: all good, all altered copies refused\n");
    SCRATCH = bad ? SIM_FAIL : SIM_PASS;
    for (;;) ;
}
