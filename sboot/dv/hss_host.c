// The boot ROM's verifier (fw/hss_verify.h, software SHA-256) built for the PC, for
// sboot/dv/test_hss_c.py. Reads lines "PUB MSG SIG" (hex, '-' for empty) from stdin and prints the
// result code (0 = good) and the bottom-level Q for each.
#define SB_SW
#define SB_HOST
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../../fw/hss_verify.h"

static uint8_t *unhex(const char *s, uint32_t *n) {
    size_t l = strcmp(s, "-") ? strlen(s) : 0;
    // 8 spare bytes: the streaming hash may read the aligned word past a message's end
    uint8_t *b = calloc(l / 2 + 8, 1);
    for (size_t i = 0; i < l / 2; i++) sscanf(s + 2 * i, "%2hhx", &b[i]);
    *n = (uint32_t)(l / 2);
    return b;
}

int main(void) {
    static char a[1 << 20], m[1 << 20], s[1 << 20];
    while (scanf("%s %s %s", a, m, s) == 3) {
        uint32_t na, nm, ns;
        uint8_t *pa = unhex(a, &na), *pm = unhex(m, &nm), *ps = unhex(s, &ns), q[32] = {0};
        // the message at every alignment: the image is aligned, but the stream has to cope
        int r = hss_verify(pa, na, pm, nm, ps, ns, q);
        for (int off = 1; off < 4; off++) {
            uint8_t *mm = calloc(nm + 16, 1);
            memcpy(mm + off, pm, nm);
            if (hss_verify(pa, na, mm + off, nm, ps, ns, 0) != r) r = 99;
            free(mm);
        }
        printf("%d ", r);
        for (int i = 0; i < 32; i++) printf("%02x", q[i]);
        printf("\n");
        free(pa); free(pm); free(ps);
    }
    return 0;
}
