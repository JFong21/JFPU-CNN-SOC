// fw/wg_crypto.h on the PC, for wg/dv/test_fw_crypto.py. One command per line on stdin, hex
// arguments, the result in hex on stdout:
//   hash <data>                     BLAKE2s-256
//   mac <key32> <data>              keyed BLAKE2s-128
//   hmac <key32> <data>
//   kdf3 <key32> <data>             three outputs, space separated
//   seal <key32> <ctr> <aad> <pt>   ciphertext || tag (WireGuard nonce)
//   open <key32> <ctr> <aad> <ct>   plaintext, or "fail"
//   sealn <key32> <nonce12> <aad> <pt>, openn ...   (RFC nonce)
//   poly <key32> <msg>              Poly1305 tag
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "../../../fw/wg_crypto.h"

static uint8_t A[4096], B[4096], C[4096], D[4096], O[8192];
static size_t unhex(const char *s, uint8_t *o) {
    size_t n = 0;
    if (!strcmp(s, "-")) return 0;
    while (s[0] && s[1]) { unsigned v; sscanf(s, "%2x", &v); o[n++] = (uint8_t)v; s += 2; }
    return n;
}
static void hex(const uint8_t *p, size_t n) { for (size_t i = 0; i < n; i++) printf("%02x", p[i]); }

int main(void) {
    static char line[40000], cmd[16], a[10000], b[10000], c[10000], d[10000];
    while (fgets(line, sizeof line, stdin)) {
        a[0] = b[0] = c[0] = d[0] = 0;
        int k = sscanf(line, "%15s %9999s %9999s %9999s %9999s", cmd, a, b, c, d);
        if (k < 1) continue;
        size_t na = unhex(a, A), nb = unhex(b, B), nc = unhex(c, C), nd = unhex(d, D);
        if (!strcmp(cmd, "hash")) { wg_hash2(O, A, na, 0, 0); hex(O, 32); }
        else if (!strcmp(cmd, "mac")) { wg_mac(O, A, B, nb); hex(O, 16); }
        else if (!strcmp(cmd, "hmac")) { wg_hmac(O, A, B, nb, 0, 0); hex(O, 32); }
        else if (!strcmp(cmd, "kdf3")) { wg_kdf(O, O + 32, O + 64, A, B, nb); hex(O, 32); printf(" "); hex(O + 32, 32); printf(" "); hex(O + 64, 32); }
        else if (!strcmp(cmd, "seal")) { wg_aead_seal(O, A, strtoull(b, 0, 16), D, nd, C, nc); hex(O, nd + 16); }
        else if (!strcmp(cmd, "open")) { if (wg_aead_open(O, A, strtoull(b, 0, 16), D, nd - 16, C, nc)) printf("fail"); else hex(O, nd - 16); }
        else if (!strcmp(cmd, "sealn")) { wg_aead_seal_n(O, A, B, D, nd, C, nc); hex(O, nd + 16); }
        else if (!strcmp(cmd, "openn")) { if (nd < 16 || wg_aead_open_n(O, A, B, D, nd - 16, C, nc)) printf("fail"); else hex(O, nd - 16); }
        else if (!strcmp(cmd, "poly")) { poly_t p; poly_init(&p, A); poly_update(&p, B, nb); poly_finish(&p, O); hex(O, 16); }
        printf("\n");
        fflush(stdout);
    }
    return 0;
}
