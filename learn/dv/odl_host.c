// fw/odl_sw.h (the firmware-only training step) on the PC, for learn/dv/test_odl_c.py.
// stdin: km ks lrm lrs blrm blrs, then 4000 weights, 10 biases, then n epochs, then n x (y, 400 x)
// stdout: one line per step "pred p0..p9", then 4000 weights and 10 biases
#include <stdio.h>
#include <stdlib.h>
#include "../../fw/odl_sw.h"

static osw_layer_t L;
static int8_t X[64][OSW_IN];
static int Y[64];

int main(void) {
    osw_rates_t r;
    long v;
    if (scanf("%u %u %u %u %u %u", &r.km, &r.ks, &r.lrm, &r.lrs, &r.blrm, &r.blrs) != 6) return 1;
    for (int k = 0; k < OSW_OUT; k++)
        for (int i = 0; i < OSW_IN; i++) { if (scanf("%ld", &v) != 1) return 1; L.w[k][i] = (int16_t)v; }
    for (int k = 0; k < OSW_OUT; k++) { if (scanf("%ld", &v) != 1) return 1; L.b[k] = (int32_t)v; }
    int n, ep;
    if (scanf("%d %d", &n, &ep) != 2 || n > 64) return 1;
    for (int j = 0; j < n; j++) {
        if (scanf("%d", &Y[j]) != 1) return 1;
        for (int i = 0; i < OSW_IN; i++) { if (scanf("%ld", &v) != 1) return 1; X[j][i] = (int8_t)v; }
    }
    for (int e = 0; e < ep; e++)
        for (int j = 0; j < n; j++) {
            int64_t acc[OSW_OUT];
            uint32_t p[OSW_OUT];
            osw_forward(&L, X[j], acc);
            osw_softmax(acc, &r, p);
            int pred = osw_train_step(&L, X[j], Y[j], &r);
            printf("%d", pred);
            for (int k = 0; k < OSW_OUT; k++) printf(" %u", p[k]);
            printf("\n");
        }
    for (int k = 0; k < OSW_OUT; k++)
        for (int i = 0; i < OSW_IN; i++) printf("%d\n", L.w[k][i]);
    for (int k = 0; k < OSW_OUT; k++) printf("%d\n", L.b[k]);
    return 0;
}
