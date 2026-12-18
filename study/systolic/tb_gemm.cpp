// Verilator test bench for rtl/systolic/sa_gemm.
//   Vsa_gemm SEED M K N [M K N ...]
// For each GEMM: random int8 A (M x K) and W (K x N), packed into the engine's layout
// (see the headers of gemm_os.sv / gemm_ws.sv), run, read back every OUT entry and
// compare with a plain C++ matmul. Prints one line per GEMM:
//   gemm M K N cycles=<start to done> ok|FAIL
// The cycle count is from the start pulse to the done pulse. Loading the memories is
// not counted: in a real accelerator they are filled by the previous layer or by DMA.
#include "Vsa_gemm.h"
#include "verilated.h"
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <vector>
#include <random>

#ifndef DF
#define DF 0
#endif
#ifndef RR
#define RR 8
#endif
#ifndef CC
#define CC 8
#endif

static Vsa_gemm *top;
static uint64_t cyc;
static void tick() {
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    cyc++;
}
static void ld(int sel, uint32_t addr, int lane, int8_t v) {
    top->ld_we = 1; top->ld_sel = sel; top->ld_addr = addr; top->ld_lane = lane;
    top->ld_data = (uint8_t)v;
    tick();
    top->ld_we = 0;
}
static int32_t rd(uint32_t addr, int lane) {
    top->rd_addr = addr; top->rd_lane = lane;
    tick();
    top->clk = 0; top->eval();
    return (int32_t)top->rd_data;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    if (argc < 5) { fprintf(stderr, "usage: %s SEED M K N ...\n", argv[0]); return 2; }
    top = new Vsa_gemm;
    std::mt19937 rng(atoi(argv[1]));
    top->rst_n = 0; top->start = 0; top->ld_we = 0; tick(); tick();
    top->rst_n = 1; tick();
    int fails = 0;
    for (int a = 2; a + 2 < argc; a += 3) {
        int M = atoi(argv[a]), K = atoi(argv[a + 1]), N = atoi(argv[a + 2]);
        std::vector<int8_t> A(M * K), W(K * N);
        for (auto &x : A) x = (int8_t)(rng() & 0xFF);
        for (auto &x : W) x = (int8_t)(rng() & 0xFF);
        auto Aat = [&](int m, int k) -> int8_t { return (m < M && k < K) ? A[m * K + k] : 0; };
        auto Wat = [&](int k, int n) -> int8_t { return (k < K && n < N) ? W[k * N + n] : 0; };
        int MT = (M + RR - 1) / RR, NT = (N + CC - 1) / CC, KT = (K + RR - 1) / RR;
        if (DF != 2) {
            for (int mt = 0; mt < MT; mt++) for (int k = 0; k < K; k++)
                for (int i = 0; i < RR; i++) ld(0, mt * K + k, i, Aat(mt * RR + i, k));
            for (int nt = 0; nt < NT; nt++) for (int k = 0; k < K; k++)
                for (int j = 0; j < CC; j++) ld(1, nt * K + k, j, Wat(k, nt * CC + j));
        } else {
            for (int m = 0; m < M; m++) for (int kt = 0; kt < KT; kt++)
                for (int i = 0; i < RR; i++) ld(0, m * KT + kt, i, Aat(m, kt * RR + i));
            for (int nt = 0; nt < NT; nt++) for (int kt = 0; kt < KT; kt++)
                for (int i = 0; i < RR; i++) for (int j = 0; j < CC; j++)
                    ld(1, (nt * KT + kt) * RR + i, j, Wat(kt * RR + i, nt * CC + j));
        }
        top->cfg_m = M; top->cfg_k = K; top->cfg_n = N;
        top->start = 1; tick(); top->start = 0;
        uint64_t c0 = cyc, lim = cyc + 100000000ULL;
        while (!top->done && cyc < lim) tick();
        uint64_t cycles = cyc - c0;
        bool ok = top->done;
        tick();
        int bad = 0;
        // a GEMM with a zero dimension finishes at once and writes nothing: nothing to read
        for (int m = 0; m < M && ok && K > 0; m++) for (int n = 0; n < N; n++) {
            int32_t ref = 0;
            for (int k = 0; k < K; k++) ref += (int32_t)Aat(m, k) * Wat(k, n);
            int32_t got = (DF != 2) ? rd(n * MT + m / RR, m % RR)
                                    : rd((n / CC) * M + m, n % CC);
            if (got != ref) {
                if (bad < 5) fprintf(stderr, "  m=%d n=%d got %d want %d\n", m, n, got, ref);
                bad++;
            }
        }
        ok = ok && bad == 0;
        printf("gemm %d %d %d cycles=%llu %s\n", M, K, N, (unsigned long long)cycles,
               ok ? "ok" : "FAIL");
        fflush(stdout);
        if (!ok) fails++;
    }
    delete top;
    return fails ? 1 : 0;
}
