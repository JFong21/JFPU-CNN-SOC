// Floating-point workload for the F extension (guide 43): the same C built three ways,
//
//   fpbench_soft  -march=rv32im   every float operation a libgcc soft-float call (__addsf3 ...)
//   fpbench       -march=rv32imf  the core's FPU, -ffp-contract=off: each a*b+c is a multiply
//                                 and an add, rounded separately, exactly as the soft build does
//   fpbench_fma   -march=rv32imf  the FPU with GCC's default contraction: a*b+c becomes one
//                                 fmadd.s (fused: one rounding, a little more accurate)
//
// IEEE 754 single precision with round-to-nearest-even gives one right answer for every
// operation, so fpbench_soft and fpbench must print the SAME checksums, bit for bit: the
// hardware against libgcc's software implementation on 100k+ real operations (make fp-test
// compares them). fpbench_fma rounds differently (fewer roundings), so its checksums differ;
// it has to pass the same accuracy checks.
//
// Four kernels, each a thing an embedded float program does, each checked for being right
// (not just for matching):
//   fft      256-point complex FFT and its inverse: two tones found in the right bins, and the
//            round trip gives the signal back
//   kalman   a 4-state Kalman filter tracking a target in 2D from noisy positions (the drone's
//            tracker problem): the estimate ends closer to the truth than the measurements
//   attitude gyro integration of a quaternion with normalisation (sqrt and divide every
//            step), against the closed-form rotation
//   dense    a 32x32 float matrix-vector layer with ReLU, 40 times (multiply-add bound)
//
// A third reference: the same file compiled for the PC (fphost.h, x86 SSE is IEEE single
// too) prints the same checksums; make fp-test checks that as well.
//
// sqrt in the soft build: there is no libm here (-nostdlib), so sqrt_sw below does it with
// integers, correctly rounded, like fsqrt.s must.
#ifdef FP_HOST
#include "fphost.h"                     // the PC build: printf instead of the SoC console
#else
#include "soc.h"
#endif

typedef union { float f; uint32_t u; } fu_t;
static uint32_t bits(float f) { fu_t x; x.f = f; return x.u; }
#if !defined(__riscv_flen) && !defined(FP_HOST)
static float from_bits(uint32_t u) { fu_t x; x.u = u; return x.f; }
#endif

#if defined(__riscv_flen) || defined(FP_HOST)
static float sqrt_(float x) { return __builtin_sqrtf(x); }      // fsqrt.s (-fno-math-errno)
#else
// correctly rounded (to nearest even) square root of a positive finite float, in integers
static uint32_t isqrt64(uint64_t m, uint64_t *rem) {
    uint64_t r = 0, b = 1ull << 62;
    while (b > m) b >>= 2;
    while (b) {
        if (m >= r + b) { m -= r + b; r = (r >> 1) + b; }
        else r >>= 1;
        b >>= 2;
    }
    *rem = m;
    return (uint32_t)r;
}
static float sqrt_(float x) {
    uint32_t u = bits(x);
    if ((u & 0x7FFFFFFFu) == 0 || (u >> 31)) return x;         // +-0 (negatives not used here)
    int e = (int)((u >> 23) & 0xFF);
    uint32_t m = u & 0x7FFFFFu;
    if (e == 0) { while (!(m & 0x800000u)) { m <<= 1; e--; } e++; } else m |= 0x800000u;
    int E = e - 127 - 23;                                       // x = m * 2^E
    if (E & 1) { m <<= 1; E--; }
    int s = (m >= (1u << 24)) ? 24 : 26;                        // root gets exactly 25 bits
    uint64_t rem;
    uint32_t r = isqrt64((uint64_t)m << s, &rem);
    uint32_t q = r >> 1;
    if ((r & 1) && (rem != 0 || (q & 1))) q++;                  // guard, sticky, ties to even
    int ex = (E - s) / 2 + 1;
    if (q >> 24) { q >>= 1; ex++; }
    return from_bits((uint32_t)(ex + 23 + 127) << 23 | (q & 0x7FFFFFu));
}
#endif

static float fabs_(float x) { return x < 0 ? -x : x; }

static uint32_t lcg = 12345u;
static float noise(void) {                      // uniform in [-1, 1)
    lcg = lcg * 1664525u + 1013904223u;
    return (float)(int32_t)lcg * (1.0f / 2147483648.0f);
}

static uint32_t ck;                             // checksum of a kernel's results (their bits)
static void mix(float f) { ck = (ck << 5 | ck >> 27) ^ bits(f); }

static int bad;
static void check(int ok, const char *what) {
    if (!ok) { puts_("  FAIL "); puts_(what); putc_('\n'); bad++; }
}

// ---- fft --------------------------------------------------------------------------------
#define N 256
static float re[N], im[N], x0[N];

static void fft(int inv) {
    for (int i = 1, j = 0; i < N; i++) {                        // bit-reversed order
        int b = N >> 1;
        for (; j & b; b >>= 1) j ^= b;
        j |= b;
        if (i < j) { float t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; }
    }
    for (int len = 2; len <= N; len <<= 1) {
        // w = exp(-+2 pi i / len), by repeated squaring of exp(2 pi i / N)'s conjugate
        float wr = 0.99969881869620422f, wi = 0.024541228522912288f;
        for (int l = N; l > len; l >>= 1) { float t = wr * wr - wi * wi; wi = 2.0f * wr * wi; wr = t; }
        if (!inv) wi = -wi;
        for (int i = 0; i < N; i += len) {
            float cr = 1.0f, ci = 0.0f;
            for (int k = 0; k < len / 2; k++) {
                int a = i + k, b = a + len / 2;
                float tr = re[b] * cr - im[b] * ci, ti = re[b] * ci + im[b] * cr;
                re[b] = re[a] - tr; im[b] = im[a] - ti;
                re[a] = re[a] + tr; im[a] = im[a] + ti;
                float t = cr * wr - ci * wi; ci = cr * wi + ci * wr; cr = t;
            }
        }
    }
    if (inv) for (int i = 0; i < N; i++) { re[i] *= 1.0f / N; im[i] *= 1.0f / N; }
}

static void k_fft(void) {
    // two tones (bins 10 and 37) and a little noise; the tones by a rotation recurrence
    float c1 = 1, s1 = 0, c2 = 1, s2 = 0;
    const float a1c = 0.97003125319454400f, a1s = 0.24298017990326387f;   // 2 pi 10 / 256
    const float a2c = 0.61523159058062684f, a2s = 0.78834642762660623f;   // 2 pi 37 / 256
    for (int i = 0; i < N; i++) {
        x0[i] = c1 + 0.5f * s2 + 0.01f * noise();
        re[i] = x0[i]; im[i] = 0;
        float t = c1 * a1c - s1 * a1s; s1 = c1 * a1s + s1 * a1c; c1 = t;
        t = c2 * a2c - s2 * a2s; s2 = c2 * a2s + s2 * a2c; c2 = t;
    }
    fft(0);
    float p10 = re[10] * re[10] + im[10] * im[10], p37 = re[37] * re[37] + im[37] * im[37];
    float other = 0;
    for (int k = 1; k < N / 2; k++) {
        float p = re[k] * re[k] + im[k] * im[k];
        mix(p);
        if (k != 10 && k != 37 && p > other) other = p;
    }
    // amplitude 1 -> |X| = N/2 = 128 (power 16384); 0.5 -> 64 (4096)
    check(fabs_(sqrt_(p10) - 128.0f) < 1.0f && fabs_(sqrt_(p37) - 64.0f) < 1.0f, "fft: tone bins");
    check(other < 30.0f, "fft: nothing else stands out");
    fft(1);
    float err = 0;
    for (int i = 0; i < N; i++) { float d = fabs_(re[i] - x0[i]) + fabs_(im[i]); if (d > err) err = d; mix(re[i]); }
    check(err < 1e-4f, "fft: inverse gives the signal back");
}

// ---- kalman -----------------------------------------------------------------------------
static void k_kalman(void) {
    const float dt = 0.1f, q = 0.001f, r = 4.0f;                 // process, measurement noise
    float x[4] = {0, 0, 0, 0};                                  // px py vx vy
    float P[4][4];
    for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) P[i][j] = i == j ? 100.0f : 0.0f;
    float tx = 3, ty = -2, tvx = 1.5f, tvy = 0.8f;              // the truth
    float e_meas = 0, e_est = 0;
    for (int step = 0; step < 200; step++) {
        tx += tvx * dt; ty += tvy * dt;
        float zx = tx + 3.4f * noise(), zy = ty + 3.4f * noise();   // uniform, var ~3.85
        // predict: x = F x, P = F P F' + Q (F: position += velocity * dt)
        x[0] += dt * x[2]; x[1] += dt * x[3];
        float FP[4][4];
        for (int j = 0; j < 4; j++) {
            FP[0][j] = P[0][j] + dt * P[2][j]; FP[1][j] = P[1][j] + dt * P[3][j];
            FP[2][j] = P[2][j];                FP[3][j] = P[3][j];
        }
        for (int i = 0; i < 4; i++) {
            P[i][0] = FP[i][0] + dt * FP[i][2]; P[i][1] = FP[i][1] + dt * FP[i][3];
            P[i][2] = FP[i][2];                 P[i][3] = FP[i][3];
            P[i][i] += q;
        }
        // update with z = H x + v, H = [I 0]: S = P[0:2][0:2] + R, K = P[:,0:2] S^-1
        float s00 = P[0][0] + r, s01 = P[0][1], s10 = P[1][0], s11 = P[1][1] + r;
        float det = s00 * s11 - s01 * s10;
        float i00 = s11 / det, i01 = -s01 / det, i10 = -s10 / det, i11 = s00 / det;
        float K[4][2];
        for (int i = 0; i < 4; i++) {
            K[i][0] = P[i][0] * i00 + P[i][1] * i10;
            K[i][1] = P[i][0] * i01 + P[i][1] * i11;
        }
        float y0 = zx - x[0], y1 = zy - x[1];
        for (int i = 0; i < 4; i++) x[i] += K[i][0] * y0 + K[i][1] * y1;
        float P0[4], P1[4];
        for (int j = 0; j < 4; j++) { P0[j] = P[0][j]; P1[j] = P[1][j]; }
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++) P[i][j] -= K[i][0] * P0[j] + K[i][1] * P1[j];
        if (step >= 100) {
            e_meas += (zx - tx) * (zx - tx) + (zy - ty) * (zy - ty);
            e_est  += (x[0] - tx) * (x[0] - tx) + (x[1] - ty) * (x[1] - ty);
        }
        mix(x[0]); mix(x[1]); mix(P[0][0]);
    }
    check(e_est < 0.25f * e_meas, "kalman: estimate beats the raw measurements by 4x");
    check(fabs_(x[2] - tvx) < 0.2f && fabs_(x[3] - tvy) < 0.2f, "kalman: velocity found");
}

// ---- attitude ---------------------------------------------------------------------------
static void k_attitude(void) {
    float q0 = 1, q1 = 0, q2 = 0, q3 = 0;
    const float wz = 0.5f, dt = 0.01f;                          // rad/s about z, 100 Hz
    for (int i = 0; i < 1000; i++) {
        float gx = 0.001f * noise(), gy = 0.001f * noise(), gz = wz;
        float h = 0.5f * dt;
        float d0 = -q1 * gx - q2 * gy - q3 * gz, d1 = q0 * gx + q2 * gz - q3 * gy;
        float d2 = q0 * gy - q1 * gz + q3 * gx,  d3 = q0 * gz + q1 * gy - q2 * gx;
        q0 += h * d0; q1 += h * d1; q2 += h * d2; q3 += h * d3;
        float n = sqrt_(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
        q0 /= n; q1 /= n; q2 /= n; q3 /= n;
        mix(q3);
    }
    // 10 s at 0.5 rad/s = 5 rad: q = (cos 2.5, 0, 0, sin 2.5)
    check(fabs_(q0 - (-0.80114361554693370f)) < 2e-3f && fabs_(q3 - 0.59847214410395644f) < 2e-3f,
          "attitude: 5 rad about z");
    check(fabs_(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3 - 1.0f) < 1e-5f, "attitude: unit quaternion");
}

// ---- dense ------------------------------------------------------------------------------
#define D 32
static float W[D][D], v[D], o[D];
static void k_dense(void) {
    for (int i = 0; i < D; i++) { v[i] = noise(); for (int j = 0; j < D; j++) W[i][j] = 0.25f * noise(); }
    for (int rep = 0; rep < 40; rep++) {
        for (int i = 0; i < D; i++) {
            float acc = 0.01f;
            for (int j = 0; j < D; j++) acc += W[i][j] * v[j];
            o[i] = acc > 0 ? acc : 0;
        }
        float mx = 0;
        for (int i = 0; i < D; i++) if (o[i] > mx) mx = o[i];
        float inv = mx > 0 ? 1.0f / mx : 1.0f;                 // keep it from growing or dying
        for (int i = 0; i < D; i++) { v[i] = o[i] * inv - 0.3f; mix(v[i]); }
    }
    float s = 0;
    for (int i = 0; i < D; i++) s += v[i];
    check(s == s && fabs_(s) < 32.0f, "dense: finite, in range");
}

// ---------------------------------------------------------------------------------------
static void run(const char *name, void (*k)(void), uint32_t *total) {
    ck = 0;
    uint32_t t0 = CYCLES;
    k();
    uint32_t t = CYCLES - t0;
    *total += t;
    puts_("fp "); puts_(name); puts_(" cycles "); putdec(t); puts_(" checksum "); puthex(ck); putc_('\n');
}

int main(void) {
#ifdef __riscv_flen
    puts_("fpbench: hardware FPU (rv32imf");
#ifdef FP_FUSED
    puts_(", fused multiply-add");
#endif
    puts_(")\n");
#elif defined(FP_HOST)
    puts_("fpbench: host build (the PC's own IEEE single precision)\n");
#else
    puts_("fpbench: soft-float (rv32im, libgcc)\n");
#endif
    uint32_t total = 0;
    run("fft", k_fft, &total);
    run("kalman", k_kalman, &total);
    run("attitude", k_attitude, &total);
    run("dense", k_dense, &total);
#ifdef __riscv_flen
    uint32_t fl;
    __asm__ volatile("csrr %0, fflags" : "=r"(fl));
    puts_("fp fflags "); puthex(fl); putc_('\n');
    check((fl & 0x18) == 0, "no divide by zero or invalid operation");
#endif
    puts_("fp total cycles "); putdec(total); putc_('\n');
    puts_(bad ? "fpbench FAIL\n" : "fpbench PASS\n");
#ifdef FP_HOST
    return bad;                                                 // fphost.h: run on the PC
#else
    SCRATCH = bad ? SIM_FAIL : SIM_PASS;
    for (;;) ;
#endif
}
