"""ML-KEM (FIPS 203, August 2024) written straight from the standard, as plain Python.

This is the reference the hardware is checked against. It follows the standard's algorithms
one for one (the numbers in the comments are FIPS 203's algorithm numbers) and was itself checked
against NIST's ACVP test vectors (model/acvp.py, make -C mlkem model). It is written for clarity,
not speed, and it is NOT constant time: never use it to protect anything.

The hash functions come from Python's hashlib (FIPS 202 SHA3-256, SHA3-512, SHAKE128,
SHAKE256), which the standard names in section 4.1.
"""
import hashlib

N = 256
Q = 3329
ZETA = 17

PARAMS = {                     # Table 2: k, eta1, eta2, du, dv
    512: (2, 3, 2, 10, 4),
    768: (3, 2, 2, 10, 4),
    1024: (4, 2, 2, 11, 5),
}


def sizes(ps):
    """(ek, dk, c) lengths in bytes (Table 3)"""
    k, _, _, du, dv = PARAMS[ps]
    return 384 * k + 32, 768 * k + 96, 32 * (du * k + dv)


# ---- 4.1 the hash functions ----------------------------------------------------------------------
def H(s):
    return hashlib.sha3_256(s).digest()


def J(s):
    return hashlib.shake_256(s).digest(32)


def G(c):
    d = hashlib.sha3_512(c).digest()
    return d[:32], d[32:]


def PRF(eta, s, b):
    return hashlib.shake_256(s + bytes([b])).digest(64 * eta)


def XOF(rho, i, j, n):
    """the first n bytes of SHAKE128(rho || i || j) (the standard's incremental XOF, read at once)"""
    return hashlib.shake_128(rho + bytes([i, j])).digest(n)


# ---- 4.2.1 conversion and compression -------------------------------------------------------------
def bits_to_bytes(b):                       # Algorithm 3
    out = bytearray(len(b) // 8)
    for i in range(len(b)):
        out[i // 8] += b[i] << (i % 8)
    return bytes(out)


def bytes_to_bits(B):                       # Algorithm 4
    return [(B[i // 8] >> (i % 8)) & 1 for i in range(8 * len(B))]


def compress(d, x):                         # (4.7): round((2^d / q) x) mod 2^d
    # round(a / q) for an integer a and odd q is floor((2a + q) / 2q)
    return ((2 * (x << d) + Q) // (2 * Q)) % (1 << d)


def decompress(d, y):                       # (4.8): round((q / 2^d) y)
    return ((Q * y << 1) + (1 << d)) >> (d + 1)


def byte_encode(d, F):                      # Algorithm 5
    b = []
    for i in range(N):
        a = F[i]
        for j in range(d):
            b.append(a & 1)
            a >>= 1
    return bits_to_bytes(b)


def byte_decode(d, B):                      # Algorithm 6
    m = (1 << d) if d < 12 else Q
    b = bytes_to_bits(B)
    return [sum(b[i * d + j] << j for j in range(d)) % m for i in range(N)]


# ---- 4.2.2 sampling --------------------------------------------------------------------------------
def sample_ntt(B):                          # Algorithm 7; B = rho || j || i (34 bytes)
    a = []
    n = 168
    stream = hashlib.shake_128(B).digest(n)
    p = 0
    while len(a) < N:
        if p + 3 > len(stream):             # squeeze more (the same stream, longer)
            n += 168
            stream = hashlib.shake_128(B).digest(n)
        C = stream[p:p + 3]
        p += 3
        d1 = C[0] + 256 * (C[1] % 16)
        d2 = C[1] // 16 + 16 * C[2]
        if d1 < Q:
            a.append(d1)
        if d2 < Q and len(a) < N:
            a.append(d2)
    return a


def sample_poly_cbd(eta, B):                # Algorithm 8; B has 64 eta bytes
    b = bytes_to_bits(B)
    f = []
    for i in range(N):
        x = sum(b[2 * i * eta + j] for j in range(eta))
        y = sum(b[2 * i * eta + eta + j] for j in range(eta))
        f.append((x - y) % Q)
    return f


# ---- 4.3 the NTT -------------------------------------------------------------------------------------
def bitrev7(r):
    return int("{:07b}".format(r)[::-1], 2)


ZETAS = [pow(ZETA, bitrev7(i), Q) for i in range(128)]            # Appendix A, first table
GAMMAS = [pow(ZETA, 2 * bitrev7(i) + 1, Q) for i in range(128)]   # Appendix A, second table


def ntt(f):                                 # Algorithm 9
    f = list(f)
    i = 1
    ln = 128
    while ln >= 2:
        for start in range(0, N, 2 * ln):
            z = ZETAS[i]
            i += 1
            for j in range(start, start + ln):
                t = z * f[j + ln] % Q
                f[j + ln] = (f[j] - t) % Q
                f[j] = (f[j] + t) % Q
        ln //= 2
    return f


def ntt_inv(f):                             # Algorithm 10
    f = list(f)
    i = 127
    ln = 2
    while ln <= 128:
        for start in range(0, N, 2 * ln):
            z = ZETAS[i]
            i -= 1
            for j in range(start, start + ln):
                t = f[j]
                f[j] = (t + f[j + ln]) % Q
                f[j + ln] = z * (f[j + ln] - t) % Q
        ln *= 2
    return [x * 3303 % Q for x in f]        # 3303 = 128^-1 mod q


def base_case_multiply(a0, a1, b0, b1, g):  # Algorithm 12
    return (a0 * b0 + a1 * b1 * g) % Q, (a0 * b1 + a1 * b0) % Q


def multiply_ntts(f, g):                    # Algorithm 11
    h = [0] * N
    for i in range(128):
        h[2 * i], h[2 * i + 1] = base_case_multiply(f[2 * i], f[2 * i + 1], g[2 * i], g[2 * i + 1], GAMMAS[i])
    return h


def padd(a, b):
    return [(x + y) % Q for x, y in zip(a, b)]


def psub(a, b):
    return [(x - y) % Q for x, y in zip(a, b)]


# ---- 5 K-PKE --------------------------------------------------------------------------------------------
def kpke_keygen(ps, d):                     # Algorithm 13
    k, eta1, _, _, _ = PARAMS[ps]
    rho, sigma = G(d + bytes([k]))
    n = 0
    A = [[sample_ntt(rho + bytes([j, i])) for j in range(k)] for i in range(k)]
    s = []
    for i in range(k):
        s.append(sample_poly_cbd(eta1, PRF(eta1, sigma, n)))
        n += 1
    e = []
    for i in range(k):
        e.append(sample_poly_cbd(eta1, PRF(eta1, sigma, n)))
        n += 1
    sh = [ntt(x) for x in s]
    eh = [ntt(x) for x in e]
    th = []
    for i in range(k):
        acc = eh[i]
        for j in range(k):
            acc = padd(acc, multiply_ntts(A[i][j], sh[j]))
        th.append(acc)
    ek = b"".join(byte_encode(12, t) for t in th) + rho
    dk = b"".join(byte_encode(12, x) for x in sh)
    return ek, dk


def kpke_encrypt(ps, ek, m, r):             # Algorithm 14
    k, eta1, eta2, du, dv = PARAMS[ps]
    n = 0
    th = [byte_decode(12, ek[384 * i:384 * (i + 1)]) for i in range(k)]
    rho = ek[384 * k:384 * k + 32]
    A = [[sample_ntt(rho + bytes([j, i])) for j in range(k)] for i in range(k)]
    y = []
    for i in range(k):
        y.append(sample_poly_cbd(eta1, PRF(eta1, r, n)))
        n += 1
    e1 = []
    for i in range(k):
        e1.append(sample_poly_cbd(eta2, PRF(eta2, r, n)))
        n += 1
    e2 = sample_poly_cbd(eta2, PRF(eta2, r, n))
    yh = [ntt(x) for x in y]
    u = []
    for i in range(k):                      # u = NTT^-1(A^T o y) + e1
        acc = [0] * N
        for j in range(k):
            acc = padd(acc, multiply_ntts(A[j][i], yh[j]))
        u.append(padd(ntt_inv(acc), e1[i]))
    mu = [decompress(1, b) for b in byte_decode(1, m)]
    acc = [0] * N
    for j in range(k):
        acc = padd(acc, multiply_ntts(th[j], yh[j]))
    v = padd(padd(ntt_inv(acc), e2), mu)
    c1 = b"".join(byte_encode(du, [compress(du, x) for x in ui]) for ui in u)
    c2 = byte_encode(dv, [compress(dv, x) for x in v])
    return c1 + c2


def kpke_decrypt(ps, dk, c):                # Algorithm 15
    k, _, _, du, dv = PARAMS[ps]
    c1, c2 = c[:32 * du * k], c[32 * du * k:]
    u = [[decompress(du, x) for x in byte_decode(du, c1[32 * du * i:32 * du * (i + 1)])] for i in range(k)]
    v = [decompress(dv, x) for x in byte_decode(dv, c2)]
    sh = [byte_decode(12, dk[384 * i:384 * (i + 1)]) for i in range(k)]
    acc = [0] * N
    for i in range(k):
        acc = padd(acc, multiply_ntts(sh[i], ntt(u[i])))
    w = psub(v, ntt_inv(acc))
    return byte_encode(1, [compress(1, x) for x in w])


# ---- 6 ML-KEM internal algorithms ------------------------------------------------------------------------
def keygen_internal(ps, d, z):              # Algorithm 16
    ek, dkp = kpke_keygen(ps, d)
    return ek, dkp + ek + H(ek) + z


def encaps_internal(ps, ek, m):             # Algorithm 17
    K, r = G(m + H(ek))
    return K, kpke_encrypt(ps, ek, m, r)


def decaps_internal(ps, dk, c):             # Algorithm 18
    k = PARAMS[ps][0]
    dkp = dk[:384 * k]
    ekp = dk[384 * k:768 * k + 32]
    h = dk[768 * k + 32:768 * k + 64]
    z = dk[768 * k + 64:768 * k + 96]
    m2 = kpke_decrypt(ps, dkp, c)
    K2, r2 = G(m2 + h)
    Kbar = J(z + c)
    c2 = kpke_encrypt(ps, ekp, m2, r2)
    return K2 if c == c2 else Kbar


# ---- 7 input checking -------------------------------------------------------------------------------------
def ek_check(ps, ek):                       # 7.2: type check and modulus check
    k = PARAMS[ps][0]
    if len(ek) != 384 * k + 32:
        return False
    return all(byte_encode(12, byte_decode(12, ek[384 * i:384 * (i + 1)])) == ek[384 * i:384 * (i + 1)]
               for i in range(k))


def dk_check(ps, dk):                       # 7.3: type check and hash check
    k = PARAMS[ps][0]
    if len(dk) != 768 * k + 96:
        return False
    return H(dk[384 * k:768 * k + 32]) == dk[768 * k + 32:768 * k + 64]
