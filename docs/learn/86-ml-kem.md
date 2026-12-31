# 86. Quantum-safe key exchange in hardware: ML-KEM

`mlkem/` turns the Nexys A7 into a post-quantum key-exchange engine. A PC sends requests over
Ethernet: make a key pair, encapsulate a secret to someone's public key, decapsulate a ciphertext
with the key the board keeps. The board answers in a few hundred microseconds, all in RTL with no
CPU, and a VGA screen shows how long each operation takes and how many it does a second. The
algorithm is **ML-KEM**, the module-lattice key-encapsulation mechanism of NIST's FIPS 203
(August 2024), in all three of its parameter sets. The board's keys and ciphertexts work with
OpenSSL's ML-KEM, and the tests prove it both ways.

What you'll meet:

- why a quantum computer breaks today's key exchange, and what a **KEM** is
- **learning with errors**: why noisy linear equations are hard to solve, and how a public key is
  built from them
- K-PKE, the small public-key encryption scheme inside ML-KEM, and the **Fujisaki-Okamoto**
  transform that turns it into a KEM that survives chosen-ciphertext attacks, with **implicit
  rejection**
- the polynomial ring, and the **number-theoretic transform** (NTT) that makes multiplying
  polynomials cheap, including why ML-KEM's NTT stops one layer early
- SHA-3 and SHAKE: the **Keccak sponge**, one round a clock
- rejection sampling, centred binomial noise, compression and byte encoding
- a **microcoded engine**: a small instruction set, a ROM, two big units and a byte memory
- Barrett reduction and division by a constant with a multiply and a shift, checked over every input
- **constant-time** decapsulation, and what that does and doesn't protect
- a ring-oscillator random source with **SP 800-90B health tests**, and why that is still not a
  certified random number generator
- checks: NIST's ACVP vectors, OpenSSL interop, a pixel-exact screen and a formal proof that found
  two real bugs

![the screen during a bench run of ML-KEM-768 in production mode (keygen, encapsulate to its own
key, decapsulate, compare, over and over): 314 us a keygen, 387 us an encaps, 497 us a decaps,
834 complete key exchanges a second. A frame captured from the VGA pins of the simulated board
after a whole simulated second; the last-job and TRNG counters change while the frame is drawn,
so their digits are torn](img/86-screen.png)

## 86.1 Why a new key exchange

Every HTTPS connection starts by agreeing on a secret key over an open network. Today that is done
with Diffie-Hellman on an elliptic curve (X25519, guide 62) or with RSA. Both rest on problems
(discrete logarithms, factoring) that a large enough quantum computer would solve quickly with
Shor's algorithm. Nobody has such a computer yet, but traffic recorded today can be decrypted the
day one exists ("harvest now, decrypt later"), so the key exchange has to change before then.

NIST ran a competition from 2016 and in August 2024 published three standards. FIPS 203 is the
key exchange: **ML-KEM**, built from the CRYSTALS-Kyber submission. Browsers and OpenSSL already
use it, usually next to X25519 in a "hybrid" so that a break of either one alone isn't enough.

ML-KEM is a **KEM**, a key-encapsulation mechanism, not a Diffie-Hellman exchange:

| | |
|---|---|
| KeyGen | Alice makes an encapsulation key **ek** (public) and a decapsulation key **dk** (secret) |
| Encaps(ek) | Bob makes a fresh 32-byte shared secret **K** and a ciphertext **c** that carries it; he sends c |
| Decaps(dk, c) | Alice gets the same K back from c |

On this board the PC plays Bob or asks the board to, and the board plays Alice with dk kept in its
memory: the PC never sees dk (unless you load one).

| | ML-KEM-512 | ML-KEM-768 | ML-KEM-1024 |
|---|---|---|---|
| NIST security category | 1 (like AES-128) | 3 (like AES-192) | 5 (like AES-256) |
| k (module rank) | 2 | 3 | 4 |
| ek / dk / c bytes | 800 / 1,632 / 768 | 1,184 / 2,400 / 1,088 | 1,568 / 3,168 / 1,568 |

## 86.2 Learning with errors

Solving `A s = t` for s is easy (Gaussian elimination), even modulo a prime. Add a little noise,
`A s + e = t` with e small and unknown, and it becomes hard: elimination mixes the errors until they
are as big as everything else. That is the **learning with errors** problem (LWE), and the best
known attacks, classical or quantum, take exponential time in the dimension.

ML-KEM uses a structured version, **module-LWE**. The numbers are polynomials with 256
coefficients modulo q = 3329, multiplied modulo X^256 + 1 (the ring R_q). A is a k x k matrix of
such polynomials, s and e are vectors of k small polynomials (coefficients in -3..3 or -2..2), and
the public key is

    t = A s + e        ek = (t, rho)        dk = s

where A isn't sent at all: it is expanded from a 32-byte seed rho with SHAKE128, so anyone can
rebuild it. Recovering s from (A, t) is a module-LWE problem.

## 86.3 K-PKE: encrypting one 256-bit message

Inside ML-KEM is a small public-key encryption scheme, K-PKE (FIPS 203 algorithms 13 to 15). To
encrypt a 32-byte message m to (t, A), with fresh small vectors y, e1 and a small polynomial e2:

    u = A^T y + e1
    v = t^T y + e2 + Decompress_1(m)        (each message bit becomes 0 or about q/2)

To decrypt with s:

    v - s^T u = e^T y + e2 - s^T e1 + Decompress_1(m)

Everything except the message is a sum of products of small things, so it stays small; each
coefficient is near 0 for a 0 bit and near q/2 for a 1 bit, and rounding (`Compress_1`) gives m
back. The noise has to stay below q/4 for that to work; the parameters make a failure
astronomically unlikely. u and v are **compressed** before sending (only the top du or dv bits of
each coefficient are kept), which adds a little more noise and makes the ciphertext much shorter.

## 86.4 From encryption to a KEM: Fujisaki-Okamoto

K-PKE alone is only secure against eavesdroppers. An attacker who can send chosen ciphertexts to
a decryptor and watch what happens can learn s bit by bit. ML-KEM wraps it in a variant of the
**Fujisaki-Okamoto transform** (algorithms 16 to 18):

    Encaps(ek):   m random;  (K, r) = G(m || H(ek));  c = K-PKE.Encrypt(ek, m, r)
    Decaps(dk, c):
        m' = K-PKE.Decrypt(s, c)
        (K', r') = G(m' || h)              h = H(ek), stored in dk
        K-bar = J(z || c)                  z: a secret random 32 bytes, stored in dk
        c' = K-PKE.Encrypt(ek, m', r')     re-encrypt with the randomness m' implies
        return K' if c' == c, else K-bar

All the encryption randomness r comes from m, so decapsulation can recompute the exact ciphertext
and check it. A ciphertext that wasn't made honestly fails the check, and then the decapsulator
returns a pseudorandom K-bar instead of an error: **implicit rejection**. The attacker gets a key
that just doesn't match anything, and learns nothing from it, as long as the check doesn't leak
through timing (86.10). G is SHA3-512, H is SHA3-256, J is SHAKE256.

FIPS 203 also asks for two input checks, which the board does: an ek's coefficients must all be
below q (section 7.2; "EK REJECTED" on the screen) and a loaded dk's stored hash must match its ek
(7.3; "DK REJECTED").

## 86.5 Multiplying polynomials: the NTT

Most of the work is multiplying polynomials of 256 coefficients. Schoolbook is 65,536
multiplications. The **number-theoretic transform** is the FFT done in arithmetic modulo q: with a
root of unity zeta (FIPS 203 uses zeta = 17, a primitive 256th root of unity mod 3329) it maps a
polynomial to its values at the roots, where multiplication is pointwise.

There is a catch that shapes the whole design: a full NTT of length 256 for X^256 + 1 needs a
512th root of unity, and 3329 - 1 = 3328 = 2^8 x 13 isn't divisible by 512. So ML-KEM's NTT stops
one layer early: 7 layers of butterflies, leaving 128 pairs of coefficients, each a degree-1
polynomial modulo (X^2 - gamma_i). "Pointwise" multiplication is then 128 small products
(algorithm 12):

    (a0 + a1 X)(b0 + b1 X) mod (X^2 - gamma) = (a0 b0 + a1 b1 gamma) + (a0 b1 + a1 b0) X

The keys are stored and used in the NTT domain (t-hat, s-hat), so most multiplies are a
transform of the vector y, the 128 small products, and one inverse transform at the end. The
inverse ends with a scale by 128^-1 = 3303 mod q.

The polynomial unit (`rtl/mk_poly.sv`) keeps 18 polynomial **slots** (two 12-bit coefficients a
24-bit word, 128 words each). An NTT runs in place, a butterfly a clock: read a pair of words, one
modular multiply by zeta, add and subtract, write back 9 clocks later. 7 layers take 961 clocks;
the inverse (with its scale pass) 1,099. Multiply-accumulate of two slots in the NTT domain takes
141 clocks.

## 86.6 Hashing: Keccak, a round a clock

ML-KEM uses four SHA-3 functions, all built on the 1600-bit Keccak permutation: SHA3-256 (H),
SHA3-512 (G), SHAKE128 (the XOF that expands A) and SHAKE256 (J, and the PRF that makes the noise).
A **sponge** XORs input into the first r bytes of the state (the rate: 136 bytes for SHA3-256 and
SHAKE256, 72 for SHA3-512, 168 for SHAKE128), permutes, repeats, then pads and squeezes output out
of the same r bytes, permuting again when it runs out.

`rtl/mk_hash.sv` does one of the 24 rounds a clock (theta, rho, pi, chi, iota over 1600 bits: a
few thousand LUTs, the biggest block in the design). It absorbs from two runs of the byte memory
plus up to two literal bytes (so "rho || i || j" needs no copying), and it either writes the output
to memory or **streams** it straight into the polynomial unit's samplers, permuting the next block
while the samplers eat the last one.

## 86.7 Sampling

Two kinds of random polynomial:

- **SampleNTT** (algorithm 7) turns SHAKE128(rho || j || i) into a uniform polynomial in the NTT
  domain: take 3 bytes, split into two 12-bit numbers, keep each one below q, throw away the rest
  (rejection sampling, about 19% thrown away). The board never stores A: each entry is sampled
  from the stream and multiplied into the accumulator on the fly (the MACA instruction), and
  regenerated when it is needed again. The number of bytes needed depends on rho, so keygen and
  encaps take slightly different times for different keys. That is fine: rho is public.
- **SamplePolyCBD** (algorithm 8) makes the small noise: for eta = 2, each coefficient is (sum of 2
  random bits) - (sum of 2 random bits), a centred binomial in -2..2; eta = 3 gives -3..3. It
  takes 64 eta bytes of SHAKE256(sigma || N) a polynomial.

## 86.8 Compression and encoding

`Compress_d(x) = round(2^d x / q) mod 2^d` keeps the top d bits of a coefficient;
`Decompress_d(y) = round(q y / 2^d)` goes back, nearly. ByteEncode_d packs 256 d-bit numbers into
32 d bytes. The PACK instruction compresses and encodes in one pass and can at the same time
compare each byte with a byte already in memory, which is exactly decapsulation's c' == c check,
without writing c' anywhere.

Dividing by q in hardware is done with a multiply and a shift:

    Compress_d(x) = ((x << (d+1)) + q) * 20642679 >> 37    (mod 2^d)

The constant is 2^37 / (2q) rounded up. Whether a multiply-shift equals a true division depends
on the input range, so `dv/test_model.py` checks it for every numerator below 2^24 (16 million
values) and every (d, x) pair. Reduction mod q is Barrett's:

    t = (x * 10079) >> 25;  r = x - t q;  if r >= q then r -= q        (any x < 2^25)

also checked for all 33 million inputs. Exhaustive checks are cheap here and remove all doubt;
nothing is left to "it worked in the tests".

## 86.9 The engine

ML-KEM is a long recipe of a few kinds of steps. Rather than one big state machine per operation,
the board has a small **microcoded engine** (`rtl/mk_engine.sv`):

| | |
|---|---|
| instructions | 128 bits, 17 opcodes: HASH, CBD, MACA, MAC, NTT, INTT, ADD, SUB, UNPACK, PACK, COPY, CMP, SEL, CHK, JDET, JMP, END |
| ROM | 998 instructions: 6 programs (keygen, encaps, encaps to the stored key, decaps, the bench's decaps, load dk) for each of the 3 sets, written in Python (`model/mk_isa.py`) and turned into a SystemVerilog case table by `model/gen.py` |
| byte memory | 16 KB: the input buffer (what the PC writes), the output buffer, the stored key, scratch, plus the TRNG's buffer above it for the hash unit |
| sequencer | fetch, start the instruction's unit, wait for it; CHK stops the program with a status if a flag is set (a coefficient >= q, a compare that differed, the TRNG not OK) |

The same programs run in Python on a model of the engine (`model/mk_hw.py`), which is checked
against NIST's vectors; the RTL is then checked against the model's memory, bit for bit. Writing
the algorithm once, in a form both can run, kept the hardware simple: changing an algorithm step
means changing a list in Python, not a state machine.

Measured at 50 MHz:

| | keygen | encaps | decaps |
|---|---|---|---|
| ML-KEM-512 | 196 us | 253 us | 344 us |
| ML-KEM-768 | 304 us | 377 us | 497 us |
| ML-KEM-1024 | 433 us | 520 us | 678 us |

The sequencer runs one instruction at a time, so the hash unit and the polynomial unit mostly take
turns (except where the hash streams straight into a sampler); overlapping them is the obvious
next speed-up.

## 86.10 Constant time, and what it doesn't cover

If decapsulation took longer for a bad ciphertext than for a good one (for example, by stopping at
the first differing byte), an attacker could tell which of their crafted ciphertexts decrypted
"correctly" and rebuild the key from the answers. The board's decapsulation always re-encrypts the
whole ciphertext, compares every byte, computes both K' and K-bar, and selects one with SEL, which
reads both and writes one whatever the comparison said. `dv/test_blocks.py` checks that valid and
modified ciphertexts take exactly the same number of clocks, for every set; the board test checks
it again through the network.

The screen and counters deliberately don't show how many decapsulations hit implicit rejection:
that number would be the same oracle by another route.

Constant time is only the first step. Power draw and electromagnetic emissions depend on the data
being processed, and published attacks have recovered Kyber / ML-KEM keys from power traces of
unprotected implementations, some from very few traces. Protecting against that takes masking (splitting every secret into random shares) and
shuffling, which this design doesn't do (86.13).

## 86.11 Randomness

Keygen needs 64 random bytes (d and z) and encaps 32 (m). They must be unpredictable: anyone who
can guess m can compute K.

The board's source (`rtl/mk_trng.sv`) is 8 **ring oscillators** (odd chains of 3 to 17 inverters
in LUTs, each oscillating at its own frequency with jitter), sampled every 4 clocks through
two flip-flops and XORed into one raw bit. Two continuous **health tests** from NIST SP 800-90B
section 4.4 watch the raw bits:

- **repetition count**: 41 identical bits in a row fails (cutoff 1 + ceil(20 / H) for a false-alarm
  rate of 2^-20 and an assumed H = 0.5 bits of min-entropy a bit)
- **adaptive proportion**: in each window of 1,024 bits, 793 or more equal to the window's first
  bit fails (the binomial's 1 - 2^-20 quantile; `dv/test_model.py` recomputes both cutoffs)

A failure stops all jobs that need random seeds (status "TRNG FAIL", the screen in red) until
reset. Seeds are SHAKE256 of a 32-byte pool and the 256 newest raw bytes; the pool is replaced
from the same output each time, so within a power-on the output never repeats even if the raw
bits were to. (The pool is block RAM that starts at zero with every power-up, so only new raw
bits make the first seeds after power-up unpredictable; and no seeds are given until the start-up
test has passed *and* the 256-byte buffer has been filled once, so the first seeds don't hash the
buffer's power-up zeros.)

What this is **not**: an assessed entropy source. Nobody has measured how much entropy these
oscillators really give; H = 0.5 is an assumption, and the health tests only catch a source that
has died or become very biased, not one that is subtly predictable. Neighbouring samples are
correlated. A real design needs an SP 800-90B assessment of the source on the actual chip and an
SP 800-90A/C construction around it. In test mode (SW15) the `'T'` request returns the raw bytes,
so you can collect and look at them.

## 86.12 The network and the screen

The PC talks UDP to port 28910 through netstack (the pure-RTL UDP/IP stack, `netstack/`): write the input
buffer, run a job, read the output, read counters (`mlkem/README.md` has the byte layout). The
board serves one request at a time and drops anything that arrives meanwhile; the PC client waits
for each reply and resends after a timeout. That rule keeps the design deadlock-free: netstack can't
send while it is delivering, so a design that waited for the stack in both directions could stall
forever.

The formal proof of the network side (`formal/mk_udp`, k-induction over any datagrams, any
back-pressure and any grant timing) found two real bugs that every simulation had passed:

- the core takes the memory grant back one clock after a request finishes; a new request starting
  in exactly that clock could ride on the old grant and lose its first writes. The fix: a grant
  only counts while the request is up.
- a `'T'` reply's length followed the live test-mode switch; flipping SW15 during the reply could
  make it run on to 2,048 bytes. The fix: latch the mode when the request comes.

The screen (`rtl/mk_text.sv`, `rtl/mk_vga.sv`) is 80 x 30 text cells. A field writer runs
through the table of fields (`model/mk_screen.py`) over and over, turning each counter into
decimal with a 32-clock double-dabble, and writes the cells into the text memory the VGA side
reads. The board test grabs a frame from the VGA pins and compares it pixel for pixel with the
model's picture of the same counters.

## 86.13 Security limits, plainly

- The random source isn't assessed (86.11). Treat keys from this board as demonstration keys.
- No protection against power, electromagnetic or fault attacks; only decapsulation timing is
  constant.
- Anyone on the network can use the board's key (decapsulate), replace it, or read K as it goes
  back to the PC. There is no authentication and no encryption on the wire. On a real device K
  would never leave the chip.
- The key sits in block RAM, readable over JTAG, and is not wiped at power-down.
- In test mode the seeds come from the PC; the screen says so in red.

## 86.14 Checks

| | |
|---|---|
| `make model` | the reference (FIPS 203 written out) passes NIST's 240 ACVP vectors, and fails them with one constant changed; the microprogram model passes them; Barrett, Compress and Decompress over every input; the health cutoffs from the formulas |
| `make test` | Keccak against `hashlib`; the polynomial unit against the reference; the engine against the vectors, the model, and kyber-py (a second, independent implementation) on random keys and hostile inputs; constant-time decapsulation |
| `make board` | the whole board, a PC on its Ethernet pins: NIST vectors over the network, OpenSSL both ways, the bench, a stuck TRNG, refusals, hostile and careless datagrams, VGA frames pixel-exact |
| `make formal` | the network side (k-induction), and 6 mutants it must catch |

The OpenSSL test is the one that would catch a misreading of the standard that the model and the
RTL shared: the board makes a key pair and OpenSSL encapsulates to it; OpenSSL makes one and the
board encapsulates; both sides must agree on K.

A full second of the board simulated (50 million clocks) caught one more bug that the short tests
couldn't: with the bench switched on from power-up, the bench counted the TRNG's start-up refusals
as hundreds of failures before the first window of health tests had passed. It now waits.

The review found two more, both in what a real user does rather than what the tests did. A dk
load that was refused (a typo in the file, a wrong set) marked the stored key as gone, although
the refusal happens before anything is copied: a key the board had made itself, which never
leaves the board, was lost for good. The key now stays usable after any refused load, or a keygen
stopped by the TRNG. And a W that ran past the end of the input buffer (0x1000) wrote on into the
output buffer; the bytes past the buffer are now dropped, the reply says how many were written,
and the formal proof checks that network writes stay inside the buffer.

## 86.15 Try it

    make -C mlkem model test board        # ~1 minute after the Verilator builds
    make -C mlkem demo                    # the model plays the board: board K == OpenSSL K
    make -C mlkem acvp                    # 240 NIST vectors through the protocol
    make -C formal mk_udp

On the board (PC at 192.168.7.1/24, board at 192.168.7.10): `make -C mlkem demo
BOARD=192.168.7.10`; SW14 starts the bench and the bars fill in; SW15 allows test mode for
`host/mk_host.py acvp --board 192.168.7.10`.

Things to try next: overlap the hash unit and the polynomial unit; add masking to the NTT and measure the cost; collect a few megabytes of raw TRNG bits
and run NIST's SP 800-90B entropy estimators on them; add ML-DSA (FIPS 204) signatures, which
reuse the same Keccak and much of the NTT.
