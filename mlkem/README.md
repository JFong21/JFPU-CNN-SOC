# mlkem: ML-KEM (FIPS 203) key exchange in hardware

The Nexys A7 does post-quantum key exchange in RTL, with no CPU: ML-KEM (FIPS 203, the
lattice-based key-encapsulation mechanism NIST standardised in August 2024, formerly Kyber) in all
three parameter sets, ML-KEM-512, -768 and -1024. A PC asks over Ethernet for key generation,
encapsulation or decapsulation; the decapsulation key stays on the board; a VGA screen shows what
the board is doing, how long each operation takes and how many it does a second. The board talks
to OpenSSL (via Python's `cryptography`) both ways. Learning guide:
[docs/learn/86-ml-kem.md](../docs/learn/86-ml-kem.md).

**Not for real secrets.** This is a learning project: there is no side-channel protection beyond
constant-time decapsulation, the random number source has not been assessed, nothing on the
network is authenticated, and anyone on the network can use the board's key. See "Security
limits" below before you use it for anything.

| | |
|---|---|
| `model/mlkem_ref.py` | FIPS 203 written out as plain Python (algorithms 3 to 18, the input checks of section 7), from the standard's text; checked against NIST's ACVP vectors |
| `model/vectors/`, `model/acvp.py` | the 240 ML-KEM vectors of NIST's ACVP server (keyGen 75, encapDecap 165: encapsulation, decapsulation incl. implicit rejection, both key checks), and the checker |
| `model/mk_isa.py` | the engine's instruction set and the six microprograms a set (keygen, encaps, encaps to the stored key, decaps, the bench's decaps, load dk), 998 instructions |
| `model/mk_hw.py` | the microprograms run in Python on a model of the engine (the specification the RTL matches) |
| `model/mk_screen.py`, `model/gen.py` | the screen layout; writes `rtl/mk_prog.svh` (the ROM) and `rtl/mk_tables.svh` (zetas, Keccak constants, the screen's tables) |
| `rtl/` | `mk_hash` (Keccak-f[1600] a round a clock: SHA3-256/512, SHAKE128/256), `mk_poly` (NTT, multiply, samplers, compress, pack), `mk_red` (Barrett), `mk_engine` (sequencer, 16 KB byte memory), `mk_trng` (ring oscillators + SP 800-90B health tests), `mk_core` (jobs, bench, counters), `mk_udp` (the protocol), `mk_text`, `mk_vga` |
| `board/`, `constraints/`, `scripts/` | Nexys A7 top (netstack for Ethernet), the Vivado build, the open-source estimate |
| `host/mk_host.py` | the PC client: keygen/encaps/decaps/stats/bench/trng, `demo` (board and OpenSSL agree on a key), `acvp` (all 240 vectors through the protocol); `--model` answers from `mk_hw.py` instead of a board |
| `dv/` | model tests, block tests (Keccak, polynomial unit, engine), whole-board tests |
| `../formal/mk_udp/` | the network side: no stall while a reply is due, memory only with the grant, network writes only inside the input buffer (never OUT, never the key), AXI-Stream replies (k-induction), 6 mutants |

Run: `make -C mlkem model | gen | test | board | formal | acvp | demo | lint | est` (see the
Makefile header). Tests need Verilator 5 and `pip install numpy scipy pytest matplotlib
cryptography` (a version with ML-KEM; 51.0.1 was used), and `pip install kyber-py` for the
second-implementation check (skipped without it); formal needs
`formal/setup.sh`.

## How it works

| | |
|---|---|
| parameter sets | ML-KEM-512 (k 2, eta1 3, du 10, dv 4), -768 (3, 2, 10, 4), -1024 (4, 2, 11, 5); q = 3329, n = 256 |
| engine | a microcoded sequencer (128-bit instructions, 998 in a ROM) driving a hash unit and a polynomial unit over a 16 KB byte memory (input, output, the stored key, scratch) and 18 polynomial slots |
| hash unit | Keccak-f[1600] one round a clock (24 clocks a permutation); absorbs from two memory runs and a literal (e.g. rho or r with the indices), squeezes into memory or streams bytes straight into the samplers |
| polynomial unit | NTT and inverse NTT in place (961 / 1,099 clocks, the inverse with its 3303 = 128^-1 scale), multiply-accumulate in the NTT domain (141 clocks), SampleNTT from the SHAKE128 stream into a multiply (A is never stored), CBD from the SHAKE256 stream, ByteDecode/Decompress, Compress/ByteEncode with a byte-for-byte compare (for the re-encryption check) |
| arithmetic | mod q by Barrett (x < 2^25: t = (x * 10079) >> 25, one conditional subtract), Compress_d by a multiply and shift (exact for every input), Decompress_d by an add and shift; all three checked over every input in `dv/test_model.py` |
| decapsulation | re-encrypts and compares the whole ciphertext, computes both K' and K-bar every time, then a constant-time select: the clocks are the same for a valid and a modified ciphertext (tested for every set) |
| key checks | encapsulation checks ek (every coefficient < q, FIPS 203 7.2); loading a dk checks its hash (7.3); a bad key is refused with its own status, and the key already stored stays usable (a refused load, or a keygen stopped by a TRNG failure, never reaches the stored key) |
| randomness | 8 ring oscillators XORed, sampled every 4 clocks, SP 800-90B repetition-count and adaptive-proportion tests; seeds = SHAKE256(pool, 256 raw bytes), and the pool is updated each time; no seeds until the start-up test has passed and the 256-byte buffer has been filled once (see Security limits) |

Clocks at 50 MHz (from the simulation, the same every run for a given key; keygen and encaps
vary by a few clocks with the public seed rho because SampleNTT rejects values >= q):

| | keygen | encaps | decaps | load dk |
|---|---|---|---|---|
| ML-KEM-512 | 9,794 (196 us) | 12,639 (253 us) | ~17,200 (344 us) | 2,679 |
| ML-KEM-768 | 15,215 (304 us) | 18,861 (377 us) | ~24,840 (497 us) | 3,930 |
| ML-KEM-1024 | 21,635 (433 us) | 26,022 (520 us) | ~33,890 (678 us) | 5,181 |

The bench loop (keygen, encaps to its own key, decaps, compare the two keys) runs ML-KEM-768
834 times a board-second in the simulation (a whole second simulated, 50 million clocks).

## Protocol

UDP port 28910, one request a datagram, a reply to each, numbers big-endian. The board serves one
request at a time; a datagram that arrives while a request is being served is dropped and counted
(the PC client waits for each reply and resends after a timeout).

| request | reply |
|---|---|
| `'W' off(16) data` write into the input buffer (ek, c or dk; test-mode seeds d at 0xF00, z at 0xF20, m at 0xF40); bytes that would land at 0x1000 or above (past the buffer) are dropped | `'M' 'K' 'W' 0 off(16) n(16)`, n = the bytes written |
| `'G' job set flags seq(16)` run a job: `'K'` keygen, `'E'` encaps, `'D'` decaps with the stored key, `'L'` load a dk; set 0/1/2; flags bit 0: seeds from the input buffer (test mode only) | when done: `'M' 'K' 'G' status job set flags 0 seq(16) len(16) clocks(32)` |
| `'R' off(16) n(16)` read the output (keygen: ek; encaps: c then K; decaps: K), n <= 1024 | `'M' 'K' 'R' 0 off(16) n(16)` and the bytes |
| `'Q'` | `'M' 'K' 'S' 0` and 41 counters (`host/mk_host.py` STATS) |
| `'B' on` bench on (1) / off (0) | the counters |
| `'T'` (test mode only) | `'M' 'K' 'T' status bits(32)` and the TRNG's 256 raw bytes |

Status: 0 OK, 1 ek rejected, 2 dk rejected, 3 test mode off (seeds from the PC refused), 4 bad
request, 5 no key of that set stored, 6 TRNG failed a health test, 7 bench running, 8 bench
mismatch.

Switches: SW15 test mode (seeds from the PC allowed, for the NIST vectors), SW14 bench, SW13:12
bench set (3 = all in turn), SW10 7-segment (bench passes / last job's clocks), SW7:0 the address
(192.168.7.<SW7:0>, 10 when all off). LEDs: the address, TRNG failed, bench, test mode, busy,
TRNG OK, and flashes for jobs and frames.

## Security limits

Plainly, what this is not:

- **The random numbers are not assessed.** The ring oscillators' entropy has never been measured.
  The health test cutoffs assume 0.5 bits of min-entropy a raw bit, a guess; the tests only catch a
  source that has stopped or become very biased. No SP 800-90B entropy assessment, no SP 800-90A
  DRBG, no reseed rules. The raw bits are visible in test mode (`'T'`) so you can look at them
  yourself (`host/mk_host.py trng`), but a few samples prove nothing. Keys made on this board are
  demonstration keys.
- **No side-channel protection** beyond constant time for decapsulation. Power and
  electromagnetic analysis of NTT-based ML-KEM implementations is a well-studied attack; this
  design has no masking, no shuffling, nothing against fault injection. Keygen and encaps time
  depends on the public seed rho (rejection sampling), which is allowed: rho is public.
- **Decapsulation is an oracle for whoever reaches the port.** Anyone on the network can send
  ciphertexts to the board's key and get the decapsulated key back. ML-KEM is IND-CCA2, so that
  doesn't break it in theory, but in a real system only the key's owner should be able to ask. The
  screen and counters deliberately don't show how many decapsulations hit implicit rejection
  (that count would tell an attacker which ciphertexts were valid).
- **No authentication, no confidentiality on the wire.** The protocol is plain UDP: anyone can
  replace the stored key, read the ek, or watch the shared secret K go back to the PC. On a real
  device K would never leave the chip; here it does, because the board is a calculator for the PC.
- **The key lives in block RAM** until it is overwritten (load, keygen, or the bench: its keygen
  replaces the stored key, and the bench's key is the one left when it stops). It isn't zeroised at
  power-down, and the FPGA's bitstream and memory can be read back over JTAG.
- **Test mode** takes seeds from the PC (needed for the NIST vectors). Anything made in test mode
  is only as secret as the PC's seeds; the screen says so in red. A key made from PC seeds stays
  stored when SW15 is turned off: make a new one (keygen) before relying on it. In test mode `'T'`
  shows the raw bytes the next seeds will hash, so keys made from the TRNG in test mode are not
  secret either.
- **The pool starts from zero** at every power-up (it is block RAM loaded with the bitstream), so
  the seeds don't repeat within a power-on, but nothing carries unpredictability across a power
  cycle except the new raw bits.

## Checks

- `make model`: the reference passes all 240 ACVP vectors and a one-constant change makes it fail;
  `mk_hw.py` (the microprograms) passes them too; Barrett, Compress and Decompress over every input;
  the TRNG cutoffs from SP 800-90B's formulas; the generated tables are current.
- `make test`: the hash unit against `hashlib` (random jobs, the rate edges, paced streams); the
  polynomial unit against the reference (NTT, inverse, multiply, samplers, edge values); the whole
  engine against the vectors (every set) and against `mk_hw.py`'s memory; the engine against
  kyber-py, a second FIPS 203 implementation, on random keys of every set (ek, dk, encaps, decaps of
  valid, random and bit-flipped ciphertexts, ek coefficients q-1/q/q+1/4095, bad dk loads); TRNG
  seeds; the bench's mismatch check; decapsulation clocks equal for valid and modified ciphertexts.
- `make board`: the whole board top with a PC on its RMII pins (netstack's simulated cable): NIST
  vectors through the network in test mode; production mode against OpenSSL both ways for 768 and
  1024, 512 with itself; refusals; the bench (also from power-up); a stuck TRNG (a refused keygen
  keeps the stored key); hostile and careless datagrams (every one-byte request, every request cut
  short, a W past the input buffer, R at the edges, requests back to back, a refused dk load
  keeping the key); and the VGA frame
  from the pins compared pixel for pixel with `mk_screen.py`'s picture of the same counters.
- `make formal`: `formal/mk_udp` (found two real bugs: a request could ride on a grant that the
  core was taking back, and a `'T'` reply's length followed the live test-mode switch; both fixed).
  Network writes are proven to stay inside the input buffer (a 6th mutant: the W that ran on into
  OUT, found in review).

## Board

Not yet run on the board. `make -C mlkem demo BOARD=192.168.7.10` with the board on the PC's
Ethernet port (PC address 192.168.7.1/24): the board makes a key, OpenSSL encapsulates to it, the
board decapsulates, and both keys are printed. `host/mk_host.py acvp --board ...` runs all 240
vectors (SW15 on).

## Vivado

`cd mlkem && mkdir build && vivado -mode batch -nojournal -log build/vivado.log -source
scripts/build.tcl`. Vivado 2023.2 (05b5b16): 50 MHz met, WNS +1.179 ns (mk_text's field fetch
to its double-dabble register, 24 levels), engine +2.955 ns, WHS +0.016 ns; 17,722 LUT, 9,604 FF,
26.5 BRAM, 21 DSP; 0 critical warnings after implementation (synthesis reports the 8 ring
oscillators as timing loops, as intended; DRC shows them as LUTLP-2 "allowed"). Open-source estimate (`make est`, Yosys, before Vivado): about 22.5k LUT, 9.7k
FF, 32 DSP, 25 RAMB36 + 5 RAMB18; worst path ~14 ns estimated against the 20 ns clock.
