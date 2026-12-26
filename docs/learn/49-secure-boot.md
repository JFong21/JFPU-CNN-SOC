# 49. Only signed programs: secure boot with a hash engine

Until now the SoC runs whatever it is given. The boot loader of guide 37 checks that a DDR2
image has the right header and a matching checksum, and then jumps to it. A checksum catches a
transfer that went wrong. It does nothing against someone who changes the program on purpose,
because they can fix the checksum too.

**Secure boot** means the first code the CPU runs (the boot ROM) refuses any program that the
owner of a private key did not sign. This guide adds an optional build that does that
(`SECURE = 1`, off by default):

- a **SHA-256 engine** in RTL with a mode that runs the inner loop of the signature check in
  hardware,
- a **boot ROM** (`fw/sboot.c`) that checks a **hash-based signature** (LMS/HSS, RFC 8554) on the
  program before it starts it, and refuses altered images, images signed with another key,
  cut-off images and older versions,
- a **boot lock**: once the ROM has decided, it writes what it decided into registers that
  nothing can change until the next reset, and the JTAG debugger stays shut out unless the
  signed image says it may come in,
- a PC tool (`sboot/host/sbsign.py`) that makes keys and signs images.

It ends with what this protects against and, just as important, what it doesn't.

Files: `sboot/rtl/sha256_core.sv` (the hash rounds) and `sboot/rtl/sbu.sv` (the secure boot unit:
engine, chain mode, key hash, lock), `fw/sboot.c` (boot ROM), `fw/hss_verify.h` (the signature
check in C), `fw/sb_hash.h` (SHA-256 on the engine, or in software with `SB_SW`),
`fw/link_sboot.ld`, `sboot/host/hsslms.py` (LMS/HSS in Python), `sboot/host/sbsign.py` (signing
tool), `sboot/host/sb_load.py` (UART loader), `sboot/keys/TEST-ONLY-*.json` (test keys: public, never
use them for anything real), `formal/sbu/` (proofs), `scripts/sboot_sim.py` (the whole-SoC test).
`make sb-test`, `make -C sboot test`, `make -C formal sbu`.

## 49.1 Hashes and signatures in one page

A **hash function** like SHA-256 turns any message into 32 bytes, its *digest*. Three things make
it useful: the same message always gives the same digest; nobody knows how to find a message
with a given digest; and nobody knows how to find two messages with the same digest. So a
digest stands in for the message: if two digests match, the messages match.

A **digital signature** has two keys. The *private key* makes signatures and is kept secret.
The *public key* checks them and can be given to anyone. A signature on a message is valid
only for that exact message and that key pair. Change one bit of the program and the check
fails. Sign it with any other private key and the check fails.

For secure boot, the device only needs the public key, and it doesn't even need to keep that
secret. What it must keep safe is *which* public key it trusts. This SoC keeps only the
SHA-256 of the trusted public key (32 bytes, `KEYHASH`), and each signed image carries the full
public key. The ROM hashes the key that came with the image and compares it with `KEYHASH`
before it believes anything the key says.

## 49.2 Why LMS: a signature made only of hashes

The usual signature algorithms (RSA, ECDSA, Ed25519) need big-number arithmetic: thousands of
lines of careful C in the ROM, or a big multiplier in hardware. They also fall to a large
quantum computer.

**LMS** (Leighton-Micali Signatures, RFC 8554, approved by NIST in SP 800-208) is built from
nothing but SHA-256. Checking a signature is a loop of SHA-256 calls. That suits a small ROM and
a hash engine, and no known quantum attack does much better against it than against SHA-256
itself. NIST recommends exactly this use, firmware signing.

How it works, from the bottom up:

**A one-time signature (LM-OTS).** Pick 34 random 32-byte secrets x[0..33]. Hash each one 255
times; the ends of these *chains* make the public key. To sign a message, hash it and split the
digest into 32 bytes plus a 2-byte checksum (34 numbers a[i] from 0 to 255). The signature gives,
for each i, the value a[i] steps along chain i. The checker hashes each one the remaining
255 - a[i] times, and must arrive at the chain's end. You can only move *forward* along a chain
(hashes don't run backwards), so a forger can only make values *bigger*, and the checksum goes
down when the message values go up, so they can't win both ways. This is a **Winternitz**
signature; `W8` means 8 bits per chain (255 steps). Checking one costs up to 34 x 255 = 8,670
hashes, on average about half.

The catch: each one-time key may sign **once**. Two signatures with the same one-time key give
away enough chain values to forge a third message.

**Many one-time keys under one public key (LMS).** Make 2^10 = 1024 one-time keys, hash each
public key into a leaf, and build a **Merkle tree**: each node is the hash of its two children,
and the root is the LMS public key. A signature is the one-time signature, its leaf number q, and
the 10 sibling hashes on the path to the root. The checker recomputes the root from the bottom.

**Trees of trees (HSS).** One tree of a million leaves takes a long time to build. HSS signs a
lower tree's public key with a leaf of an upper tree. Our test key has two levels of 1024 leaves:
**1,048,576 signatures**, and the signer only builds the two trees it needs.

The signature for one image is 2,964 bytes. Checking it: 2 one-time signatures (up to 17,340
chain hashes), 20 tree hashes, and hashing the image itself.

**LMS is stateful.** The signer must never use a leaf twice. `sbsign.py` keeps `next_index` in
the key file and writes the new value to disk *before* it prints a signature, so a crash can
waste a leaf but never reuse one. Copying a key file and signing from both copies breaks the key.
This is the main operational cost of LMS, and why NIST says to keep such keys in hardware.

### Checked against official vectors

Nothing here is trusted because it looks right. `sboot/host/hsslms.py` reproduces the two test
cases in RFC 8554 Appendix F byte for byte (test case 2 is generated from its private key and
must give the same public key and signature), and passes NIST's ACVP LMS key generation, signing
and verification vectors. The SHA-256 engine matches the FIPS 180-4 examples and NIST's ACVP
SHA2-256 vectors. The ROM's C verifier is compiled for the PC (`sboot/dv/hss_host.c`, with
address and undefined-behaviour sanitizers) and gives the same verdict as the Python one on the
RFC vectors and on more than 800 altered signatures, at every buffer alignment.

## 49.3 The secure boot unit

`sboot/rtl/sbu.sv` sits in bus slot 10 (0x1A00_0000) of the SECURE build.

```
 bus --> M (16 words) --copy--> sha256_core --> H (digest)
          ^                      ^   |
          |    chain mode: I q i j tmp + padding, built in hardware
          |                      |   v
 KEYHASH (parameter, read-only)  MIN_SVN, DBG_OK (parameters)
 BOOT  = VERIFIED | DBG_EN | LOCKED     --> dbg_en --> JTAG gate
 SVN, MEASURE                    (frozen once LOCKED, until reset)
```

**The engine** (`sha256_core.sv`) does one SHA-256 round per clock: 64 rounds plus one clock to
add the result, **65 clocks per 64-byte block**. The textbook round needs `h + K[t] + W[t]`
before the rest of the round; the core computes that sum one round early (`hkw`), so it isn't
on the critical path. When a block starts, the core copies M, so the CPU can write the next
block while this one runs; one request can wait (STATUS.MBUSY tells the CPU when M is free).

**Chain mode** is what makes the signature check fast. A Winternitz step hashes a 55-byte
message `I || q || i || j || tmp` (RFC 8554, Algorithm 4b): one block once padded. In software
that is: write 14 words, start, wait, read 8 words, build the next message, again, 255 times.
In chain mode the CPU writes the first message and a count N once. The unit builds each next
message itself (j + 1, the last digest as tmp, the padding and the length) and runs N blocks
back to back. The CPU reads the end of the chain.

**KEYHASH, MIN_SVN and DBG_OK are parameters**: fixed when the bitstream is built. On a real chip they
would be one-time-programmable fuses; this design doesn't touch the FPGA's eFuses on purpose (see
49.7).

**The lock.** BOOT, SVN and MEASURE can be written only while BOOT.LOCKED is 0. The ROM writes
VERIFIED, DBG_EN (if the image allows debug) and LOCKED in a single store. From then on, every
write to them is ignored until reset. `dbg_en = locked && verified && debug && DBG_OK`, so the
debugger can only be let in by a ROM that has finished and found a good image, and only on a board
built to allow it. MEASURE holds a fingerprint
of what was started (the message digest the signature covered), which a program can later report
(a building block for *attestation*, not done here).

### The JTAG gate

In the SECURE build the JTAG pins reach the core's debug module only while `dbg_en` is 1
(`soc_top.sv`, `dbg_open`), and the debug module is held in reset otherwise. During the ROM,
after a refused image, and after a signed image without the debug flag, a debugger reads IDCODE 0
and can't halt the CPU. When the debugger asks for a system reset (ndmreset), the lock goes back
to 0 with everything else, the gate closes, and the ROM checks the image again before it can open.

**Debug images run on every board.** A signature says who wrote an image, not which board it is
for: a debug-signed image is a file like any other, and it boots on every board whose KEYHASH
trusts the key. If the debug flag alone opened JTAG, one leaked debug image would open every
board. So the board decides too: `SB_DBG_OK` (soc_top, the secure boot unit's DBG_OK, read back in
CONFIG at 0x124) is 1 only on development boards. With the default 0 a debug-signed image still
boots, but DBG_EN never sets and the gate stays shut (the ROM says "debug flag ignored"). Real
chips do the same with a debug-disable fuse or a per-device debug certificate.

## 49.4 The boot ROM

`fw/sboot.c` starts like the DDR2 boot loader of guide 37, and checks, in this order:

| # | check | refused with |
|---|---|---|
| 1 | image header (magic, length, checksum) | `E1` no image or a bad header |
| 2 | signature block after the image: magic "JFSB", sizes add up (and match the UART length exactly) | `E2` no signature block, or the wrong length |
| 3 | SHA-256(public key in the block) == KEYHASH | `E3` signed with another key |
| 4 | HSS signature over image + block header verifies | `E4` the signature does not match |
| 5 | block's security version >= MIN_SVN | `E5` rollback |

The signed message includes the block header (flags, version, length), so the debug flag and the
version can't be changed after signing. If any check fails, the ROM prints why, shows it on the
LEDs and waits for a signed image on the UART (`'L'` + length + file; it answers `K` or `E` and
the reason digit). If all pass: write MEASURE and SVN, write BOOT with LOCKED, `fence.i`, jump.

**The ROM trusts nothing in writable memory.** The ROM's code is in the instruction memory, which
a program cannot write (only the debugger can, and it is shut out). Its data memory is block RAM,
and block RAM keeps its contents across a reset: a signed program could leave something there
for the next boot. So the ROM has no constant tables at all: `link_sboot.ld` fails the link if
`.rodata` or `.data` is not empty (the only exception is the text it prints, which changes
nothing). Switch tables are turned off in the compiler, and the software SHA-256's round
constants are written into memory by code at every boot.

## 49.5 Does it work: the whole-SoC test

`make sb-test` builds the SECURE SoC twice (engine ROM and software ROM) and runs
`scripts/sboot_sim.py`. All 35 checks pass:

- **Good images boot**: a small hello program, a program that runs the RFC 8554 test vectors on
  the engine, CoreMark and the MNIST demo (93 KB), each signed with the test key. MEASURE holds the
  signature's message digest. The hello program tries to clear the lock and finds it holds.
- **Bad images are refused, for the right reason**: one code byte changed; debug flag set after
  signing; version raised after signing; signed with another key; another key's signature with
  the trusted key's name on it; signature cut in half; no signature block; an older version than
  MIN_SVN; nothing in DDR2.
- **UART**: a cut-off file gets `E2`, an altered file `E4`, the good file `K` and it runs.
- **JTAG**: IDCODE reads 0 while the ROM runs and after a non-debug image, and a halt does
  nothing. After a debug-signed image the debugger halts the CPU; its system reset closes the
  gate until the image has passed again.

### Boot time

Cycles from the ROM's start to the jump (`sboot/results/boot_times.csv`), at 100 MHz:

| image | size | engine | software SHA-256 | speed-up |
|---|---|---|---|---|
| sbhello | 880 B | 843,428 (8.4 ms) | 47,831,562 (478 ms) | 57x |
| sbtest | 11.9 KB | 903,839 (9.0 ms) | 47,509,414 (475 ms) | 53x |
| ddrcoremark | 14.4 KB | 888,661 (8.9 ms) | 45,347,597 (453 ms) | 51x |
| ddrmnist | 93.5 KB | 1,462,097 (14.6 ms) | 52,699,467 (527 ms) | 36x |

Two things to read from it. The signature costs about the same whatever the image (the chains
start at values the message digest picks, so it varies by a few percent). And the image itself
costs about 420 clocks per 64-byte block on the engine: the engine needs 65, the rest is the CPU
loading 16 words from DDR2 and writing them into M. A DMA path from DDR2 into the engine would
make big images almost free; it isn't done.

## 49.6 What the proofs say

`formal/sbu/sbu.sby` (k-induction, so for runs of any length):

- **lock**: once LOCKED, BOOT/SVN/MEASURE never change until reset; `dbg_en` only with VERIFIED
  and LOCKED; KEYHASH and MIN_SVN read back as their parameters; every access is acked.
- **lock_prod**: the same on a production board (DBG_OK = 0), plus: DBG_EN never sets and `dbg_en`
  is never 1, whatever the CPU writes.
- **engine**: every round equals the FIPS 180-4 formula on the previous registers, the message
  schedule shifts and extends correctly, a block loads exactly what was in M, the final add is
  right, M doesn't change while the engine still needs it, and a chain runs exactly N steps, each
  with the message layout and padding of RFC 8554.

The proofs say the hardware does SHA-256 *rounds* correctly; they don't say anything about
SHA-256 being secure, and they don't cover the ROM's C code (the differential test does). Seven
deliberate bugs (a lock that reopens, debug without verify, debug on a production board, one wrong
K constant, a wrong schedule word, wrong padding length, M writable while busy) are each caught
(`python3 formal/mutate.py 3 sb_lock_reopens ...`).

One lesson from getting there: Yosys turns a `case` table like K into a ROM, and a k-induction
step doesn't assume a memory's initial contents, so the first attempt "failed" with a K table full
of random numbers. `memory_map -rom-only` turns the tables back into logic, where they are
constants in every step.

## 49.7 What this protects against, and what it doesn't

Be precise about this; secure boot is easy to oversell.

**It protects against:**

- a changed program in DDR2, over the UART, or on any medium that feeds the ROM: any change is
  refused;
- a program signed by anyone without the private key;
- a cut-off or padded transfer;
- going back to an older signed program below MIN_SVN;
- a debugger stopping or reading the CPU while the ROM checks, or at any time while a program
  without the debug flag runs, or at any time at all on a board built with SB_DBG_OK = 0;
- a signed program changing what the ROM recorded (lock, version, measurement).

**It does not protect against:**

- **Loading a different bitstream.** This is the big one. The FPGA's configuration is the real
  root of trust: anyone with the JTAG cable or the flash can load a bitstream with their own
  KEYHASH or no checks at all. 7-series FPGAs can encrypt and authenticate bitstreams with an
  AES key in eFuses or battery-backed RAM, and can lock JTAG. This project **does not** use any of
  that, on purpose: burning eFuses can't be undone, and a learning board should stay reusable.
  So on this board, secure boot shows the mechanism; it doesn't make the board secure.
- **Rollback for real.** MIN_SVN is a bitstream parameter. A real device keeps a counter in
  one-time-programmable fuses and raises it with each security fix; here, an attacker who can load
  an old bitstream gets the old MIN_SVN too.
- **On a development board, a debug-signed image is a skeleton key until power off.** On a board
  built with SB_DBG_OK = 1, the debugger can write the instruction memory, which holds the ROM,
  and block RAM keeps it across a reset button or an ndmreset. A changed ROM could then accept
  anything. Any debug-signed image will do, and anyone who has the file can boot it: signatures
  aren't tied to a board. So build production boards with SB_DBG_OK = 0 (the default), and reload
  the bitstream after debugging a development board.
- **Bugs in signed programs.** The ROM checks *who* wrote the program, not that it is safe. A
  signed program with a buffer overflow on the UART can be taken over after boot.
- **Data the program reads from outside its image.** The signature covers the image and nothing
  else in DDR2 or on other media: model weights, a file system, anything received. A signed
  program must treat all of that as untrusted input.
- **DDR2 after the check.** No other on-chip block writes DDR2 while the ROM runs: the engines
  that can (graphics, the matrix engine, the weight cache) reset with the CPU, and writes queued
  before a reset reach DDR2 ahead of the ROM's own reads, which use the same in-order queue.
  The program runs from DDR2 through the caches. Someone with a probe
  on the DDR2 bus could change it after it was checked (time-of-check to time-of-use). Real chips
  copy into on-chip memory or encrypt external memory.
- **Side channels and faults**: power analysis, glitching the clock or supply to skip the check.
  Verification uses only public data, so power analysis learns little, but a well-timed glitch on
  one branch could skip it; nothing here defends against that.
- **A stolen or reused private key.** The test key in the repository is public and marked
  TEST-ONLY: anyone can sign with it. A real key would be generated offline, never committed,
  ideally in a hardware security module because of LMS's state, and its `next_index` must never
  go backwards: restoring an old backup of the key file, or signing from two copies, reuses
  one-time keys and lets anyone who sees both signatures forge. `sbsign.py` refuses a chosen
  `--index` or `--seed` for anything but a key marked as a test key (`make sb-test` reuses test
  one-time keys freely, which is harmless only because that key is public anyway).

## 49.8 Size and clock

The secure boot unit alone through the open-source flow of guide 31
(`study/timing/sboot/run_sboot.sh`, results in `study/timing/results/sboot_*.txt`):

| | Yosys | note |
|---|---|---|
| LUTs | ~3,070 | Yosys counts about 20% high: ~2.5k expected in Vivado |
| flip-flops | ~1,930 | M, its copy, the schedule, H, MEASURE |
| CARRY4 | 119 | the round's adders |
| worst path | 9.8 ns est | the SHA round (`hkw + Σ1 + Ch`, then `+ Σ0 + Maj`), against 10 ns at 100 MHz |

So it fits at 100 MHz on paper, with little margin; Vivado has not been run. If it doesn't close,
the round can be split over two clocks (130 clocks a block: the signature check would take about
twice as long, still ~30x faster than software). The ROM is 5.6 KB with the engine, 10.2 KB with
software SHA-256.

## 49.9 What is not done

- Vivado and the board: no SECURE board top yet, and Vivado timing is unchecked (testplan SB-08).
- Bitstream encryption/authentication and eFuses, on purpose (49.7).
- DMA from DDR2 into the engine, which would make image hashing almost free.
- Attestation: MEASURE is recorded but nothing signs it for a remote party.
- Signing in a hardware security module, and recovery if the key leaks (a second trusted key).

## Try it

```
make -C sboot test             # vectors, engine, chain mode, lock, C verifier vs Python (~30 s)
make -C formal sbu             # the proofs (~15 s)
make sb-test                   # whole SoC: boots, refusals, UART, JTAG, boot times (~10 min)

# sign a program with the TEST key (anyone can; that's the point of a test key).
# Use a copy: signing advances the key file's next_index.
cp sboot/keys/TEST-ONLY-key.json /tmp/k.json
python3 sboot/host/sbsign.py sign /tmp/k.json fw/build/sbhello.img /tmp/hello.signed --svn 1
python3 sboot/host/sbsign.py verify /tmp/hello.signed --keyhash $(python3 sboot/host/sbsign.py pubhash /tmp/k.json) --min-svn 1
```

A key of your own: `python3 sboot/host/sbsign.py keygen mykey.json` (it takes a while: it builds
the top tree), and keep `mykey.json` out of git. `sboot_sim.py` signs with the test keys; to
boot your own key in simulation, build with `make sb-sim SB_KEY=mykey.json` and load the
signed file over the UART with `sboot/host/sb_load.py`.
