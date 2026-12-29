# 62. A WireGuard VPN endpoint in hardware

Run `wg-quick up` on a PC, ping 10.7.0.2, and the answer comes back from the Nexys A7 through an
encrypted tunnel: the board is a WireGuard peer. This guide builds that. The packets are
decrypted, checked and encrypted by RTL at Ethernet speed; the RISC-V core does the part of
WireGuard that happens once every two minutes, the handshake. It also covers how to know the
cryptography is right (published test vectors, then a real WireGuard implementation, not only
our own model) and, plainly, what a learning build like this does not protect against.

Files: `wg/` ([README](../../wg/README.md)), `fw/wg.c`. **Not tried on a board.** Vivado builds it
at 50 MHz (62.9); the other sizes and timing are open-source estimates (guide 31).
**Test keys only, and a weak random number source** (62.10).

```
 PC: wireguard-go, 10.7.0.1 ── UDP 51820 ── RMII ── netstack (guide: netstack/docs/learn)
   ── async FIFOs ── wg_engine: decrypt, replay check, inner checks, ping/UDP echo, encrypt
                     │ mailboxes                      ▲ keys, slots
   RISC-V fw/wg.c: Noise IK handshake, keypair slots, timers ── x25519_core
```

## 62.1 What WireGuard is

WireGuard (Donenfeld, NDSS 2017) is a VPN with almost no options. Each side has a long-term
Curve25519 key pair; each side knows the other's public key ahead of time, and which inner IP
addresses the other may use ("allowed IPs"). Four message types travel in UDP:

| type | size | what |
|---|---|---|
| 1 initiation | 148 B | starts a handshake: an ephemeral public key, the initiator's static key (encrypted), a timestamp (encrypted), two MACs |
| 2 response | 92 B | finishes it: the responder's ephemeral key, an empty encrypted field, two MACs |
| 3 cookie | 64 B | "I'm under load, prove your address" (this build never sends one) |
| 4 transport | 32+ B | receiver index (4 B), counter (8 B), the inner IP packet encrypted with ChaCha20-Poly1305 |

The handshake (62.6) gives both sides a pair of 32-byte keys, one per direction. Then every inner
packet becomes one type-4 message: pad it to a multiple of 16, encrypt it with the sending key
and the counter as the nonce, append a 16-byte tag. The receiver looks up the keypair by the
receiver index, checks the tag, checks the counter wasn't seen before (62.5), decrypts, and
checks the inner source address is one the peer is allowed to use. A key pair is used for at
most 2 minutes (then a new handshake), never past 3.

That split is what this design copies: **the data plane is per packet and simple; the handshake
is rare and complicated.** So the data plane goes in RTL and the handshake in software.

## 62.2 The split between RTL and the CPU

| | where | why |
|---|---|---|
| ChaCha20-Poly1305 of every data packet | RTL (`wg_aead`) | 1,440 bytes in 3,636 clocks (2.5 clocks a byte); C on the RV32IM core would take several times that per byte, and the CPU would do nothing else |
| replay window, index lookup, inner IP checks | RTL (`wg_engine`) | per packet; must happen before anything else sees the packet |
| ping and UDP echo inside the tunnel | RTL | a demo service that never touches the CPU |
| X25519 | RTL (`x25519_core`) | four per handshake; 127,738 clocks each here, millions in C on this core (not measured: exercise 2), and fixed-time by construction |
| BLAKE2s, HMAC, KDF, the handshake's short AEAD fields | software (`fw/wg_crypto.h`) | ~100 bytes per handshake; a BLAKE2s core would cost more LUTs than it saves time |
| handshake state, timers, which key is current | software (`fw/wg.c`) | many cases, rare events |

The engine and firmware meet through registers (wg/README.md has the map): four **keypair
slots** (send key, receive key, both indices, counters, a replay window each), a "current" slot
the engine sends with, a "next" slot (62.7), and two 2 KB mailboxes: one for handshake messages
and inner packets the RTL doesn't answer (UDP 4000, the firmware's status line), one for
messages the CPU wants sent.

## 62.3 ChaCha20 and Poly1305 in RTL

**ChaCha20** (RFC 8439) turns a 256-bit key, a 96-bit nonce and a block counter into 64 bytes
of keystream: 20 rounds of add-rotate-xor on a 4x4 matrix of 32-bit words, 4 quarter-rounds per
round. `chacha20_core` does the four quarter-rounds of a round side by side, half a quarter-round
each clock (each half is two add-xor-rotate steps, the longest path a 32-bit add): 40 clocks for
the rounds, one more for the final add. 64 bytes per 41 clocks is 1.56 bytes a clock, faster than
Poly1305 below, so it never limits.

**Poly1305** is a one-time MAC: the message, in 16-byte blocks with a 1 appended, is a polynomial
evaluated at a secret point r modulo the prime 2^130 - 5: h = (h + block) x r mod p, then
h + s. `poly1305_core` keeps h and r as five 26-bit limbs (the same representation as the
classic "donna" C code), so h x r is 25 limb products, each fitting a DSP-sized 28x29 multiply,
and reduction mod 2^130-5 is "multiply the overflow by 5 and add it back". One product a clock:
34 clocks per block. `wgref.Poly1305Limbs` is a Python model of exactly those limb steps; the
test compares h after every block, not just the final tag, so a carry bug can't hide.

`wg_aead` sequences them: one ChaCha20 block with counter 0 gives the Poly1305 key; then for each
64 bytes: a keystream block, xor, and four Poly1305 blocks over the ciphertext; then the lengths
block. Decrypt runs the same path and compares tags (all 16 bytes, no early exit).

## 62.4 X25519 in RTL

X25519 (RFC 7748) multiplies a point on Curve25519 by a 255-bit scalar, using only the
x-coordinate: 255 steps of the Montgomery ladder, each 5 multiplications, 4 squarings, a
multiply by a constant and some additions mod p = 2^255 - 19, then one inversion (p - 2 as an
exponent: 254 squarings, 11 multiplies).

`x25519_core` is a small **microcoded field processor**: a 16-entry 256-bit register file (LUT
RAM), an adder/subtractor mod p, and a multiplier that takes 16 bits of one operand per step
(two clocks a digit, folding the bits above 2^255 back in times 19, since 2^255 = 19 mod p).
The multiplier is a pipeline (62.9): pick the digit, multiply it by eleven 24-bit pieces of the
other operand (one DSP each), add the pieces, shift-and-add into the accumulator, fold; only the
last two form the loop, so it still takes two clocks a digit. A 49-word
microcode ROM holds the ladder step and the inversion chain. Two things make it **take the same
time for every input**, which matters because timing is how keys leak:

- The ladder step always runs, whatever the scalar bit. Instead of swapping two points
  depending on the bit (a "conditional swap"), the core renames which registers hold them: the
  microcode names logical registers and the bit picks the physical ones. Same clocks, same
  operations, either way.
- No early exits: the inversion is a fixed exponent chain; reduction is always done the same way.

Result: **127,738 clocks** (1.3 ms at 100 MHz) for every input, checked in the test over RFC
7748's vectors, 17 random and edge-case inputs (u >= p, top bit set, the low-order points that
give 0). Note the renaming still makes *which* register is read depend on the key bit; power or
EM probes could in principle see that (62.10).

## 62.5 The replay window

An attacker can record a valid packet and send it again. The tag still checks, so the receiver
must remember which counters it has seen. WireGuard keeps the highest counter accepted (top) and
a bitmap of the WIN counters below it (RFC 6479). A counter is fresh if it is above top, or
inside the window and its bit is clear. Two rules make it safe:

1. Check before spending time (a cheap reject of old counters), but **update the window only
   after the tag checked**: otherwise a forged packet with a huge counter would slide the window
   and make every real packet look old.
2. Refuse counters at or past 2^64 - 2^13 - 1 (REJECT_AFTER_MESSAGES): a nonce must never repeat.

`wg_replay.sv` is combinational; `wg_engine` keeps one window per slot (WIN = 64: Linux uses
8,128 to survive reordering across many CPUs; one sender on a LAN reorders little).

This is a good candidate for a **proof** rather than tests: "never accepts a counter twice" is a
statement about all sequences of counters. `wg/formal/replay.sby` watches one free counter X for
a run of any length (k-induction) and proves: X is never accepted twice; X is accepted if fresh;
nothing past the limit is accepted. The induction needs one invariant spelled out: when X is in
the window, its bit equals "X was accepted". Six mutants of `wg_replay.sv` (window that wraps,
bits ignored, slide forgets, wrong bit marked, no limit, "equal counts as above") each fail it.

## 62.6 The handshake in firmware

The handshake is the Noise protocol framework's IKpsk2 pattern. Both sides keep a chaining key C
and a transcript hash H, updated with every public value sent and every Diffie-Hellman result
(KDF = HMAC-BLAKE2s). The initiator:

```
C = HASH(construction); H = HASH(HASH(C || identifier) || S_resp_pub)
e = new ephemeral key pair; send e.pub; C = KDF(C, e.pub); H = HASH(H || e.pub)
C, k = KDF(C, DH(e, S_resp))        send AEAD(k, 0, S_init_pub, H)     (who I am, encrypted)
C, k = KDF(C, DH(S_init, S_resp))   send AEAD(k, 0, TAI64N timestamp, H)
mac1 = MAC(HASH("mac1----" || S_resp_pub), message)
```

The responder repeats the same steps to check it (it learns S_init from the decrypted field,
checks it's the one peer it knows, and checks the timestamp is newer than any before: that stops
a recorded initiation being replayed). It answers with its own ephemeral key and two more DHs
(e-e, e-S_init), mixes in the (here all-zero) preshared key, and an empty AEAD field that proves
it got this far. Both derive (T_send, T_recv) = KDF(C, empty).

`fw/wg.c` is a direct transcription, with the four DHs on the X25519 core and everything else
in C. Checked how? `wg/dv/test_fw_crypto.py` compiles `fw/wg_crypto.h` for the PC and compares
it with the model on vectors and random inputs; then the whole chip talks to wireguard-go
(62.8), which is the real test. Costs at 100 MHz: answering an initiation 1.39 M clocks
(13.9 ms; 0.51 M of it the four X25519 runs, the rest BLAKE2s in software), making an
initiation 0.64 M, taking a response 0.75 M.

A detail that matters: if a DH result is all zeros, the other side sent a low-order point (one
of the few points that times any clamped scalar gives 0). Then the DH contributes nothing, and
Linux and wireguard-go refuse the handshake; so does `wg.c`.

## 62.7 Keypairs, confirmation and timers

A new keypair isn't used for sending at once on the responder. The initiator might not have got
the response; if the responder switched immediately, its packets would arrive under a key the
initiator doesn't have. So the responder parks the new keypair as **next**, keeps sending with
the old one, and switches when the first packet under the new one arrives (key confirmation).
That switch happens in RTL (`NEXT` becomes `SEND` on that packet), so no packet waits for the
CPU; the firmware just gets a CONFIRM event and tidies the slots: current, previous (packets
still in flight under it), next, one spare.

The timers (the paper's section 6) are polled by `wg.c`'s main loop off the cycle counter:

| timer | value | what |
|---|---|---|
| REKEY_AFTER_TIME | 120 s | an initiator sending on a keypair this old starts a new handshake |
| REJECT_AFTER_TIME | 180 s | a keypair this old is never used again, either way |
| REKEY_TIMEOUT | 5 s (+ jitter) | resend an unanswered initiation |
| REKEY_ATTEMPT_TIME | 90 s | then give up |
| KEEPALIVE_TIMEOUT | 10 s | data came in, nothing went out: send an empty data message |

The chip test found one real bug here: the rekey path sent an initiation, which stamped itself
with the clock *after* the timer function had read it, so "now minus sent" went negative,
wrapped to a huge unsigned number, and the next line gave up on the handshake it had just
started. The board kept rekeying and giving up until its keypair expired. Reading the clock
again after sending fixed it; only a run long enough to reach a rekey shows it.

Two rules keep the CPU and the engine from tripping over each other when a slot is reused
(found in review). Writing any key word of a slot turns it off and resets its send counter and
replay window, so a new key can never go out with an old keypair's counter (a repeated nonce).
And if the CPU rewrites the slot of the packet the engine is working on (its CTRL or a key),
that packet is dropped (counted as nokey): otherwise a packet still being decrypted under a
keypair the firmware just replaced would, once its tag checked, write the old keypair's replay
window and confirmation into the new one. `test_slot_rewritten` replaces a slot mid-decrypt
and mid-encrypt.

Simplifications against the paper: REKEY_AFTER_MESSAGES (2^60) only triggers a rekey on the
initiator's keypairs (unreachable in practice; the hardware refuses to send past
REJECT_AFTER_MESSAGES on either side); there is no "data sent, nothing back for 15 s: new
handshake" timer; and a received keepalive also starts the passive keepalive timer (the paper
counts only data), so the board may answer a keepalive with one keepalive.

For simulation, `fw/hex/wg_sim.hex` divides every timer by 100 (`WG_TDIV`): the model runs at
~0.8 M clocks per second, about 100x slower than a board, so its clock and wireguard-go's real
clock roughly agree and their timers interact as they would on real hardware.

## 62.8 Testing against a real WireGuard

Matching our own model only proves the RTL and the model agree. Both could share a
misunderstanding of the spec. So the checks are layered:

1. **The model against published vectors**: RFC 8439 (ChaCha20, Poly1305, AEAD), RFC 7748
   (X25519, incl. 1,000 iterations), the BoringSSL/OpenSSL AEAD vector files, the BLAKE2s
   reference vectors, and the `cryptography` and PyNaCl libraries (106 checks).
2. **The model against wireguard-go** (unmodified, built from its repository) on loopback: a
   Linux ping through a model peer, and the model starting a handshake. This pins down the
   protocol details no vector covers (byte orders, the mac1 key, the padding, timestamps).
3. **Each RTL block against the model** (cocotb): AEAD over the 63 published vectors; the
   engine over random sequences of good and hostile packets.
4. **The whole chip against wireguard-go**: Verilator runs the SoC with `fw/wg_sim.hex`; its
   RMII pins go to a Linux TAP device (`sim/tb_soc.cpp +tap=`); wireguard-go on the PC side.
   `wg/dv/wg_soc_test.py` (26 steps, all pass):
   - ping (incl. the first one, which waits for the handshake), 1420-byte pings, UDP echo of
     0..1372 bytes, the firmware's status line;
   - captured wireguard-go packets sent again (8 refused by the replay window), changed (6:
     bit flips, a new counter, a cut tag, refused by the tag), cut short or malformed (8, refused
     before any decryption), none of them moving the endpoint; a replayed initiation, a wrong
     mac1, a changed encrypted field, a low-order ephemeral key;
   - wireguard-go's own rekey after 120 s, every ping answered (114-115 per run) across it;
   - a fresh chip that has a datagram to send starts the handshake itself, sends every 2 s, and
     rekeys itself after 120 (board) seconds.

## 62.9 Size and timing (estimates)

`study/timing/wg/run_wg.sh` puts `wg_unit` (netstack, the clock crossing, the engine, X25519)
through open-source synthesis for the XC7A100T (guide 31: Yosys LUT counts run ~20% high,
depth.py's estimate is calibrated to Vivado post-synthesis within a few percent on the core).

| block | LUT | LUTRAM | FF | DSP | BRAM |
|---|---|---|---|---|---|
| wg_unit | 13,606 | 240 | 14,221 | 29 | 4 |
| wg_engine (data plane) | 8,657 | 44 | 6,968 | 17 | 2 |
| of which AEAD (ChaCha20 1,634, Poly1305 1,815) | 4,307 | 0 | 3,699 | 17 | 0 |
| of which replay check | 658 | 0 | 0 | 0 | 0 |
| x25519_core | 2,205 | 172 | 3,802 | 12 | 0 |
| net_stack | 2,353 | 0 | 2,700 | 0 | 2 |

About a fifth of the XC7A100T's 63,400 LUTs, on top of the SoC.

Timing was the interesting part. The first version's worst path was **28.7 ns** (35 MHz) inside
X25519: a 256 x 16-bit product (a cascade of DSPs) feeding a 273-bit addition in one clock.
Three changes, all checked by the same tests, brought the system-clock paths to about
**11.5 ns** (est):

| path | before | after | change |
|---|---|---|---|
| X25519 multiply | 28.7 | 11.5 | the pipeline in 62.4 (+3 clocks a multiply; 117,248 -> 127,738 clocks an X25519) |
| X25519 final reduction | 11.9 | gone | n mod p without a second 256-bit add: n >= p only when the top 250 bits are all ones, and then n - p is below 38 |
| Poly1305 operands | 14.1 | < 9.4 | the limb muxes driven by counters instead of k / 5 and k % 5, and registered before the DSP (same 34 clocks a block) |
| replay check | 11.8 | < 10.6 | the slot's window registered before the check, the answer registered after (byte 17 instead of 16) |

What is left over 10 ns is single 256-bit carry chains in X25519 (an addition mod p, and the
multiplier's fold), estimated at 11.4-11.5 ns. Splitting each into two 128-bit halves would
close it at the cost of two more clocks a digit. The netstack side runs on the 50 MHz RMII clock
(worst ~12.2 ns of 20). With the core's ~10 ns paths (guide 34) the whole WG build looked like
a 90 MHz design until those adds are split, and Vivado agrees: the multiplier's fold, from its
x19 DSP through 64 CARRY4, is 12.8 ns, so 100 MHz misses by 3.4 ns.
Vivado 2023.2 (board/nexys_a7_wg_top.sv, whole chip): 100 MHz misses by 3.4 ns (the
multiplier's fold, 64 CARRY4); 50 MHz closes, WNS +2.904 / WHS +0.026, 29.0k LUT, 22.0k FF,
60.5 BRAM, 65 DSP. Build: `vivado -mode batch -source scripts/build.tcl -tclargs -top
nexys_a7_wg_top -prog wg -clk_mhz 50`; at 50 MHz the script loads `fw/hex/wg50.hex`, the
firmware built for that clock (its timers and handshake timestamps count CPU clocks). `make
wg-soc-test-50` runs the chip test on that build: system clock = Ethernet clock, firmware for 50 MHz.
At 50 MHz every clock count in this guide takes twice as long: a responder handshake is 27.8 ms,
and the engine, which decrypts and then encrypts each echoed packet (7,272 clocks per 1,440
bytes, before the copies in and out), echoes less than ~79 Mbit/s of payload, below the line rate.

## 62.10 What this does not protect against

Saying it plainly matters more than any feature, because a VPN that looks like one but isn't
does harm:

- **The keys are public.** `wg/keys/TEST-ONLY-*` are made from SHA-256 of a public sentence and
  compiled into the firmware. Anyone with this repository can decrypt the traffic and pretend to
  be either side.
- **The random numbers are guessable.** WireGuard's forward secrecy comes from fresh ephemeral
  keys. Here they come from a ChaCha20 generator seeded by a build-time constant and the cycle
  counter, mixed with packet arrival times. Those are close to predictable for someone watching
  the network, so the ephemeral keys, and from them the session keys, can be guessed. A real
  design needs a physical entropy source (e.g. ring-oscillator jitter) with health tests (NIST
  SP 800-90B) feeding a DRBG, and a way to check it at boot. This build has none of that.
- **Side channels** beyond timing: the X25519 core's fixed time doesn't make its power draw
  independent of the key (register renaming follows the key bits); the software parts are only
  as constant-time as the compiler leaves them; nothing was measured.
- **Reset.** No real-time clock: after a reset the board's timestamps start again from the build
  time, so a peer that saw later ones ignores the board's initiations until the peer restarts,
  and the board forgets the newest timestamp it accepted (a recorded initiation gets an answer,
  though it can't be finished without the peer's key).
- **Denial of service.** No cookies or rate limits: each valid-looking initiation costs 13.9 ms
  of CPU at 100 MHz (27.8 ms on the 50 MHz board build).
- **The FPGA.** No bitstream encryption or authentication (guide 49's secure boot checks the
  firmware, not the bitstream); JTAG reaches everything.
- **Not implemented**: more than one peer, IPv6, inner fragments, persistent keepalive, the
  "no reply for 15 s" handshake timer (62.7). Inner packets with IP options pass the
  allowed-IPs check and then go to the firmware, which ignores them.
- **Not tried on hardware**: the real PHY is unconfirmed, and Vivado closes timing at 50 MHz only.

## Exercises

1. Raise the replay window to 1,024 counters. What does it cost in flops per slot, and does the
   proof still finish?
2. Measure how long the C X25519 from a library like TweetNaCl takes on the RV32IM core, and
   compare it with the 127,738 clocks here.
3. Sketch a ring-oscillator entropy source for the Artix-7 and the health tests SP 800-90B asks
   for. How would you test it in simulation, where there is no jitter?
