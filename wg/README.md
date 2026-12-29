# wg/ — a WireGuard endpoint in hardware (the WG build)

A [WireGuard](https://www.wireguard.com/papers/wireguard.pdf) endpoint for the Nexys A7: a
standard WireGuard peer (Linux, wireguard-go, a phone) can ping the board and swap UDP with it
through an encrypted tunnel. Every transport packet is decrypted, checked and encrypted by RTL;
the RISC-V core only runs the handshake and the timers. Guide:
[docs/learn/62-wireguard-vpn.md](../docs/learn/62-wireguard-vpn.md).

**A learning build, with public test keys and a weak random number source. Do not use it to
protect anything.** What it does not protect against is listed at the end of this page.

**Not tried on a board.** Vivado builds it at 50 MHz, not 100 (below); the other sizes and
timing are open-source estimates (guide 31).

```
              Nexys A7 (soc WG=1)                                          PC
 RMII ─ netstack (eth_clk, UDP/IP, ARP) ─ async FIFOs ─ wg_engine (sys clk) ─┐
                                                        │ ChaCha20-Poly1305  │
                                                        │ replay windows x4  │   wireguard-go
                                                        │ inner ping/UDP echo│   10.7.0.1
                                                        └─ mailboxes ─ bus ──┤
                                         x25519_core ─────────────── bus ──┤
                                         RISC-V: fw/wg.c (Noise IK handshake, timers)
 tunnel address 10.7.0.2, outer 192.168.7.2 UDP 51820, peer 10.7.0.1/32
```

## What is where

| | |
|---|---|
| `model/wgref.py` | the reference: ChaCha20, Poly1305 (also a 26-bit limb model that mirrors the RTL), AEAD, X25519, BLAKE2s, HMAC/KDF, the Noise_IKpsk2 handshake, transport messages, the replay window |
| `model/test_vectors.py` | the model against RFC 8439, RFC 7748 (incl. 1,000 iterations), BoringSSL/OpenSSL AEAD vectors, the BLAKE2s reference vectors, and `cryptography`/PyNaCl (106 checks) |
| `model/vectors/` | the published test vector files, copied from `cryptography_vectors` (sources in its README) |
| `model/wgpeer.py`, `test_peer_wggo.py` | a WireGuard peer made from the model, talking to an unmodified wireguard-go both ways |
| `rtl/chacha20_core.sv` | 4 quarter-rounds in parallel, half a round a clock: a 64-byte block in 41 clocks |
| `rtl/poly1305_core.sv` | 26-bit limbs, one 28x29 product a clock: 34 clocks per 16-byte block |
| `rtl/wg_aead.sv` | ChaCha20-Poly1305 (RFC 8439) over a word buffer: 1,440 bytes sealed in 3,636 clocks |
| `rtl/x25519_core.sv` | microcoded field processor (radix 2^16 multiplier), Montgomery ladder: 127,738 clocks whatever the inputs |
| `rtl/wg_replay.sv` | the replay window (64 counters per keypair), proven in `formal/replay.sby` |
| `rtl/wg_engine.sv` | the data plane: message types, receiver index lookup, decrypt, replay, inner packet checks, ping/UDP echo replies, encrypt, keepalives, mailboxes to and from the CPU, counters |
| `rtl/wg_unit.sv` | slot 8 of the SoC: netstack on the RMII pins, clock crossing, engine, X25519 |
| `../fw/wg.c` | the firmware: handshake (responder and initiator), keypair slots, timers, status line |
| `../fw/wg_crypto.h` | BLAKE2s, HMAC/KDF and ChaCha20-Poly1305 in C for the handshake's short fields |
| `keys/` | **TEST-ONLY** keys, made from a public string (see below) |
| `dv/` | cocotb tests of each block against the model; `wg_soc_test.py`, the whole chip against wireguard-go |
| `formal/` | k-induction proof of the replay window + 6 mutants |

## Running it

```
make wg-test            model vs RFC vectors, firmware crypto vs model, RTL blocks vs model (~10 min);
                        as root also the model vs wireguard-go
make -C wg/dv replay    the replay window proof and mutants (needs sby: formal/setup.sh)
sudo make wg-soc-test   the whole chip in Verilator on a TAP device vs wireguard-go (~12 min)
```

`wg-soc-test` needs root, `wireguard-go` (built unmodified from
github.com/WireGuard/wireguard-go), `wireguard-tools`, `iproute2` and `iputils-ping`. It uses
`fw/hex/wg_sim.hex`, the firmware with its timers 100x fast (`WG_TDIV`), because the simulation
runs at ~0.8 M clocks/s, about 100x slower than a board: then the chip's clock and
wireguard-go's roughly agree. `fw/hex/wg.hex` is the real-time build for a board.

## Results (simulation)

| test | result |
|---|---|
| model vs published vectors | 106 pass |
| model vs wireguard-go (both start) | 2 pass |
| ChaCha20, Poly1305 RTL | RFC 8439 2.3.2/2.4.2/2.5.2 + 200 random blocks; per-block accumulator = model |
| AEAD RTL | 63 published vectors (RFC 8439 2.8.2, BoringSSL, OpenSSL) + WireGuard message shapes |
| X25519 RTL | RFC 7748 5.2 (3 vectors), 6.1 Alice/Bob, 17 random/edge inputs (u >= p, top bit set, low-order points); 127,738 clocks every time |
| engine RTL (5 tests) | echo, to-CPU mailbox, 13 kinds of hostile packet, keypair rotation, 300-step random fuzz vs model |
| firmware crypto (on the PC) | BLAKE2s/HMAC/KDF/AEAD = model on vectors + random |
| replay window | k-induction proof: never accepts a counter twice, always accepts a fresh one, nothing past 2^64-2^13-1; 6/6 mutants caught |
| whole chip vs wireguard-go | 26/26: see below |

`wg-soc-test`, part 1 (wireguard-go starts): first ping incl. handshake, 10 pings, 1420-byte
pings, UDP echo of 0..1372 bytes, the firmware's status line (UDP 4000), 8 replayed data
messages (refused: replay window), 6 forged (bit flips, a new counter, a cut tag: refused by the
tag), 4 truncated and 4 malformed (refused before any decryption), the endpoint not moved by
them, a replayed initiation (old timestamp), a wrong mac1, a changed static field (AEAD), a
low-order ephemeral key (all-zero DH), and
wireguard-go's own rekey after 120 s with every ping (114-115 per run) answered across it. Part 2 (a fresh
chip starts because it has a datagram to send): its hello arrives, its datagrams every 2 s, ping
on its keypair, and its own rekey after 120 board seconds.

Costs at 100 MHz (simulation clock counts): handshake as responder 1.39 M clocks (13.9 ms: 4
X25519 on the engine 0.51 M, BLAKE2s and AEAD in software the rest); initiation 0.64 M; taking
a response 0.75 M. Transport: a 1,440-byte packet is sealed in 3,636 clocks, so the engine keeps
up with 100 Mbit/s Ethernet in both directions (ping echo decrypts then encrypts).
On the 50 MHz board build every clock count takes twice as long: a responder handshake is 27.8 ms,
and echo traffic (a decrypt and an encrypt of each packet, 7,272 clocks per 1,440 bytes, before
the copies in and out) stays below ~79 Mbit/s of payload, under the line rate.

Size and timing (open-source estimate, guide 31; `study/timing/wg/run_wg.sh`): wg_unit
13.6k LUT, 14.2k FF, 29 DSP, 4 BRAM. Worst system-clock path ~11.5 ns est (256-bit carry chains
in X25519), so not shown to make 100 MHz; details in the guide's section 62.9.
Vivado 2023.2 (board/nexys_a7_wg_top.sv, whole chip): 100 MHz misses by 3.4 ns (the
multiplier's fold, 64 CARRY4); 50 MHz closes, WNS +2.904 / WHS +0.026, 29.0k LUT, 22.0k FF,
60.5 BRAM, 65 DSP. Build: `vivado -mode batch -source scripts/build.tcl -tclargs -top
nexys_a7_wg_top -prog wg -clk_mhz 50`; at 50 MHz the script loads `fw/hex/wg50.hex`, the
firmware built for that clock (its timers and handshake timestamps count CPU clocks). `make
wg-soc-test-50` runs the chip test on that build: system clock = Ethernet clock, firmware for 50 MHz.

## Register map (slot 8, 0x1800_0000)

| offset | name | |
|---|---|---|
| 0x00 | ID | "WG01" |
| 0x04 | CTRL | [0] data plane on |
| 0x08 | STATUS | [0] MB_RX full, [1] command busy, [2] a current keypair exists |
| 0x0C | EVENTS | write 1 to clear: [0] data in, [1] data out, [2] next keypair confirmed, [3] no keypair to send with, [4] MB_RX filled, [5] command done |
| 0x10 | MYIP | the tunnel address (inner destination accepted, inner source of replies) |
| 0x14/0x18 | ALNET/ALMASK | the peer's allowed IPs (inner source accepted) |
| 0x1C | PORTS | [15:0] outer listen port, [31:16] inner UDP echo port |
| 0x20/0x24 | EPIP/EPPORT | the peer's endpoint, updated by every authenticated packet (roaming) |
| 0x28 | SEND | [1:0] current keypair slot, [8] valid |
| 0x2C | NEXT | [1:0] the responder's unconfirmed keypair, [8] valid; becomes SEND on its first good packet |
| 0x30 | CMD | [1:0] 1 send MB_TX raw (handshake message) / 2 encrypt MB_TX as a data message, [26:16] length |
| 0x34/0x38 | TXDIP/TXDPORT | where a raw message goes |
| 0x3C..0x48 | MRINFO, MRSIP, MRSPORT, RXDONE | what MB_RX holds: [10:0] length, [16] an inner packet (else a handshake message), its outer source; write RXDONE to free it |
| 0x4C | IRQEN | events that raise the interrupt |
| 0x80.. | counters | rx, ok, auth, replay, bad, hs, hsdrop, tx, nokey, indrop, cpu, echo, keepalive, cpudrop, toobig (16 bits). nokey also counts packets dropped because the CPU rewrote their slot mid-flight |
| 0x100.. | keys | slot s: send key words 16s..16s+7, receive key 16s+8..16s+15 (write only). Writing any key word turns the slot off and resets its counters and window, so a new key never meets an old send counter |
| 0x200.. | X25519 | scalar 0x200, u 0x220, start 0x240, busy 0x244, result 0x260 |
| 0x400+32s | keypair slot s | +0 [0] valid [1] reset counters (write) [2] confirmed, +4 local index, +8 remote index, +C/+10 send counter, +14 packets received |
| 0x800 | MB_RX | 2 KB, a message for the CPU |
| 0x1000 | MB_TX | 2 KB, a message from the CPU |

## Test keys

`keys/TEST-ONLY-board.*` and `keys/TEST-ONLY-peer.*` are made from SHA-256 of a public string
(`"TEST ONLY - public test key, never use for real traffic - wg <name>"`), so anyone can
recompute them: the board's private key is in this repository and in every bitstream built from
it. Board public key `4Tjbu84Zg9y3hKFNTTTwxc+Q13V12vvYlQuHJuUwvC8=`, PC
`jk/JvjvPfzkE32pufVmypEBJUHt00+Yxj7l1Vtfijjo=`. A real key would have to be made on the board
from a real random source and kept out of the bitstream; none of that is done.

## What this learning build does not protect against

- **Anyone with this repository.** The keys are public test keys, compiled into the firmware.
- **A predictable random number source.** Ephemeral keys and indices come from a ChaCha20
  generator seeded by a build-time constant and the cycle counter at boot and at each packet's
  arrival. An observer can guess the counter closely, so the ephemeral keys are guessable, and
  with them the session keys: **no forward secrecy in practice.** A real build needs a hardware
  entropy source (ring oscillators with health tests, as in NIST SP 800-90B) feeding a DRBG.
- **Side channels.** The X25519 core takes the same number of clocks for every input, but
  nothing has been done about power or electromagnetic leakage, and the software BLAKE2s/AEAD
  is only as constant-time as the C compiler leaves it. The data plane's timing depends on
  packet length (as WireGuard's does).
- **Reset.** The board has no clock: its TAI64N timestamps restart at the build time after each
  reset, so a peer that saw a later timestamp ignores the board's initiations until the peer is
  restarted (the PC starting the handshake still works), and the board forgets the newest
  timestamp it accepted, so an old initiation captured before the reset is answered again (it
  can't be completed without the PC's private key, as in WireGuard).
- **Load.** No cookie replies, no rate limiting of handshakes: a flood of valid-mac1 initiations
  keeps the CPU busy (13.9 ms each at 100 MHz, 27.8 ms on the 50 MHz board build). mac1 still stops initiations from anyone who doesn't know
  the board's public key.
- **More than one peer**, IPv6, inner fragments (passed to the CPU and dropped), and
  persistent keepalives are not implemented.
- **The FPGA itself.** No bitstream encryption or authentication; JTAG can read and change
  everything.
- **Hardware.** Nothing here has run on a Nexys A7; Vivado closes timing at 50 MHz only.
