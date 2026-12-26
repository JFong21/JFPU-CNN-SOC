# sboot: secure boot

An optional build of the SoC (`SECURE=1`, off by default) whose boot ROM starts a DDR2 program
only if it carries a valid LMS/HSS signature (RFC 8554, NIST SP 800-208) from the trusted key.
The beginner's guide, including what this does **not** protect against, is
[docs/learn/49-secure-boot.md](../docs/learn/49-secure-boot.md).

| path | what |
|---|---|
| `rtl/sha256_core.sv` | SHA-256 compression, one round a clock (65 clocks a block) |
| `rtl/sbu.sv` | the secure boot unit, slot 10 (0x1A00_0000): engine, LMS chain mode, KEYHASH, MIN_SVN and DBG_OK parameters, BOOT/SVN/MEASURE frozen by LOCKED, `dbg_en` for the JTAG gate |
| `host/hsslms.py` | LMS/HSS in Python (sign + verify), the reference everything is checked against |
| `host/sbsign.py` | keys, signing, `pubhash` (the KEYHASH value), and a PC copy of the ROM's checks |
| `host/sb_load.py` | sends a signed image to the ROM over the UART |
| `host/test_vectors.py` | RFC 8554 Appendix F and NIST ACVP LMS vectors |
| `host/mkvectors.py` | writes `fw/sb_rfc_vectors.h` (the RFC cases for `fw/sbtest.c`) |
| `vectors/` | the official vectors used by the tests (RFC 8554 test cases, ACVP LMS and SHA2-256 subsets) |
| `keys/TEST-ONLY-*.json` | **test keys, public on purpose. Never trust them for anything real.** |
| `dv/test_sbu.py`, `dv/tb/` | the unit against FIPS 180-4 / ACVP SHA-256, chain mode, lock |
| `dv/test_hss_c.py`, `dv/hss_host.c` | the ROM's C verifier (`fw/hss_verify.h`) vs Python, with sanitizers |
| `results/boot_times.csv` | verify cycles with the engine and with software SHA-256 |

Register map (word offsets in the 4 KB window):

| offset | name | |
|---|---|---|
| 0x000 | ID | "SB01" = 0x53423031 |
| 0x004 | CTRL | write 1 = INIT (start from the IV), 2 = START a block, 4 = CHAIN |
| 0x008 | STATUS | 1 = BUSY, 2 = MBUSY (M still needed: writes to M/CTRL/CHAIN_N ignored) |
| 0x00C | CHAIN_N | chain steps |
| 0x040-0x07C | M | message block, words as SHA-256 sees them (big-endian) |
| 0x080-0x0BC | M, byte-swapped | for bytes straight from memory |
| 0x0C0-0x0DC | H | digest, big-endian words |
| 0x0E0-0x0FC | H, byte-swapped | digest in memory byte order |
| 0x100-0x11C | KEYHASH | read-only, memory byte order |
| 0x120 | MIN_SVN | read-only |
| 0x124 | CONFIG | read-only: bit 0 DBG_OK (this board lets a debug-signed image open JTAG; 0 on production boards) |
| 0x140 | BOOT | bit 0 VERIFIED, bit 1 DBG_EN (only with VERIFIED, and only if DBG_OK), bit 31 LOCKED; writable until LOCKED |
| 0x144 | SVN | the started image's version; writable until LOCKED |
| 0x160-0x17C | MEASURE | the started image's digest Q; writable until LOCKED |

Writes need all four byte lanes. Chain mode: write I (16 bytes), q, i, j and tmp into M as the
55-byte message of RFC 8554 Algorithm 4b, CHAIN_N = steps, CTRL = CHAIN; H then holds the end of
the chain.

```
make test          # all block tests (~30 s)
make lint
make -C ../formal sbu
make -C .. sb-test # the whole SoC
```
