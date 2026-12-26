# nic: an Ethernet controller the CPU drives, and networking in xv6

`rtl/nic.sv` is a 10/100 Ethernet controller for the Nexys A7's RMII PHY (LAN8720). The CPU
moves the frames: it copies a frame into one of 4 transmit buffers and writes its length; the
MAC fills a ring of 8 receive buffers that the CPU reads and gives back. The buffers are inside
the controller, in uncached peripheral space, so no driver ever has to think about the CPU's
caches (there is no DMA). The MAC halves are netstack's `rmii_rx` and `rmii_tx`. With `NIC=1`
the small (BIG=0) SoC has it in slot 8 (`0x1800_0000`, 64 KB window), its interrupt on the
core's machine external interrupt. xv6 drives it (`os/xv6/kernel/nic.c`) and has ARP, IPv4,
ICMP echo, UDP and datagram sockets (`net.c`, `sysnet.c`). The beginner's guide is
[docs/learn/45-ethernet-for-xv6.md](../docs/learn/45-ethernet-for-xv6.md).

**Status: simulation only.** Not built in Vivado and not tried on the board (testplan NIC-09).

## Files

| file | what |
|---|---|
| `rtl/nic_pkg.sv` | register offsets and bits (the driver and the tests use the same numbers) |
| `rtl/nic.sv` | the controller: registers, the two rings across the bus / RMII clock domains, address filter, counters, interrupt |
| `rtl/nic_ram.sv` | simple dual-port RAM, two clocks, byte writes (the buffers: 6 RAMB36) |
| `dv/test_nic.py`, `dv/Makefile` | 9 cocotb tests, netstack's PHY driver and monitor on the wire |
| `../formal/nic/` | k-induction proof of the rings for any clock ratio; mutants in `../formal/mutate.py` |
| `../study/timing/nic/run_nic.sh` | open-source size/timing estimate |
| `../os/xv6/kernel/{nic.c,net.c,net.h,sysnet.c}` | xv6 driver, stack, system calls |
| `../os/xv6/user/{ping,udpecho,udpsend,netstat,nettest}.c` | xv6 programs |
| `../sim/tb_soc.cpp` | `+tap=NAME` bridges the model's RMII pins to a Linux TAP device |
| `../scripts/xv6_net_sim.py` | the Linux-against-xv6 demo and attack test |

## Registers

| offset | name | bits |
|---|---|---|
| 0x00 | ID | `0x4E494331` ("NIC1") |
| 0x04 | CTRL | 0 RXEN, 1 PROMISC, 2 ALLMULTI, 3 RXIE, 4 TXIE, 5 PHYRUN (the PHY's reset pin) |
| 0x08 | STATUS | 0 RXRDY, 1 TXFULL, 2 TXIDLE, 3 TXDONE (W1C), 4 TXERR (W1C), 5 IRQ |
| 0x0C / 0x10 | MAC0 / MAC1 | MAC bytes 0-3 / 4-5, first byte on the wire in [7:0]; change only with RXEN off |
| 0x14 | RXPTR | [3:0] read pointer, [11:8] write pointer, [19:16] frames waiting |
| 0x18 | RXLEN | the oldest waiting frame: [10:0] bytes without the FCS, [16] broadcast, [17] multicast |
| 0x1C | RXPOP | write: give the oldest frame's buffer back |
| 0x20 | TXPTR | [2:0] write pointer, [10:8] read pointer, [18:16] buffers free |
| 0x24 | TXSEND | write [10:0] bytes: queue the buffer at the write pointer. Refused (TXERR) if full, 0, > 1518 or upper bits set |
| 0x28 | MDIO | [0] MDC, [1] MDIO out, [2] MDIO drive, [3] MDIO in (bit-banged) |
| 0x30..0x40 | RXOK, RXNOBUF, RXBAD, RXFILT, TXOK | counters; any write clears one |
| 0x4000 | TX buffers | 4 x 2 KB, write-only, buffer k at 0x4000 + k x 0x800 |
| 0x8000 | RX buffers | 8 x 2 KB, read-only, buffer k at 0x8000 + k x 0x800 |

`irq = (RXIE && RXRDY) || (TXIE && TXDONE)`, registered. A received frame is kept if its FCS is
right, 64 <= length <= 1522 and its destination is this MAC, broadcast, multicast with ALLMULTI,
or anything with PROMISC; a frame that starts while all 8 buffers are full is counted in RXNOBUF.

## Running

```
make nic-test                          # 9 block tests (also: make -C nic/dv CLK_PS=7700 / 23000)
make -C formal nic                     # prove, bmc, cover (~1 min)
python3 formal/mutate.py 3 nic_rx_ignores_full nic_tx_ignores_full nic_rx_binary_ptr nic_tx_sends_empty nic_pop_when_empty
sudo make xv6-net-test                 # xv6 vs Linux over a TAP device (~5 min, needs /dev/net/tun)
sudo make xv6-net-run                  # xv6 on the network, console on a pty
study/timing/nic/run_nic.sh            # size and timing estimate (needs study/timing/setup.sh's Yosys)
```

## Results (simulation, 2026-12-26)

- Block tests: 9/9 at bus clocks of 10.3, 7.7 and 23 ns against the 20 ns RMII clock.
- Formal: proof PASS (k-induction), bmc 60 PASS, all 8 covers reached (both rings fill and lap);
  6/6 mutants caught (the review added the receive RAM's write port to the proof). `formal/bus/fabric.sby:prove_nic` / `cover_nic` PASS.
- `make xv6-net-test`: 18/18 steps. Linux ping 5/5, 1472-byte pings with DF, xv6 ping Linux,
  UDP both ways, about half of a burst of 20 echoed (10 and 9 in two runs: the rest arrived back to back while the 8 receive buffers
  were full, and were counted in RXNOBUF), all
  28 hostile frames dropped and counted in the right counter, `ping -f` 54-56 of 200 answered (the
  simulated SoC runs ~1000 times slower than Linux's real-time clock), shell/UDP/ping fine after
  300 junk broadcasts and 300 fuzz frames, no panic. Boot to the shell ~110 s.
- Open-source estimate (Yosys 0.60 synth_xilinx + depth.py, guide 31; `study/timing/results/nic_*.txt`):
  ~715 LUT + 5 LUTRAM (RAM32M), 512 FF, 6 RAMB36. Worst path ~6.1 ns est (bus domain: the
  synchronized TX read pointer -> buffers used -> TXSEND's write of the length), against 10 ns;
  RMII side ~4.8 ns against 20 ns. The paths into each synchronizer's first flop are not timed
  paths (a board XDC needs `set_max_delay -datapath_only` on them). Not Vivado.

## Not done

Vivado, the board, a board top that runs xv6; TCP, DHCP, IP fragments; reading the PHY's link
state over MDIO. Two harts with the NIC pass the network test's quick steps (`make
xv6-net-smp-test`); the freeze on the first send was a core bug, fixed (guide 45.5).
