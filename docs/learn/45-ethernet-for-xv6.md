# 45. xv6 on the network: an Ethernet controller and a small IP stack

In guide 41 xv6 booted to a shell, and in guide 44 it got a disk that keeps its files. It still
lived alone: no program on it could talk to another computer. The Nexys A7 has an Ethernet
port, and this SoC already speaks Ethernet in hardware twice: the detector's video link
(`video_eth`, guide 6) and the pure-RTL UDP/IP stack (`netstack/`, see `netstack/README.md`). Both of those answer
packets with no CPU at all. An operating system wants the opposite: hardware that only moves
frames, and software that decides what they mean.

This guide adds that hardware, a **network interface controller** (NIC) the CPU drives, then
gives xv6 a driver, a small IP stack (ARP, IPv4, ICMP echo, UDP) and socket system calls. At
the end, in simulation, a Linux PC pings xv6, xv6 pings the PC, and UDP programs on each side
exchange messages, all over the same RMII wires the board's PHY chip would use. Then the PC
attacks it with broken frames, a ping flood and random junk, and xv6 keeps running.

Files: `nic/rtl/nic.sv`, `nic/rtl/nic_pkg.sv`, `nic/rtl/nic_ram.sv` (the controller),
`nic/dv/test_nic.py` (block tests), `formal/nic/` (proof), `os/xv6/kernel/nic.c` (driver),
`os/xv6/kernel/net.c` + `net.h` (the stack), `os/xv6/kernel/sysnet.c` (system calls),
`os/xv6/user/{ping,udpecho,udpsend,netstat,nettest}.c` (programs), `sim/tb_soc.cpp` (the TAP
bridge), `scripts/xv6_net_sim.py` (the demo). `make nic-test`, `make xv6-net-test`.

## 45.1 What a NIC does, and what it leaves to software

An Ethernet **frame** on the wire is: preamble (7 bytes of `0x55`), start delimiter `0xD5`,
destination MAC (6 bytes), source MAC (6), EtherType (2: `0x0800` IPv4, `0x0806` ARP), the
payload (46 to 1500 bytes), and a 4-byte **FCS** (a CRC-32 of everything after the delimiter).
Between frames there are at least 12 idle byte times. The smallest frame is 64 bytes with the
FCS (shorter payloads are padded with zeros), the largest 1518 (1522 with a VLAN tag).

On the Nexys A7, a LAN8720 PHY chip turns the cable's signals into **RMII**: a 50 MHz clock,
two data bits each way per clock, and a "data valid" line. At 100 Mbit/s one byte takes four
clocks. netstack already has the two halves that deal with RMII bits (`rmii_rx`: find the
delimiter, assemble bytes, check the FCS and length; `rmii_tx`: send preamble, bytes, padding,
FCS, then wait out the gap). Those are reused unchanged.

What is new is the part in the middle: where do received frames wait until the CPU reads them,
and how does the CPU hand over a frame to send? A NIC answers with **buffers** and **rings**,
and with an **interrupt** so the CPU doesn't have to keep asking.

## 45.2 Buffers inside the controller, not DMA

Most real NICs use **DMA**: the driver gives the NIC addresses in main memory and the NIC
writes received frames there by itself. That is fast, but on this SoC it would be a trap. The
CPU's data cache (guide 37) is write-back, and with two harts (guide 42) it is write-through
with snooping only between the two harts. Nothing snoops a DMA engine's writes into DDR2. A
frame written there could sit behind stale cache lines, and the driver would read old bytes.
Real drivers fix this with "invalidate these lines" instructions, and our core has none.

So the buffers live inside the controller, in its register window, which is in the
**uncached** peripheral space. The driver copies a frame with plain word loads and stores and
never thinks about caches, on one hart or two. The copy costs about one CPU cycle per byte.
At 100 Mbit/s a byte takes 80 cycles of a 100 MHz clock on the wire, so copying uses under 2%
of the link's time. The buffers are block RAM: 8 receive buffers and 4 transmit buffers of
2 KB each (24 KB, 6 RAMB36).

| window offset | what |
|---|---|
| `0x0000` | registers (`nic_pkg.sv`): ID `"NIC1"`, CTRL, STATUS, MAC address, ring pointers, lengths, counters, MDIO pins |
| `0x4000` | 4 transmit buffers of 2 KB, write-only |
| `0x8000` | 8 receive buffers of 2 KB, read-only |

With `NIC=1` the small (BIG=0) SoC has it in slot 8 at `0x1800_0000`. Its interrupt line goes
to the core's machine external interrupt.

## 45.3 Two rings

**Receive.** The 8 receive buffers form a ring with two pointers. The MAC owns the **write
pointer**: it writes each incoming frame into the buffer the write pointer names, byte by
byte as it arrives. When the frame ends, the MAC decides:

- FCS right, length 64..1522, and the destination is our MAC, broadcast, any multicast (if
  ALLMULTI is set) or anything (PROMISC): **keep it**. Note the length in that buffer's length
  register and move the write pointer on.
- Otherwise: leave the pointer where it is. The next frame overwrites the garbage. Only a
  counter (RXBAD or RXFILT) remembers it.

The CPU owns the **read pointer**. RXPTR shows both pointers and the count of frames waiting.
The driver reads RXLEN (the length of the oldest frame, without the FCS, plus a broadcast and
a multicast flag), copies the frame out of its buffer, and writes RXPOP to give the buffer
back, which moves the read pointer.

The pointers are one bit wider than needed for 8 buffers (4 bits for 8 slots). That extra bit
tells "full" from "empty": if the pointers are equal the ring is empty, if they differ by
exactly 8 it is full. When a frame starts while the ring is full, the MAC doesn't take it and
counts it in RXNOBUF. The rule that matters most: **the MAC never writes a buffer the CPU has
not given back.** The proof in 45.6 checks it.

**Transmit.** The same in the other direction. The driver copies a frame into the transmit
buffer at the transmit write pointer and writes its length to TXSEND, which queues it. The MAC
sends queued frames in order and moves the transmit read pointer as each one finishes. TXSEND
is refused (STATUS.TXERR, nothing queued) if all 4 buffers are queued, or if the length is 0,
over 1518, or has stray upper bits. Frames under 60 bytes are padded by `rmii_tx`.

## 45.4 Two clocks that don't know each other

The registers run on the bus clock (100 MHz on the board). The MAC runs on the 50 MHz RMII
clock, which comes from the PHY's oscillator. The two are **unrelated**: their edges slide past
each other. A flop that samples a signal from the other domain just as it changes can go
**metastable** (neither 0 nor 1 for a while). The rules for crossing safely (guides 6 and 14 have
more):

- **Single bits** go through two flops in a row, so a metastable first flop has a whole clock to
  settle before anyone uses its value.
- **Multi-bit values must not be sampled while changing.** If a 4-bit pointer goes from 0111 to
  1000, all four bits change; a sample in the middle can see any mix, such as 1111, a pointer
  that never existed.

The pointers cross as **Gray code**: a numbering where consecutive values differ in one bit
(0000, 0001, 0011, 0010, 0110, ...). The pointers only ever step by one, so only one bit is
changing at any moment, and a sample in the middle sees either the old pointer or the new one.
Both are safe: an old write pointer only makes the CPU think a frame hasn't arrived yet; an old
read pointer only makes the MAC think a buffer is still taken. Neither side can ever think it
has more than it does. This is the classic asynchronous FIFO (Cummings), with whole frames as
its entries.

The other things that cross:

- **Lengths.** A buffer's length is written before its pointer moves, and read by the other side
  only after it sees the pointer move, so it is stable whenever it is read.
- **Events** for the counters (frame kept, frame dropped, frame sent) are toggles through two
  flops: frames are hundreds of RMII clocks apart, far more than the synchronizer needs.
- **CTRL bits** (receive on, PROMISC, ALLMULTI) go through two flops and are sampled once, at
  the start of a frame, so a frame is judged by one setting. The MAC address is quasi-static:
  the driver changes it only with receive off.
- **Reset** reaches the RMII side through its own two-flop synchronizer, so it is released on
  an RMII clock edge.

The block tests run the bus clock at 10.3 ns, 7.7 ns and 23 ns against the RMII clock's 20 ns,
so the edges land at every phase.

## 45.5 xv6: an interrupt without an interrupt controller

xv6 normally gets device interrupts through a PLIC (platform-level interrupt controller) into
**supervisor** mode. This SoC has no PLIC; the controller's line is the core's **machine**
external interrupt, and the kernel runs in supervisor mode. xv6 already solves the same
problem for the timer: the timer interrupts machine mode, and a tiny machine-mode handler
(`timervec` in `kernelvec.S`) passes it on by raising a supervisor **software** interrupt.

The Ethernet interrupt takes the same road. (`start.c` turns the machine external interrupt on
only if the controller's ID register reads "NIC1": in other builds other devices could share
the line. Even in the Ethernet build the console UART shares it, and the UART's receive
interrupt is on after reset: a key pressed during boot held the line high, so `timervec`
masked the controller, returned, and was interrupted again forever, before the kernel printed
a word. The review found this; `start.c` now turns the UART's interrupts off in machine mode
before it enables the line.)

1. `timervec` checks `mcause`. For the external interrupt it writes the controller's CTRL with
   the interrupt enables cleared (the line is level-triggered and would fire again at once),
   sets this hart's Ethernet flag word to 1, and raises the supervisor software interrupt.
   For the timer it does the old work and sets the hart's tick flag word.
2. `devintr()` (supervisor mode) clears the software-interrupt bit **first**, then reads each
   flag word and, if it is set, clears it **before** doing that cause's work. In that order,
   a flag set after the clear raises the software interrupt again, and a cause that comes
   again between the read and the clear is covered by the work about to run, so none is lost.
   Only the same hart writes its flag words (machine mode interrupts supervisor mode, never
   runs beside it), so plain loads and stores are enough.
3. The Ethernet flag calls `nicintr()`, which takes frames out of the ring and turns the
   interrupt back on when the ring is empty. The tick flag does the tick (and now also
   `net_tick()` for timeouts).

The first version kept both causes as bits of one word, set with `amoor.w` in machine mode and
taken with an atomic swap in `devintr()`. That booted on one hart but hung the two-hart SoC
(guide 42) before the shell, NIC or not: an atomic from supervisor mode on that word never
finished. The review replaced the atomics with the plain words above, which are enough here
anyway. The cause turned out to be in the core, not in this driver: an atomic in supervisor
mode takes the bus lock, then looks its page up in the TLB. If the page isn't there, the
walker fetches it and the atomic goes back to the lookup, where it waited for a lock it already
held. It sat there forever, and the other hart stopped at its next store. The timer-flags page
was simply the first page an atomic touched cold. Guide 42.3 has the fix. The plain words stay:
they are correct and need no lock.

**Receive livelock.** If every frame raises an interrupt, a flood can keep the CPU in the
handler forever: the classic receive livelock. `nicintr()` takes at most one ring's worth
(8 frames). If the ring is still not empty, the interrupt stays off and the 2 ms clock tick
polls until it drains. Under a flood the controller drops what doesn't fit (RXNOBUF) and the
shell still answers. Linux's NAPI does the same thing.

## 45.6 The stack: what each layer checks

`net.c` is about 670 lines. Each layer checks everything before it trusts a byte, because the
other end of a cable can send anything:

| layer | what it does | what makes it drop a packet (each counted) |
|---|---|---|
| Ethernet | EtherType dispatch | not ours, unknown type |
| ARP | answers "who has 192.168.7.2?", learns from requests and replies addressed to it (16-entry table); asks and waits up to 3 s before sending to a new neighbour | wrong hardware/protocol type or sizes, not for us |
| IPv4 | version 4, header length, total length within the frame, header checksum, destination is us or broadcast | any of those wrong; fragments (dropped: nothing here needs them) |
| ICMP | echo reply, with the same id, sequence and data | bad checksum; echo to a broadcast address (no smurf amplifier) |
| UDP | length within the IP packet, checksum (if not zero), a socket bound to the port | else counted; no socket: ICMP "port unreachable" back |

Sockets are small: `socket(type)` (UDP or ICMP echo), `bind(fd, port)`,
`sendto(fd, buf, n, ip, port)`, `recvfrom(fd, buf, n, from)` (`from[0]` = ip, `from[1]` = port),
`settimeout(fd, ms)` (0 = wait forever, at most about 35 minutes).
A socket is a file descriptor (`FD_SOCK`), so `close()` works. Each socket queues up to 16
received datagrams, each in a page from `kalloc()`; past that, datagrams are dropped and
counted. `netstat` prints all 26 counters.

## 45.7 A real Linux on the other end of the wire

The Verilator model of the SoC (`sim/tb_soc.cpp`) can bridge its RMII pins to a Linux **TAP
device** with `+tap=NAME`. A TAP device is a virtual Ethernet card: frames the kernel sends to
it come out of a file descriptor, and frames written to that descriptor arrive in the kernel as
if from a cable. The bridge serialises each frame from the TAP into RMII bits (preamble, FCS
and all) on the model's receive pins, and turns the model's transmit bits back into frames for
the TAP, dropping any with a bad FCS. Linux thinks it has a network card at 192.168.7.1 with
xv6 at 192.168.7.2 on the other end. `ping`, Python sockets and `tcpdump` work as usual.

A real NIC can't send a frame with a bad FCS or a 20-byte runt on purpose, so the bridge
understands three control frames (EtherType `0x88B5`) that the test sends to it: send this
frame raw (a runt), with a wrong FCS, or cut off after N bytes.

`make xv6-net-test` (needs root for the TAP device; about 5 minutes) does, in order:

1. boot xv6 to a shell (about 110 s);
2. xv6 `udpsend` to Linux, which has to ARP first;
3. Linux `ping` 5 times, then 1472-byte pings with "don't fragment" (the largest that fits);
4. xv6 `udpecho` server: one message at a time, a 1472-byte one, then a burst of 20 (about
   half come back: the bridge delivers the burst back to back at wire speed, and frames that
   arrive while all 8 receive buffers are full are dropped and counted in RXNOBUF);
5. xv6 `ping` Linux; `nettest` (sockets, timeouts, ports in use, bad calls);
6. 28 hostile frames: bad IP version, lengths and checksums, fragments, bad UDP and ICMP,
   bad ARP, wrong EtherType, broadcast ping, runts, bad FCS, cut frames, a frame to another
   MAC. After each, the right counter in `netstat` must have moved, and nothing may reach the
   echo server;
7. `ping -f` (flood), 300 junk broadcasts, 300 random frames, then the shell, UDP and ping
   must still work.

A simulated SoC runs about 1000 times slower than the board, but Linux's clock is real time.
So a flood that the board would answer in full is mostly dropped in simulation, and the test
asks only that some replies come back and xv6 survives. The round-trip of ~57 ms measured in
simulation is about 57 µs of board time.

## 45.8 How it is checked

- **Block tests** (`make nic-test`, 9 cocotb tests): netstack's PHY driver and monitor play the
  wire. Every frame size, the address filter, 9 kinds of bad frame, the ring overflowing and
  lapping, receive turned off, transmit with every refusal, the interrupt, and random traffic
  both ways with random CPU delays. Three bus clock periods.
- **Formal** (`make -C formal nic`): SymbiYosys with `multiclock on`, so the solver chooses
  when each clock ticks, and a stub receive MAC whose outputs are free: frames may "start" in
  the middle of a frame or end without starting. The k-induction proof says, for every run of
  any length and any clock ratio: every Gray pointer is the Gray code of its binary pointer;
  the pointer copies sit in order around each ring and never span more than the ring
  (an **invariant chain**: copy of read pointer <= read pointer <= copy of write pointer <=
  write pointer); the buffer being filled is free, and every write the receive RAM's own port
  sees goes into that buffer; TXSEND never overwrites a queued frame's length; the MAC only
  sends a queued frame. Covers show both rings filling and lapping.
  `formal/mutate.py` injects 6 bugs (ignore "full" on either side, a binary pointer across the
  crossing, send from an empty ring, pop an empty ring, a RAM write enable that ignores
  whether the frame is being kept); the proof catches all 6. (The review added the RAM-port
  check: the harness first checked only `rx_on`, so a write enable without it still proved.)
  `bus/fabric.sby:prove_nic` checks the SoC bus still acks every slot correctly with the NIC
  in slot 8.
- **System test**: 45.7.

Two lessons from the proof:

1. A first version of the harness passed, but its covers showed that no frame was ever received.
   The stub's free outputs were undriven wires, and Yosys's optimiser had folded their unknown
   values into constants **before** they were made free, so the receive half of the design was
   optimised away, and the proof proved nothing about it. Now `setundef -anyseq` runs before
   `prep`. A proof is only as good as its covers: always check that the interesting things can
   happen.
2. With the receive side real, induction failed at once: a state where the MAC was filling a
   buffer that its own (old) copy of the read pointer said was the last free one. Such a state
   is unreachable (the MAC checks for a free buffer at the start of each frame, and the copy
   only moves forward), but induction doesn't know that until the invariant says so. The fix
   was to state it from the MAC's point of view: while receiving, the ring is not full even as
   the MAC sees it.

## 45.9 What is not done

- **Not built in Vivado, not tried on the board** (testplan NIC-09). There is no board top that
  runs xv6 yet. `nic/README.md` has an open-source size and timing estimate.
- No TCP (netstack's stateless HTTP server is a different design). No DHCP: the address is fixed
  (192.168.7.2/24, MAC 02:4a:46:50:00:02 in `net.h`). No IP fragments, no routing beyond the
  local network.
- The MDIO pins are bit-banged registers; the driver doesn't read the PHY's link state.
- **Two harts: the quick steps only.** `make xv6-net-smp-test` (`HARTS=2 NIC=1`) passes the
  network test without its flood and fuzz steps (13/13, ~5 min). Before the core fix in 45.5
  the first send froze the kernel: `__atomic_fetch_add(&ip_id, 1)` in `ip_send()` was the first
  atomic on that page. The microSD build with the NIC (`SD=1 NIC=1`) passes the same steps
  (`xv6_net_sim.py --quick +sd_image=...`, 13/13).

## Try it

```
make nic-test                    # block tests, ~1 min
make -C formal nic               # proof, bmc, covers, ~1 min
sudo make xv6-net-test           # the whole demo against Linux over a TAP device, ~5 min
sudo make xv6-net-run            # xv6 on the network, its console on a pty; then from Linux:
ping 192.168.7.2
echo hi | socat - UDP:192.168.7.2:7    # after "udpecho 7 &" in xv6
```
