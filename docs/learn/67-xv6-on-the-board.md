# 67. xv6 on the board: booting a Unix from a microSD card

Guides 41, 44 and 45 built a small Unix (xv6) on this SoC, a microSD card for its disk and an
Ethernet controller for its network. All three lived in simulation, where the kernel is simply
*there*: the DDR2 model starts out holding it, and the card and the PHY are models inside
`soc_top`. A real board powers up with DDR2 full of noise, a card that has to be woken up by the
SD spec's rules, and a PHY that wants a clock from the FPGA. This guide adds what the board needs:

- a **board top** that puts the real DDR2 controller (the MIG), the card slot and the Ethernet PHY
  on the same chip as the MMU processor;
- a **boot loader** in the on-chip memory that reads the kernel off the card into DDR2;
- a **card layout** with two partitions (the kernel and xv6's file system) and a way to write it
  from Windows;
- a **simulation of the board top through its pins only**, with the card model in the slot, a
  Linux TAP device behind the PHY's pins, and the PHY clocked by the FPGA's own reference clock.

```
sdboot: JFPU xv6 board boot loader
sdboot: SDHC card
sdboot: loading 1089536 bytes from sector 2048
sdboot: kernel from the card
sdboot: starting at 0x80100010

xv6 kernel is booting

sd: 6144 KB SDHC card, file system at sector 10240
nic: 2:4a:46:50:0:2
init: starting sh
$
```

(That is the simulated board top's console, `make xv6-board-test`. On a real card the size line
shows the card's real size.)

Files: `board/nexys_a7_xv6_top.sv` (board top), `fw/sdboot.c` (boot loader),
`os/xv6/mksdimg.py` (card image), `constraints/nexys_a7_sd.xdc` (card slot pins),
`scripts/build.tcl` (`-top nexys_a7_xv6_top -prog sdboot`), `sim/xv6_board_tb.sv`,
`sim/tb_xv6_board.cpp`, `sim/tb_models.hpp` and `scripts/xv6_board_sim.py` (the board-top test),
`study/timing/xv6/run_xv6_top.sh` (open-source size and timing estimate).

## 67.1 What goes on the chip

`board/nexys_a7_xv6_top.sv` instantiates `soc_top` with:

| parameter | value | why |
|---|---|---|
| `MMU`, `A_EXT` | 1 | S and U modes, Sv32 page tables, atomics: what xv6 needs (guide 41) |
| `ICACHE_SETS`, `DCACHE_SETS` | 256 | 4 KiB caches; the MMU needs both, and xv6 runs from DDR2 through them |
| `DC_WB` | 1 | write-back data cache (one hart) |
| `SD`, `SD_MODEL` | 1, 0 | the card controller in slot 9, on the real pins instead of the model |
| `NIC` | 1 | the CPU's Ethernet controller in slot 8 (guide 45) |
| `DDR_MODEL` | 0 | the MIG's user interface on the top's ports, not the DDR2 model |
| `MEM_WORDS` | 4096 | 16 KiB of on-chip memory: the boot loader is ~3 KiB |
| `SD_CD_PIN` | 0 | ignore the card-detect pin (its polarity is unconfirmed on the board): an empty slot shows as a card that doesn't answer CMD0. 1 uses the pin, low = card in |

Everything else is the plain MNIST-size SoC (its small accelerator stays; xv6 never touches it).

**One hart.** The two-hart build boots xv6 with the NIC in simulation (`make xv6-net-smp-test`),
but it is bigger, uses a write-through cache, and has never been near Vivado. A first board try
should change as little as possible at once.

**Clocks.** One MMCM, VCO at 1000 MHz, makes four clocks:

- the SoC clock, **50 MHz by default** (`CLK_MHZ`). The MMU core's worst path is estimated at
  about 10 ns (guide 31's method), and the language model build, without the MMU, missed 100 MHz
  in Vivado by 0.8 ns. 50 MHz leaves a whole 10 ns of room. Nothing in xv6 cares: the timer counts
  microseconds (the CLINT divides by `CLK_HZ / 1_000_000`) and the UART divider comes from
  `CLK_HZ`. `build.tcl -clk_mhz 100` builds the same design at 100 MHz to see how close it gets;
- 50 MHz for the Ethernet side (`eth_clk`) and the same 50 MHz shifted by 306 degrees for the
  PHY's reference, forwarded out of `ETH_REFCLK` through an ODDR (`u_ref_pin`). This is exactly
  the detector top's arrangement, and `constraints/nexys_a7_eth.xdc`'s RMII input and output
  delays are written against that pin;
- 200 MHz for the MIG (its system clock and IDELAY reference). The MIG makes its own
  `ui_clk`, and `rtl/ddr/ddr_bridge.sv`'s asynchronous FIFOs carry everything across
  (`constraints/nexys_a7_ddr.xdc`, guide 22).

**Reset.** The CPU reset button resets the SoC; the MIG resets only with the MMCM. So DDR2 keeps
its contents across a CPU reset, which matters below.

## 67.2 The boot loader

The core starts at address 0, in the on-chip memory. `fw/sdboot.c` is the program there, and it
has one job: get a kernel image into DDR2 at 0x8010_0000 and jump to it. The image format is the
one every DDR2 program already uses (`fw/mkddrimg.py`, guide 37): a 16-byte header (magic
"JFPU", length, entry point, checksum) and then the program.

1. **The card.** Power it up and run the SD spec's SPI start-up: at least 74 clocks with CS high,
   CMD0 (go to SPI mode), CMD8 (a version 2 card echoes the check pattern), ACMD41 until the card
   says it is ready, CMD58 (block or byte addresses?), CMD59 (CRCs on), then full speed. These
   are the same steps, in the same order and with the same waits, as the kernel's own driver
   (`os/xv6/kernel/sd.c`, guide 44), because the card does not know who is talking to it.
2. **The partition table.** Sector 0 is an MBR. The loader looks for the first partition of type
   0x7F (a type the partition-type lists keep for one's own use) and reads its first sector: the
   image header. If the magic is right and the length fits the partition, it reads the rest of
   the image, one 512-byte sector at a time, straight into DDR2 through the data cache.
3. **The checksum.** Only a good checksum starts the image. Then `fence.i`: it writes back the
   dirty data cache lines (the image was written as data) and empties the instruction cache.

If the card fails (no card, no kernel partition, a bad checksum), the loader falls back to what
DDR2 already holds if its checksum is good, and otherwise waits for the image on the UART, the
same protocol as `fw/ddrboot.c` (`host/load_ddr.py`). In practice the DDR2 fallback rarely helps
after xv6 has run, since the kernel writes to its own data section and that changes the checksum.
It is there for programs that don't.

The loader prints each step on the UART, so on the board you can see where it stopped. The LEDs
show the step too (0x20 waiting for DDR2, 0x1 waking the card, 0x2 reading, with LED15..8
counting 64 KiB blocks, 0x4 starting, 0x18 waiting on the UART). The first thing it does is read
DDR2 once, after printing `sdboot: waiting for DDR2`: until the MIG has calibrated, that read never
finishes, so a board whose DDR2 never comes up stops on that line (and LED 0x20) instead of
hanging with nothing on the screen.

**Speed.** The card clock is the SoC clock divided by 4: 12.5 MHz at 50 MHz. A 512-byte sector
plus its command, CRC and gaps is about 4,300 bits, so ~0.35 ms. The kernel image is ~1.1 MB
(2,128 sectors, the file system image for the RAM-disk fallback is inside it), so loading takes
under a second on the board.

## 67.3 The card

`os/xv6/mksdimg.py fs.img sd.img --kernel xv6.img` (or `make xv6-board-image`) writes:

| sectors | what |
|---|---|
| 0 | MBR: entry 1 = type 0x7F at 2048, 8192 sectors; entry 2 = type 0xDA right after |
| 2048 ... 10239 | the kernel image (`os/xv6/build/xv6.img`), 4 MiB set aside |
| 10240 ... | xv6's file system (`os/xv6/build/fs.img`, 1000 blocks of 1 KiB) |

Type 0xDA means "non-file-system data", so Windows and Linux leave both partitions alone and
don't offer to format them (Windows may still say the card needs formatting: say no). The
kernel's driver finds its file system by looking for the 0xDA entry, which is why the old
one-partition cards from guide 44 still work.

**Writing it from Windows.** The card image is a raw disk image, so a tool that writes images
sector by sector is needed, not a file copy. balenaEtcher or Win32 Disk Imager both do it: pick
`sd_board.img`, pick the card's drive, write. **Everything on the drive you pick is erased,
with no undo**: check its size before writing, so it is the microSD card and not a USB stick or
another disk. Any card works
(SDSC, SDHC or SDXC; the boot loader and kernel read the address mode from CMD58); only the
first ~6 MB are used.

## 67.4 Testing the board top through its pins

The earlier xv6 tests run on `soc_top`, with the card model inside it and the DDR2 model
preloaded. That tests the chip, but not the board top: its MMCM, its reset synchronizer, the
MIG's user interface, the PHY's clock pin, the card slot's pins, or the boot loader (which has
nothing to do when DDR2 already holds the kernel). So `make xv6-board-test` builds
`sim/xv6_board_tb.sv`: the board top exactly as Vivado gets it, with

- `dv/tb/xilinx_stubs.sv` in place of the MMCM, BUFG, ODDR and IOBUF, and the MIG's stub with
  the DDR2 model behind its user interface, **empty at power-up** like the real chips;
- the **card model** (`sd/model/sd_card.sv`, written from the SD spec in guide 44) on the slot's
  pins, holding a copy of `sd_board.img`, timed by the board's 100 MHz oscillator;

and `sim/tb_xv6_board.cpp` driving everything else at the pins:

- the 100 MHz oscillator (each step is half a period), the CPU reset button (SIGUSR2 presses it);
- the PC's end of the USB-UART (the model runs the UART at 3.125 Mbaud so the console is not the
  slow part; the board uses 115200);
- the **LAN8720A PHY**: in the Nexys A7's RMII mode the PHY takes its 50 MHz from the FPGA, so the
  model does too. On every rising edge of the `ETH_REFCLK` pin it samples TXEN/TXD, then puts the
  next CRS_DV/RXD dibit on the pins for the FPGA to sample on the following edge. Frames go to
  and from a Linux TAP device, so Linux's own `ping` and sockets are on the other end of the
  cable (the same bridge as guide 45, moved to `sim/tb_models.hpp` so both testbenches share it).

`scripts/xv6_board_sim.py` then checks, with the shell over the UART and Linux on the TAP device:

1. the boot loader reads the kernel off the card and starts it; xv6 finds the card's file system
   (at sector 10240, the second partition) and the NIC;
2. the shell steps of `make xv6-test` (files, directories, pipes, fork, `stressfs`), now on the
   card; a file written for later;
3. xv6 sends UDP to Linux and gets the answer (ARP first), Linux pings xv6 (small and 1472-byte
   packets), `udpecho` echoes Linux's datagrams, xv6 pings Linux;
4. the **CPU reset button**: the boot loader runs again and reads the card again, xv6 comes back,
   the file is still there, and Linux can ping it again (the NIC and the PHY's reset line go with
   the SoC's reset; the MIG and DDR2 don't);
5. the card image, read on the PC (`os/xv6/fsck.py`): a clean file system holding the file;
6. a second power-up with **the slot empty**: the boot loader says so and waits on the UART.

It takes about 25 minutes (most of it is xv6 booting twice in a cycle-accurate model) and needs
root for the TAP device.

## 67.5 Size and timing

**Vivado 2023.2** (build of the merged design, 2026-12-29, MIG included): timing met at 50 MHz.

| | Vivado | XC7A100T has |
|---|---|---|
| LUTs | 25,681 | 63,400 |
| flip-flops | 16,621 | 126,800 |
| DSP48 | 49 | 240 |
| block RAM tiles | 57 | 135 |
| setup slack (WNS) | +1.316 ns | |
| hold slack (WHS) | +0.037 ns | |

There is 1.3 ns to spare at 50 MHz; 100 MHz was not tried. Vivado's clock-crossing report on the first build found three things, all fixed before this
build: the Ethernet MDIO input was captured by one flop (now two), the DDR2 controller's reset
went through a gate into the bridge's asynchronous clear (now a single flop), and some
synchronizers lacked the ASYNC_REG mark.

**Open-source estimate** (before Vivado). These come from the open-source flow of guide 31 (`study/timing/xv6/run_xv6_top.sh`: Yosys
plus the calibrated logic-depth estimate), not from Vivado, and the MIG's own ~6k LUTs are not
counted:

| | estimate | XC7A100T has |
|---|---|---|
| LUTs (Yosys counts ~20% high) | 19,512 | 63,400 |
| flip-flops | 12,181 | 126,800 |
| DSP48 | 96 | 240 |
| block RAM (RAMB36 + RAMB18/2) | 43.5 | 135 |
| worst path | ~10.5 ns (ID/EX register -> datapath) | 20 ns at 50 MHz |

The worst paths are the CPU's own (the ID/EX register into the forwarding and branch logic, the
debug module's bus port into slot enables), the same family guides 34, 52 and 64 chipped at; the
card and Ethernet controllers are not near the top. At ~10.5 ns, 100 MHz is unlikely without more
of that work, which is why the default is 50. The estimate plus the MIG's ~6k LUTs lands
close to Vivado's 25.7k; Yosys's DSP count (96 vs 49) is not a useful guide. Build it with

```
vivado -mode batch -source scripts/build.tcl -tclargs -top nexys_a7_xv6_top -prog sdboot
```

## 67.6 Trying it on the board

The short version (the project's PC steps have the details):

1. Build the bitstream with the command above (or `-clk_mhz 100` to try the faster clock).
2. Write `os/xv6/build/sd_board.img` to a microSD card with balenaEtcher or Win32 Disk Imager,
   put it in the Nexys A7's slot (underneath the board).
3. Open a terminal on the board's COM port at **115200** 8N1 (PuTTY, Tera Term), program the
   board (`scripts/program.tcl`). The boot loader's lines, then xv6's, then the `$` prompt.
4. Network: give the PC's Ethernet port the address 192.168.7.1/24, connect it to the board's
   port, wait for the link lights, and `ping 192.168.7.2`. From xv6: `ping 192.168.7.1`,
   `udpsend 192.168.7.1 9000 hello`, `udpecho 7 &` (then send UDP to port 7 from the PC).

## 67.7 Things that can go wrong on real hardware

- **The card does not start** (`the card did not start (step N)`): N is the step that failed
  (2 = CMD0 answered but wrongly, 3 = CMD8, 4 = ACMD41 never ready, 5 = CMD58, 6 = CMD59,
  7 = CMD16). Try another card; some very old or very new cards are fussy in SPI mode.
- **"no card in the slot (or it does not answer)"** with a card in: nothing answered CMD0. The
  board top ignores the card-detect switch by default (`SD_CD_PIN = 0`, its polarity has not been
  seen on hardware), so this is not the switch: check the card is pushed fully in, try another
  card. Once the switch is checked on the board, `SD_CD_PIN = 1` turns it back on.
- **The CPU reset button** restarts the SoC but not the MIG, so DDR2 stays calibrated. The boot
  loader always switches the card's power off for a few ms before starting it, since the card may
  have been in the middle of a command when the button was pressed, and then reads the kernel
  again.
- **Garbage on the terminal**: the wrong baud rate (115200), or a build with another `UART_BAUD`.
- **No ping**: the PC's address (192.168.7.1/24, no gateway needed), the cable, the link lights.
  The PHY only leaves reset when xv6's NIC driver starts it, so the link comes up a second or two
  after the `nic:` line.
- **Timing**: if the 100 MHz build fails timing, use the 50 MHz default.
