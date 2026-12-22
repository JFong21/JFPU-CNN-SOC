# 6. The SoC: bus, address map, peripherals, board

An **SoC** (system on chip) is a CPU plus everything it talks to, on one chip. This
guide covers the parts between the CPU and the pins: the bus that connects
everything, the address map, each peripheral, and the board-level top that adds
clocks, reset and pins.

```
 board/nexys_a7_top.sv  or  board/nexys_a7_det_top.sv   clocks, reset sync, pins
 └── rtl/soc_top.sv                                     the core + the fabric
     ├── ip/riscv-core  rv32i_core                      CPU, IMEM, DMEM
     └── rtl/soc_fabric.sv                              everything below the CPU
         ├── soc_bus        the interconnect + default slave
         ├── gpio           LEDs, switches, buttons, 7-seg, cycle counter
         ├── uart           USB serial to the PC
         ├── image_rom      (digit build)  or  video_eth (BIG: frame RAM + Ethernet MAC)
         ├── accel_top      the CNN accelerator: CSRs + 4 memories
         └── wb_checker     simulation-only bus assertions
```

`soc_fabric` exists as its own module so the testbench can drive the whole SoC
*without* a CPU (`dv/tests/test_fabric.py`).

---

## 6.1 The address map

Every address with top nibble `0x1` is MMIO (see [5. The RV32I core](05-rv32i-core.md)).
The next nibble, `adr[27:24]`, picks the slave (`rtl/soc_pkg.sv`):

| base | slave | window, digit build | window, BIG build | what |
|---|---|---|---|---|
| `0x1000_0000` | GPIO | 4 KB | 4 KB | LEDs, 7-seg, switches, buttons, CYCLES |
| `0x1100_0000` | accel CSRs | 4 KB | 4 KB | descriptor, START, STATUS, SCORE |
| `0x1200_0000` | act buf 0 | 8 KB | 64 KB | activations |
| `0x1300_0000` | act buf 1 | 8 KB | 64 KB | activations |
| `0x1400_0000` | weight buf | 8 KB | 256 KB | packed 64-bit weight words |
| `0x1500_0000` | image ROM / video | 128 KB (78 KB used) | 1 MB | 100 MNIST images / frame RAM + Ethernet |
| `0x1600_0000` | bias RAM | 256 B | 2 KB | int32 biases |
| `0x1700_0000` | UART | 256 B | 256 B | DATA, STATUS |
| `0x1F00_0000` | the core's timer (64 KB) | | | `msip`, `mtimecmp`, `mtime`; inside the core, never on this bus ([24](24-interrupts.md)) |
| anything else in `0x1xxx_xxxx` | default slave | | | reads `0xDEAD_BEEF`, writes dropped |

`fw/soc.h` has the same map as C macros, like `#define ACC_CTRL REG(ACC_BASE + 0x00)`, where
`REG(a)` is `*(volatile uint32_t *)(a)`. **`volatile`** tells the compiler that every
access really happens, in order. Without it, a polling loop like
`while (!(ACC_STATUS & DONE));` could be optimised into an infinite loop that reads once.

## 6.2 `soc_bus.sv`: the interconnect

The bus is small enough to read in a minute:

```systemverilog
hit[i] = (m_adr[27:24] == i) && ((m_adr[23:0] >> WIN_BITS[i]) == 0);   // decode
s_stb  = {N_SLAVES{cyc && stb}} & hit;                                 // one strobe per slave
def_ack <= req && (hit == 0);                                          // default slave
m_ack   = def_ack | (|s_ack);
m_dat_r = (DEADBEEF if def_ack) | OR over i of (s_dat_r[i] if s_ack[i])   // AND-OR mux
```

Some design points:

- **Address decode** is pure logic on the address, with no registers.
- **The address must be inside the window**, not just in the right 16 MB slot. Reading
  `0x1200_2000` on the digit build (one past act buf 0's 8 KB) hits the default slave, so
  a buggy pointer gets `0xDEADBEEF` instead of an aliased copy of something real. That
  makes bugs obvious.
- **AND-OR read mux**: every slave's data is ANDed with its own `ack` and ORed together.
  Since only one slave acks at a time, this needs no registered "who did I select" state.
  Slaves must drive 0 when not acking (`accel_top`'s `csr_dat <= 0` in the `else`).
- **One master, no arbitration.** The accelerator doesn't use this bus. It has its own
  ports into its memories.

`rtl/wb_checker.sv` holds SVAs (SystemVerilog assertions) that stop a simulation if the
protocol is broken, for example an ack without a request or two slaves acking at once.

## 6.3 GPIO (`rtl/gpio.sv`)

| offset | register | |
|---|---|---|
| 0x00 | LEDS | 16 LEDs |
| 0x04 | CYCLES | free-running 32-bit cycle counter, the firmware's stopwatch |
| 0x08 | SEG7 | 8 hex digits, digit 0 = bits 3:0 = rightmost |
| 0x0C | SEG7_BLANK | 1 = that digit off |
| 0x10 | SWITCHES | 16 slide switches, 2-FF synchronized |
| 0x14 | BUTTONS | [4:0] debounced level {D,R,L,U,C}, [12:8] sticky "was pressed" (write 1 to clear) |
| 0x18 | SCRATCH | simulation: writing it ends the run (1 = pass, 0xBAD = fail) |
| 0x1C | CONSOLE | simulation: a byte the testbench prints |

Three hardware ideas live here:

- **Synchronizers.** Switches and buttons change at random times relative to the clock.
  Sampling such a signal directly can leave a flip-flop *metastable* (stuck between 0
  and 1 for a while). Two flip-flops in a row (`sw_s1`, `sw_s2`) give it a full clock
  period to settle.
- **Debouncing.** A mechanical button bounces for a few milliseconds. The debouncer only
  accepts a new level after it has been stable for `DEBOUNCE_CYCLES` (10 ms at 100 MHz).
  Tests shrink that to 4 or 16 cycles through a parameter.
- **Sticky bits.** A button press is latched until firmware clears it, so a short press
  isn't missed while the CPU is busy running a layer.

**The 7-segment display** has 8 digits but only one set of segment pins. The hardware
lights one digit at a time, cycling through all 8 at 1 kHz (`REFRESH_CYCLES`). Your eye
blends them into a steady display. This is called **multiplexing**. Segment and anode
pins are active-low (0 = on) and registered so the pads see clean edges.

## 6.4 UART (`rtl/uart.sv`)

A **UART** sends bytes one bit at a time over a single wire. The Nexys A7's USB port has
an FTDI chip that shows up on the PC as a serial port (COMx), so the UART is how the PC
and board talk.

**8N1** framing, the line idle high:

```
idle ─┐     ┌───┬───┬───┬───┬───┬───┬───┬───┐   ┌── idle
      └─────┘ b0│ b1│ b2│ b3│ b4│ b5│ b6│ b7│stop
      start                                  (1)
       (0)       LSB first
```

At 1 Mbaud each bit is 1 µs, or `DIV = 100` clocks at 100 MHz. A byte takes 10 bits.

The receiver synchronizes `rxd` (2 FF) and waits for the falling edge of the start bit.
It then waits `DIV/2` to land in the **middle** of the bit and samples every `DIV` clocks
after that. Mid-bit sampling tolerates a few percent of baud mismatch between the PC and
the board (the testbench checks ±3%). A missing stop bit is a **framing error**: the byte is
dropped and the receiver waits for the line to go idle.

Both directions have a **64-byte FIFO**, so firmware doesn't have to read each byte the
instant it arrives. If the RX FIFO is full when a byte arrives, the sticky `RX_OVERRUN`
flag is set, and the firmware reports error 3.

| | baud | DIV | 57,600-byte frame |
|---|---|---|---|
| digit build | 1 Mbaud | 100 | (784-byte images: 7.9 ms) |
| detector build | 4 Mbaud | 25 | 144 ms, so about 6 fps |

## 6.5 Image ROM (digit) and video_eth (BIG)

**`image_rom.sv`** holds 100 MNIST test images (78,400 bytes, preloaded from
`mem/images.hex`). Firmware copies an image into act buf 0 to classify it.

**`video_eth.sv`** replaces it in the BIG build, at the same slot:

| offset | | |
|---|---|---|
| 0x00000 | FRAME RAM | 57,600 bytes, planar R, G, B, `pixel >> 1`. Powers up holding a golden test frame |
| 0x80000 | STATUS | [0] FRAME_READY, [1] RX_VALID, [2] TX_BUSY |
| 0x80004 | FRAME_ID | id of the last complete frame |
| 0x80008 | RX_LEN | bytes in the last non-video frame |
| 0x8000C | TX_LEN | write N to send N bytes of TX RAM (FCS and padding added) |
| 0x80010 | PHY | bit-banged MDIO: [0] MDC, [1] out, [2] drive, [3] in, [4] PHY reset released |
| 0x80014 | COUNT | frames with good / bad FCS |
| 0xA0000 | RX RAM | 2 KB: the first bytes of every received frame |
| 0xC0000 | TX RAM | 2 KB: a frame to send |

It contains a small **Ethernet MAC** (media access controller) in hardware:

- **RMII** is the 100 Mbit interface to the LAN8720 PHY chip on the board: 2 data bits
  per 50 MHz clock (`rmii_rxd[1:0]`, `rmii_txd[1:0]`) plus a valid signal (`CRS_DV`, `TX_EN`).
  `eth_rx` assembles dibits into bytes, finds the start-of-frame delimiter, and checks
  the **FCS** (a CRC-32 at the end of every Ethernet frame) bit-serially (`crc8()`).
- **Video packets are recognised in hardware.** `eth_rx` checks the header bytes on the
  fly: IPv4, protocol 17 (UDP), destination port 5005, payload starting `"VF"`. A
  matching packet's pixels go *straight into the frame RAM* at the offset it carries.
  When every byte of one frame id has arrived in packets with a good FCS, it pulses
  FRAME_READY.
- **Everything else** (like ARP) lands in the RX RAM for firmware to handle.
- **`eth_tx`** sends a frame from the TX RAM: preamble, data, padding to the 60-byte
  minimum, FCS, then the interframe gap.

The firmware's part (ARP replies, the UDP reply header) is in
[7. Firmware](07-firmware.md), and the packet formats are in
[8. Host tools and protocols](08-host-tools-and-protocols.md).

**A camera later.** The frame RAM's write port is the only thing the video source
touches. A Pmod camera module would write the same planar bytes into that port and
pulse the same FRAME_READY. Nothing else would change.

## 6.6 The board tops: clocks, reset, pins

### Digit build: `board/nexys_a7_top.sv`

- The 100 MHz oscillator (pin E3) drives the SoC directly (`CLK_MHZ = 100`). Any other
  `CLK_MHZ` inserts an **MMCM**, a clock synthesizer in the FPGA, as a fallback if
  timing doesn't close: `-clk_mhz 50` in `build.tcl`.
- Pins come from `constraints/nexys_a7.xdc`, copied from the Digilent master XDC.

### Detector build: `board/nexys_a7_det_top.sv`

One MMCM makes three clocks from the 100 MHz input (VCO = 1000 MHz):

| output | frequency | used for |
|---|---|---|
| CLKOUT0 / 10 | 100 MHz | the SoC |
| CLKOUT1 / 20 | 50 MHz | the RMII logic (`eth_clk`) |
| CLKOUT2 / 20, +45° | 50 MHz | sent out to the PHY as its reference clock (`ETH_REFCLK`) |

- The 45° phase shift delays the PHY's clock a little, so the PHY's output data lands
  well inside the window where the FPGA samples it.
- The clock is sent out through an **ODDR** (`D1=1, D2=0`), the standard way to forward
  a clock to a pin cleanly.
- The 100 and 50 MHz clocks come from the same MMCM, so they're **related**. Vivado times
  the paths between them, and no asynchronous synchronizers are needed. The crossings in
  `video_eth` use toggle signals that change at most once per frame.
- `IOBUF` makes the MDIO pin bidirectional (the PHY management data line).
- The RMII input flops are forced into the I/O pads (`(* IOB = "TRUE" *)`), so their
  timing is fixed by the silicon. The XDC then marks the RMII pins as false paths, which is
  a documented shortcut (`constraints/nexys_a7_eth.xdc`).

### Reset synchronizer (both tops)

```systemverilog
always_ff @(posedge clk or negedge CPU_RESETN or negedge locked)
    if (!CPU_RESETN || !locked) rst_sr <= '0;
    else                        rst_sr <= {rst_sr[2:0], 1'b1};
assign rst_n = rst_sr[3];
```

The button (or an unlocked MMCM) asserts reset **immediately** (asynchronously). Release
happens **synchronously**, 4 clock edges later, so every flip-flop leaves reset on the
same clean edge. Releasing reset at a random moment can put half the design out of reset
one cycle before the other half.

## Check yourself

1. What does a firmware read of `0x1700_0100` return, and why?
2. Why does `soc_bus` not need to register which slave was selected?
3. Why do buttons go through two flip-flops before anything else looks at them?

<details><summary>Answers</summary>

1. `0xDEAD_BEEF`. It's in the UART's slot, but past its 256-byte window, so the default slave answers.
2. Every slave gates its own read data with its own ack, and only the addressed slave acks,
   so ORing them all together gives the right data.
3. To give a possibly metastable sample a full cycle to resolve before logic uses it.

</details>

Next: [7. Firmware](07-firmware.md).
