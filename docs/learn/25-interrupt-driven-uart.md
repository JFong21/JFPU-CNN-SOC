# 25. An interrupt-driven serial port for the drone

[Guide 24](24-interrupts.md) gave the core interrupts and showed them working in a demo. This
guide puts them to work where they matter: the search-and-rescue payload's link to the flight
controller ([guide 20](20-search-and-rescue-drone.md)). It starts with a measurement, because
"interrupts are better than polling" is only worth believing once you've seen where polling
breaks and by how much.

## 25.1 The problem: a small FIFO and a busy CPU

The flight controller talks to the payload over a serial port (MAVLink 2, 8N1). The UART in
`rtl/sar_io.sv` has a **64-byte receive FIFO**. At 115200 baud a byte takes 87 us to arrive,
so 64 bytes is 5.6 ms of slack: if the firmware doesn't read the FIFO for longer than that,
bytes fall on the floor (the UART sets RX_OVERRUN and drops them).

The old firmware polled. Everything that could take a while had a "drain the FIFO" call in it:

```c
// accel.h: wait for a layer, but keep draining
while (!((st = ACC_STATUS) & STATUS_DONE)) ACCEL_IDLE();   // -> sar_idle() -> mav_poll()
// sar.c: a camera register write takes 0.6 ms
for (...) { cam_wr(...); tick(); mav_rx_drain(); }
// sar.c: sending waits for room in the TX FIFO, draining RX meanwhile
while (MAV_STATUS & UART_TX_FULL) mav_rx_drain();
```

That's the trouble with polling: **every** slow piece of code has to remember to look. Miss
one and you have a gap. How big is the biggest gap? You can't tell by reading the code, so we
measured it.

## 25.2 Measuring it: flood the link in simulation

`make -C dv sar_link` runs the whole detector SoC (core, accelerator, sar_io) on the real
firmware, with cocotb playing the flight controller. `test_link_flood`:

- runs the detector on bench frames **back to back** (switches SW13 and SW11), so the CPU is
  as busy as it ever gets;
- saturates the serial line: positions, heartbeats, motor RPM (each costs the firmware ~2 ms
  of notch planning, guide 23) and commands that each want an ACK (half of them a 66-byte STATUSTEXT too)
  back, with nothing between frames but the stop bit. The simulation runs the link at
  1 Mbaud, close to the 921600 that companion-computer ports often use;
- at the end asks the firmware for its own counters with a new command, `MAV_CMD_USER_4`
  (31013), which answers `SAR link rx 4070 lost 0 ovr 0 txw 0ms`;
- and watches the FIFO from the testbench: the most bytes ever waiting, and the longest any
  byte sat at the head of the FIFO before the CPU took it, with the program counter at the
  moment that wait began.

It runs twice: on `fw/hex/sar.hex` (interrupts) and on `fw/hex/sar_poll.hex`, the same source
built with `-DSAR_POLL`, which is the old polled driver kept just for this comparison.

Results, 40 ms of saturated link (4026 bytes in, 44 commands) during five detector frames:

| | polled (`sar_poll`) | interrupts (`sar`) |
|---|---|---|
| longest a byte waited in the FIFO | **1153 us** | **2.1 us** |
| most bytes waiting | 64 (full) | 1 |
| receive FIFO overruns | 11 | 0 |
| bytes lost | 321 | 0 |
| commands answered | 29 of 44 | 44 of 44 |
| time spent waiting to send | 3 ms | 0 |
| CPU time in the handler | none (it spins instead) | 13.4 %, 107 clocks per interrupt |

The handler's cost is real but small: 13.4 % of the CPU with the line saturated in **both**
directions at 1 Mbaud (5047 interrupts in 40 ms, each about 107 clocks from taking the trap to
`mret`, most of it saving and restoring registers and the bus reads of the UART). At the
board's 115200 baud that is under 2 %. The polled build doesn't spend less: it spins on
status registers instead, and still loses bytes.

The testbench's program counter pointed straight at the culprit in the polled build: address
`0x25fc`, inside `infer()`:

```c
for (uint32_t i = 0; i < FRAME_BYTES / 4; i++) d[i] = rd32(s + i);   // 57,600-byte frame copy
```

14,400 words at ~8 cycles each is **1.15 ms** in which nothing drains the FIFO. Nobody had
put a drain in there because it "obviously" didn't take long. That one loop sets the polled
firmware's limit at

    64 bytes x 10 bits / 1.152 ms = about 555 kbaud

so at today's 115200 the polled driver is fine, with a factor of about 5 to spare, and at
921600 it loses data. You could put a drain in that loop too, and then the next slow loop
would set the limit. With the interrupt, the limit is the handler's latency, about 2 us: the
FIFO never holds more than one byte.

## 25.3 Hardware: interrupt enables, and two devices on one line

Two small RTL changes.

**`rtl/uart.sv` got an IRQ_EN register** at offset 0x08:

| bit | name | interrupt while |
|---|---|---|
| 0 | RX_IE | a received byte waits (RX_VALID) |
| 1 | TX_IE | the transmit FIFO holds at most half its depth |

```systemverilog
assign irq = (irq_en[0] && !rx_empty) || (irq_en[1] && tx_used <= FIFO_DEPTH / 2);
```

Guide 24's rule still holds: the line comes straight from flops (the FIFO pointers and the
enable bits), so the access that acknowledges it drops it on the same clock edge: the read
that pops the last byte, the write that fills the TX FIFO past half, or the IRQ_EN write
itself. The formal harness (`formal/uart`) now proves exactly those three cases
(`p_irq_pop`, `p_irq_off`, `p_irq_fill`), and `formal/mutate.py` checks that a version with a
one-cycle-late line is caught.

The reset value is a parameter. The console UART keeps RX_IE on at reset, so `irqdemo` works
as before; the MAVLink UART resets with both off, so firmware that doesn't know about
interrupts never gets one.

Why "half empty" for TX rather than "empty"? With "empty", the handler runs when the wire has
nothing left to send, and the line goes idle for the handler's latency between every burst.
Interrupting at half empty refills the FIFO while 32 bytes are still going out, so the line
never pauses. (It's the same reason PC serial chips like the 16550 have FIFO trigger levels.)

**The core has one external interrupt input**, so `rtl/soc_fabric.sv` ORs the two:

```systemverilog
assign irq_ext = uart_irq | sar_irq;    // the console UART | the MAVLink UART
```

(Today the OR has more sources and goes through a flop, one cycle later, since guide 64: the
TX "half empty" line is a compare of FIFO pointers, and at 100 MHz that compare plus the
core's trap logic was too long a path.)

That's a poor man's interrupt controller: the handler has to ask each device what it wants.
A real SoC puts a PLIC (platform-level interrupt controller) there, with a priority and an
enable per source and a "claim" register that tells the handler which one fired. With two
sources, reading two status registers is simpler.

## 25.4 Firmware: two rings and a handler

The handler only moves bytes. Parsing MAVLink, answering commands and planning notches stay
in the main loop:

```
 wire --> [64-byte RX FIFO] --irq--> handler --> rxq (1 KB ring) --> main loop: mav_poll()
 wire <-- [64-byte TX FIFO] <--irq-- handler <-- txq (1 KB ring) <-- main loop: mav_putc()
```

Why not parse in the handler? Because a command handler sends replies, touches the payload
release and the voice detector, and takes milliseconds. In a handler that would block every
other interrupt and need everything it touches to be safe against the main loop. Keeping the
handler tiny is the usual rule: grab the data, get out.

```c
__attribute__((interrupt("machine"), aligned(4)))
static void sar_trap(void) {
    uint32_t cause = csr_read(mcause);
    if (cause != (MCAUSE_IRQ | IRQ_EXT)) { ...an exception: see 25.5... }
    rx_take();                                         // RX FIFO -> rxq, until RX_VALID is 0
    uint32_t r = txq_r;
    while (r != txq_w && !(MAV_STATUS & UART_TX_FULL)) MAV_DATA = txq[r++ % TXQ];
    txq_r = r;
    if (r == txq_w) MAV_IRQ_EN = UART_IE_RX;           // nothing left to send: TX interrupt off
}
```

**Ring buffers without locks.** Each ring has one writer per index: for `rxq` the handler
writes `rxq_w` and the main loop writes `rxq_r`; for `txq` it's the other way round. The
indices count up forever (a `uint32_t` wraps after 4 GB), the slot is `index % size`, and
`w - r` is how many bytes are in the ring. A writer stores the byte **before** it moves its
index, so the reader never sees an index that points at a byte not yet written. Both are
`volatile` so the compiler re-reads them every time instead of keeping a copy in a register.
On a single core with in-order memory that's all it takes; a multi-core CPU would also need
memory barriers.

**Turning the TX interrupt on and off.** `mav_putc` puts a byte in `txq` and writes
`MAV_IRQ_EN = RX | TX`. The handler turns TX off once `txq` is empty. They can race (the
handler can run just before `mav_putc`'s write), and that's fine: the worst case is one extra
interrupt that finds the ring empty and turns TX off again. Neither side ever turns off what
the other needs.

**When a ring is full.** If `rxq` is full the handler still reads the FIFO and throws the byte
away, counting it in `mav_lost`. Leaving it in the FIFO would keep the line high, and the CPU
would go straight back into the handler forever (an "interrupt storm"). If `txq` is full,
`mav_putc` waits (counted in `tx_wait`); the handler keeps emptying it meanwhile.

## 25.5 Details that matter

**A handler that calls nothing is cheaper.** `interrupt("machine")` makes gcc save every
register the handler uses. If the handler calls any function, gcc must assume the callee
uses all 16 caller-saved registers and saves them all: 64 bytes of stack and 32 loads and
stores per interrupt. The first draft printed a message on an exception, which was a call,
and the handler saved everything. Now an exception doesn't call `sar_fault()`; it points
`mepc` at it and returns, so `mret` "returns" into the fault routine. The handler saves 10
registers in a 48-byte frame. Look at it with
`riscv64-unknown-elf-objdump -d fw/build/sar.elf`, function `sar_trap`.

**The stack.** An interrupt pushes its frame on whatever stack is running, so it lands on top
of the deepest call path. fw/sar.c's deepest path is 928 bytes (the comment above `rgb_boxes`);
the link keeps 2 KB free, so 48 more bytes are fine. On a smaller RAM this is the thing to check first.

**The console's interrupt is off.** fw/sar.c writes `UART_IRQ_EN = 0` at start: nothing in it
reads the console, so a byte typed on the USB serial port would otherwise make the line stay
high with nobody to drain it.

**Set up before anything can send.** `mav_irq_init()` is the first thing `main()` does. A
command could arrive during the golden self-test and be answered from `ACCEL_IDLE`; with
interrupts not yet on, `mav_putc` would fill `txq` and wait forever for a handler that never
runs.

**Exceptions.** sar.c never uses `ecall`, so any exception is a bug (an illegal instruction
from a bad jump, say). It stops: LED14 on, a message on the simulation console, interrupts
off. The release hook can't be left open, because `rtl/drop_guard.sv` closes it by itself.

## 25.6 What interrupts are *not* for here

The thermal camera and the voice detector are still polled, on purpose. Their results sit
in registers until the next frame replaces them (a thermal frame every 111 ms, a voice frame
every 21 ms), so reading them a few milliseconds late loses nothing. An interrupt helps when
the hardware's buffer is small compared with how long the CPU can be busy, which is the UART's
case and not theirs. And because the core's `wfi` is a nop (guide 24), an interrupt can't save
power here either: the CPU spins in the main loop either way.

## 25.7 How it was verified

| what | where |
|---|---|
| IRQ_EN read/write, reset value, RX and TX interrupts, the line dropping on the acknowledging edge, checked against a model every cycle during random traffic | `make -C dv uart` (test_irq, test_random) |
| the same, proved for all time on a small UART (DIV 4, 4-byte FIFOs); 2 mutants caught | `make -C formal uart`, `python3 formal/mutate.py 2 uart_irq_late uart_tx_irq_full` |
| MAV_IRQ_EN off at reset, the slot's irq follows it | `make -C dv sar` (test_mavlink_uart) |
| the drone firmware on the SoC under a saturated link: nothing lost, every command answered | `make -C dv sar_link` |
| everything the payload did before still works with the new driver | `make -C dv sar_soc` |

Testplan scenarios BASE-34 and SAR-16 (`dv/testplan.yaml`).

## Try it

1. Run `make -C dv sar_link` and read `dv/build/sar_link/link_poll.json`. Add
   `mav_rx_drain()` inside `infer()`'s copy loop for the SAR_POLL build and run it again. What
   is the new longest wait, and where is it now?
2. Set the TX interrupt to fire only when the FIFO is empty (`tx_used == 0` in `uart.sv`).
   Does `txw` change? Watch `mav_txd` in a waveform (`WAVES=1`) for gaps between bytes.
3. Shrink `RXQ` to 64 and run the flood. Where do bytes get lost now, and does the counter
   say so?
4. Make the handler call a function (any non-inline one) and compare the prologue in
   `objdump` before and after.
