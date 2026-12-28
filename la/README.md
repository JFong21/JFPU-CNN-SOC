# On-chip logic analyzer

A logic analyzer in RTL that drops into any of the board designs. It records chosen internal
signals around a trigger in block RAM and sends them to a PC over the board's USB-UART, the same
one the design uses. On the PC, `host/la.py` writes a VCD that GTKWave or any VCD viewer opens.
It needs no Vivado ILA and no JTAG software. The learning guide is
[60. An on-chip logic analyzer](../docs/learn/60-logic-analyzer.md).

```
 probe, en ─► la_core (clk_s: 2-stage compare, capture FSM) ─► la_ram (2 clocks) ─► la_link (clk_h) ◄─► UART pins
                     ▲  arm/force/halt toggles, done/trg toggles, static cfg/results  │
                     └────────────────────────────────────────────────────────────────┘
                                         la_rxdelay: the design's receive line, breaks removed ─► design's UART
```

- Triggers: comparators A and B (per-bit value/mask/edge), A, A or B, A then B, the N-th hit,
  an external input, force.
- Pre-trigger ring of 2^AW entries {delta, probes}. With RLE on, an entry is stored only when
  something changes (bits listed in `--ignore` don't count).
- The capture clock (the design's) and the link clock can be unrelated.
- Sharing the UART: `la.py` takes the line with a serial break and gives it back afterwards.
  The design never sees the break, and its own PC program works again once the line is back.
  Close that program first, because only one program can have a COM port open.

## Using it on the console

The handheld console (`gb/`) has it built in with `LA=1`: 64 probes, sampled once per T-cycle
(`ce`), and 4096 entries. Build with `vivado -mode batch -source scripts/build.tcl -tclargs -la 1`
in `gb/`, which writes `gb/build/la/nexys_a7_gb_la.bit`. Then:

```
pip install pyserial
python la/host/la.py --port COM6 info
python la/host/la.py --port COM6 capture -t "cpu_fetch & cpu_addr==0x0040" --pre 1024 -o vblank.vcd
python la/host/la.py --port COM6 capture -t "frame:rise" --count 3 --rle \
       --ignore cpu_addr,cpu_din,cpu_fetch,mce,pix_x,pix_we,ser_v,aud -o frames.vcd
python la/host/la.py --port COM6 capture --ext --timeout 10 -o lockup.vcd   # CPU lock-up
gtkwave vblank.vcd
```

LED8 lights while capturing, LED9 once it has triggered, and LED10 while the analyzer has the
UART. SW15 also gives it the UART.

## Adding it to a design

See guide 60.10. Add the files in `rtl/la.f`. Set `META` to name the probes, LSB first:
`"clk=<Hz> [rate=<samples/s>] sig=name:width,..."`. Put the analyzer between the board's UART
pins and the design's UART (`SHARE=1`), or give it pins of its own (`SHARE=0`). If the capture
clock differs from the link clock, read `constraints/la.xdc`.

## Files

| | |
|---|---|
| `rtl/la.sv` | top: reset synchronizers, `la_core` + `la_ram` + `la_link` |
| `rtl/la_core.sv` | capture side: sample tick, compare pipeline, trigger, RLE, ring writes, the clock-crossing rules |
| `rtl/la_link.sv` | PC side: byte protocol, registers, dump, META, line ownership |
| `rtl/la_rxdelay.sv` | the design's receive line delayed 10 bit times with breaks removed |
| `rtl/la_ram.sv`, `rtl/la_uart.sv` | two-clock ring RAM, 8N1 UART |
| `host/la.py` | PC program and library: serial or simulation transport, trigger expressions, VCD |
| `dv/test_la.py` | tests (`make test`, ~7 min); `dv/la_ref.py` reference model; `dv/tb/` benches and the socket bridge |
| `constraints/la.xdc` | clock-crossing constraints for a two-clock design (not yet run in Vivado) |
| `scripts/est.sh` | open-source size/depth of the analyzer alone |

## Status

Simulation only. All tests pass: 85 random captures at three clock pairings equal the reference
model, UART sharing works, and the console with `LA=1` gives captures equal to its own signals.
Open-source estimate: the analyzer alone (64 probes, 4096 entries) is about 1.7k LUTs (Yosys
counts run about 20% high), 1.35k FFs and 9 RAMB36, with its own paths at 7.7 ns or less.
Not yet done: Vivado, the board, a real serial break through the FTDI chip, and GTKWave on a
board capture.
