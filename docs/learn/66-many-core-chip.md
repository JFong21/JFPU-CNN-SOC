# 66. A many-core chip: 16 RISC-V cores on a network

`manycore/` puts sixteen of our RV32IM cores on the Nexys A7, in a 4 x 4 grid. Each core has
its own memory and talks to the others only by sending packets over an on-chip network: a mesh
of small routers, one per core, each wired to its neighbours. There is no shared memory and no
bus. Tile 0 is the boss: it hands out work, collects results and prints on the UART.

What you'll meet:

- what a network-on-chip is, and why big chips use one instead of a bus
- flits, packets, wormhole switching, and valid/ready links with buffers
- XY routing, and the classic argument (Dally and Seitz) for why it can never deadlock
- a router: input buffers, route computation, round-robin arbitration, a crossbar, in one cycle
- the network interface: how a CPU sends and receives packets through a few registers
- proving a router correct with assume-guarantee reasoning, and what the proof does *not* cover
- measuring parallel speed-up, and why talking costs more than computing

Everything here is simulated and checked. The first version has been built in Vivado (it fits
and meets 50 MHz, section 66.9); nothing has run on the board yet. Size and speed figures marked
"est" are open-source **estimates** (guide 31).

## 66.1 Why a network?

With one or two cores, a shared bus is fine: everyone asks an arbiter, one talks at a time. At
sixteen cores a bus becomes the bottleneck (only one transfer at a time) and its wires get long
(every core drives the same lines across the chip, which is slow). A *network-on-chip* (NoC)
replaces it with many short point-to-point links. A 4 x 4 mesh has 48 links between routers,
and all of them can carry data in the same clock cycle. Real many-core chips (Tilera, Intel's
80-core Polaris, Kalray, Esperanto, most AI accelerators) and even big FPGAs' own hard NoCs work
this way.

```
   (0,0)───(1,0)───(2,0)───(3,0)        each (x,y) is a tile:
     │       │       │       │             ┌──────────────────────┐
   (0,1)───(1,1)───(2,1)───(3,1)           │ RV32IM core          │
     │       │       │       │             │ 8 KiB code, 16 KiB data
   (0,2)───(1,2)───(2,2)───(3,2)           │ network interface ───┼── router
     │       │       │       │             └──────────────────────┘
   (0,3)───(1,3)───(2,3)───(3,3)        tile 0 = (0,0) also has the UART
```

Columns grow to the east, rows to the south. Tile number = y * 4 + x, and that is also the
core's `mhartid`, so every core runs the same program and asks the hardware who it is.

## 66.2 Packets and flits

A *packet* is a message: one header word and up to 64 payload words. The network moves it as
*flits* (flow-control digits), here one 32-bit word plus a `last` bit each, 33 bits.

```
 header  [31:28] dx  [27:24] dy   destination column, row
         [23:20] sx  [19:16] sy   source (filled in by the network interface: software can't lie)
         [15:8]  len              payload words after the header
         [7:0]   tag              software's own (what kind of message this is)
```

A link between two routers is 33 data wires plus `valid` (a flit is on the wires) and `ready`
(the receiver has room). A flit moves on a clock edge where both are high, the same handshake
as AXI-Stream. Every `ready` comes straight from a flop: an input buffer's "not full". So no
combinational path reaches further than from one router into the next, which is what lets the
mesh grow without the clock slowing down.

## 66.3 Wormhole switching

The router doesn't wait for a whole packet before passing it on (that would be *store and
forward*, and need 65 words of buffer per input). As soon as the header arrives it picks an
output, and the packet's flits follow it through like a worm: the head may already be two
routers further on while the tail is still leaving the source. Each input needs only a
**2-flit buffer** (2 is the minimum for full speed with a registered `ready`: one flit can
arrive while the other leaves).

The price: once an output has started sending a packet, it belongs to that packet until the
`last` flit has gone. If it let another packet in halfway, flits of two packets would mix and
the receiver couldn't tell them apart. So a packet *holds* every link from its head to its tail,
and that is exactly what makes deadlock possible.

## 66.4 Deadlock, and why XY routing avoids it

Picture four packets in a square of four routers, each having taken one link and waiting for the
next link, which the next packet holds. Nobody can move, ever:

```
   (0,0) ──A──▶ (1,0)       A holds (0,0)->(1,0) and waits for (1,0)->(1,1), held by B
     ▲             │        B holds (1,0)->(1,1) and waits for (1,1)->(0,1), held by C
     D             B        C holds (1,1)->(0,1) and waits for (0,1)->(0,0), held by D
     │             ▼        D holds (0,1)->(0,0) and waits for (0,0)->(1,0), held by A
   (0,1) ◀──C── (1,1)
```

For this to happen, packets must be able to turn in all four directions around the square.
**XY routing** (dimension-order routing) forbids half the turns: a packet first travels along
its row until it is in the right column, then along the column, then into its tile. It never
turns from a north/south link back onto an east/west one. The rule fits in five lines
(`noc_pkg.sv`, `xy_route`):

```
   dx > x ? east : dx < x ? west : dy > y ? south : dy < y ? north : local
```

Dally and Seitz's theorem (1987): draw a graph whose nodes are the links, with an arrow from
link a to link b if some packet can hold a while waiting for b (the *channel dependency
graph*). If that graph has no cycle, the network can't deadlock: some packet always holds the
"highest" link it needs and can move. With XY routing you can even number the links so that
every packet uses them in increasing order (all east/west links first, sorted along the row,
then the north/south ones), so no cycle is possible. `manycore/formal/cdg.py` builds the graph
from the router's proven rules for every mesh from 1 x 1 to 16 x 16 and checks: no cycle. As a
sanity check, `cdg.py --both` lets a router go either X-first or Y-first, and it immediately
finds the square above.

The same rule also keeps packets **in order** between any two tiles (they always take the same
path, and links are first-in-first-out), and makes routing trivial: no tables, no adaptivity.
The cost is that XY can't steer around a busy link (adaptive routing can, with more care about
deadlock: turn models, virtual channels).

## 66.5 The router (`noc_router.sv`)

```
            in N ─▶[buf]─┐                          ┌─▶ out N
            in E ─▶[buf]─┤   route   arbitrate      ├─▶ out E
            in S ─▶[buf]─┼──▶ (XY) ──▶ (round ──▶ crossbar ─▶ out S
            in W ─▶[buf]─┤            robin, held   ├─▶ out W
   from NI  in L ─▶[buf]─┘            for a packet) └─▶ out L  to NI
```

1. **Buffer.** Each input keeps up to two flits. `mid[i]` remembers whether the input is in the
   middle of a packet; if not, the flit at the front is a header.
2. **Route.** Each header asks for the output `xy_route` gives.
3. **Arbitrate.** An output that nobody holds picks one of the inputs asking for it, round
   robin starting after the last winner, and then *holds*: it takes flits from that input only
   until the `last` flit has gone. The winner is chosen and its header sent in the same cycle
   when the next router has room, so a packet pays one clock per hop. If the next router is
   full, the output still belongs to the winner: what an output offers never changes while it
   waits (the valid/ready rule).
4. **Cross.** The crossbar connects each output to its owner's buffer.

Because XY routing only uses some turns, the crossbar only builds those paths: east and west
outputs are fed by the local port and the opposite side (2 inputs), north and south by
everything but themselves (4), local by everyone (5). Ports on the edge of the mesh aren't
built at all. That made the router 19% smaller (estimate: ~780 Yosys LUTs and ~390 flip-flops
for a middle router) and puts the turn rule into the hardware itself.

## 66.6 The network interface and the tile (`noc_ni.sv`, `mc_tile.sv`)

The core reaches its network interface as memory-mapped registers at `0x1000_0000`:

| offset | name | |
|---|---|---|
| 0x00 | TXDATA | append a payload word (at most 64; a 65th sets TX_ERR and is dropped) |
| 0x04 | SEND | `[31:28] dx [27:24] dy [7:0] tag`: send the header + the words. A destination outside the mesh sets TX_ERR and sends nothing |
| 0x08 | STATUS | `[0]` a word waits, `[1]` still sending, `[2]` TX_ERR (write 1 to clear), `[3]` the next word ends its packet, `[31:16]` words waiting |
| 0x0C | RXDATA | pop the next received word: a header, then its payload |
| 0x10 | ID | width, height, this tile's x, y |
| 0x14 | LED | this tile's LED on the board |

Two design choices matter for the network's guarantees:

- **Packets leave whole.** Words wait in the interface until SEND, then stream out without a
  gap. A packet that holds links never waits for a slow CPU at its tail.
- **Received words wait in 512 words of block RAM.** When that is full, `ready` goes low and the
  network backs up behind it, losing nothing (`fw/nitest.c` floods a tile with 780 words to check).

`fw/mc.h` wraps this in `mc_send(dst, tag, words, n)` and `mc_recv(buf, max)`. The tile is the
same core as everywhere else in this repo (`rv32i_core`, M extension on, no caches, no branch
predictor or timer, block-RAM memories), with `HART_ID` set to its number and `RF_RESET = 0`:
its 31 registers aren't cleared at reset (section 66.9).

## 66.7 What is proven, and what isn't

**The router's contract**, `formal/router/router_formal.sv`, proven for *any* length of run
(ABC's PDR engine finds the inductive invariant itself) at every kind of position. What a router
builds depends only on which of its four links exist, and each of x and y can be: alone (a
1-wide mesh), the low edge, the middle, or the high edge. That makes 16 kinds (the middle, four
corners, four edges, the three positions of a 1 x 3 column and of a 3 x 1 row, and a 1 x 1
mesh), and all 16 are proven, plus (15, 9) and (15, 15) of a 16 x 16 mesh, where the 4-bit
coordinate compares are at their limit. (XY routing is not symmetric under swapping x and y,
so one corner and one edge would not stand for the others.) The inputs are completely free
except for what a neighbour guarantees (assumptions):

- E1 valid/ready: a flit that wasn't taken is offered again, unchanged
- E2 links off the mesh carry nothing
- E3 a header only arrives from the side XY routing sends it from (e.g. from the west only if
  its column is at or east of this one), and names a node of the mesh

and the outputs must keep the router's side of the deal (assertions):

- G1 every flit that leaves is the oldest one still inside from its input, bit for bit: nothing
  lost, doubled, reordered or corrupted (a "shadow queue" per input in the harness)
- G2 a header leaves only by the XY port: the turn rule, E3 for the next router, nothing ever
  leaves the mesh
- G3 wormhole: between a header and its `last` flit an output carries only that packet's flits
- G4 valid/ready on the outputs (E1 for the next router)
- G5 no idling (an output with something to send offers it) and fairness (a waiting header goes
  out after at most 4 headers from other inputs; a cover shows 4 really happens)

**The network interface's side**, `formal/ni/ni_formal.sv`: the routers' local inputs assume
things too, and it's the network interface that has to keep them. Proven for any length of run
on the real `noc_ni` (and its receive FIFO), against a completely free CPU (any register access
at any time, only holding a stalled request) and a free network:

- N1 valid/ready on what it injects (E1 for the router)
- N2 every header names a node of the mesh with this tile as its source, and len = the words
  appended; a SEND outside the mesh sends nothing (E3)
- N3 the packet is exactly the words appended, in order, unchanged, `last` on its final flit only
- N4 no gaps: once the header has gone, the rest follows every cycle the router takes it
- N5 the receive buffer is a FIFO: a chosen (symbolic) flit from the network is what RXDATA
  returns after exactly the flits that came before it; none lost or doubled, even when full

Since every guarantee is exactly the next router's assumption, routers proven this way can be
wired into a mesh of any size (assume-guarantee reasoning). That composition step is argued on
paper here, not checked by a tool. Then:

- **No corruption, loss or reordering** from one network interface to another follows from
  N1-N5 at both ends and G1-G4 hop by hop. What is *not* in any proof: the CPU, and the tile's
  bus decode between them and the interface (those are tested, `fw/nitest.c` and the demo).
- **No deadlock** follows from G2 + the cycle-free channel dependency graph (`cdg.py`, every
  mesh up to 16 x 16) + Dally and Seitz.
- **No starvation, and bounded delay**: G5 says a flit waits only for at most 4 packets ahead of
  it at each router, and those are short (<= 65 flits) and go out without gaps (N4); by induction
  along the cycle-free order of the links, every flit gets out in bounded time, as long as every
  receive buffer keeps being emptied (below). This liveness step is an argument built on proven
  safety properties; no tool proves "eventually" here.

A trick in the harness worth knowing: to see which input a flit came from, the environment
writes the input's number into data bits the router never looks at (header bits 7:5, body bits
31:29). That loses nothing because the router's decisions depend only on `valid`, `ready`,
`last` and header bits 31:24 (*data independence*); all other bits stay free.

**Directly on whole meshes** (`formal/mesh/`), with no reasoning in between: the real
`noc_mesh` against free stand-ins for the network interfaces, checking that packets arrive at
their node whole and alone and that any chosen flit arrives unchanged, in order, after exactly
the flits sent before it on its pair. This is only a *bounded* check: 10 cycles on 2 x 2, 7 on
3 x 3. The solver slows down about 4x for every extra cycle, and an unbounded proof of the
whole mesh didn't converge in half an hour. It is a cross-check, not the argument.

**The one assumption.** All of this assumes every tile keeps reading what arrives. Nothing in
the hardware enforces it. If a tile stops reading, its buffer fills, the network backs up behind
it, and eventually other tiles can't send. Worse, software can deadlock itself even with a
perfect network: tile A blocks sending to B while B blocks sending to A, both receive buffers
full, neither reading. This is *message-dependent* (protocol) deadlock, and no router proof can
rule it out; it's the program's job. Two ways the demo keeps its side:

- A receive buffer that fills up is fine as long as its tile isn't stuck. In the Mandelbrot run
  with 15 workers, 30 replies of 18 words (540) can be due at the boss, more than its 513 words
  of buffer, so a few can wait in the mesh. The boss still never gets stuck: it is at (0,0), so
  everything it sends goes east and south while every reply comes west and north (XY routing),
  on different links and buffers, and each worker has at most two small requests waiting.
- Every message must be expected. The review of this chip found a real hang here: the boss
  hands out the heat strips one after another, so worker 2 can get its first edge row from
  worker 1 *before* its own "start" message. The worker loop dropped that row as unknown, and
  worker 2 then waited for it forever. With the boss's usual timing it never happened; a pause
  of a few hundred cycles between hand-outs (`demo_gap`, `dv/test_demo.py::test_demo_gap`)
  hung the 8-worker run every time. The worker loop now keeps such early rows for the strip.
  Timing that happens to work is not a protocol.

Real systems use separate networks or virtual channels for requests and replies, and protocols
where every message has a known place to go.

**Checked by mutation.** `formal/mutate.py` breaks the router 7 ways (let go of an output
mid-packet, Y-first routing, pop a flit that wasn't taken, overrun a full buffer, don't hold
the winner while waiting, treat body flits as headers, fixed priority instead of round robin)
and the network interface 6 ways (`last` one word early, a destination one past the edge, a flit
counted as sent without ready, len one short, the receive FIFO overrun, its output register
refilled while full). Each must make a proof fail, so none of them is vacuous.

**Random traffic.** `dv/test_noc.py` drives whole meshes (1 x 1 to 8 x 8) with random packets
from every node under six patterns (uniform, transpose, hotspot, bit complement, neighbour,
everyone-to-one), loads up to every source sending all the time into slow sinks, and sources
that pause mid-packet, with a scoreboard checking every flit; then the sources stop and every
packet must arrive.

## 66.8 Running programs: speed-up

```
make -C manycore run              # the demo on the 4 x 4 chip (~1.5 min in Verilator)
make -C manycore W=2 H=2 run      # any grid
make -C manycore demo-test test   # the chip and network tests
make -C manycore/formal           # the proofs
```

`fw/demo.c` prints, on the simulated 4 x 4 chip:

```
round trip to each tile, clock cycles (boss at top left):
    --   273   273   280
   273   273   280   280
   273   280   280   280
   280   280   280   280

Mandelbrot 64x32, rows handed out one at a time:
 workers     cycles  speedup  same image
  1 alone    1623382     1.00   (reference)
       1     1610326    1.00   yes
       2      808270    2.00   yes
       4      409019    3.96   yes
       8      229590    7.07   yes
      12      147692    10.99   yes
      15      132430    12.25   yes

Heat 16x30, 40 steps, strips swap edges every step:
 workers     cycles  speedup  same result
  1 alone     352605     1.00   (reference)
       1      353100    0.99   yes
       2      214564    1.64   yes
       4      166630    2.11   yes
       8      121918    2.89   yes
      12      110575    3.18   yes
      15      100617    3.50   yes
```

What it shows:

- **The network is fast; software is slow.** The hardware adds one cycle per router crossed,
  so the farthest tile (6 hops away) costs 10 cycles more per round trip than a neighbour
  (5 more hops each way). The ~273 cycles are the two programs writing and polling registers,
  and the steps of 7 are the length of the polling loop: a reply that arrives a few cycles
  later is noticed one loop later, so 10 cycles show up as one or two steps.
- **Mandelbrot scales almost perfectly**: each row is independent, a row's work is far bigger
  than its 18-word message, and handing rows out one at a time balances the load (rows near the
  middle of the picture take much longer). With 15 workers it reaches 12.3x, not 15x, because
  32 rows don't divide well among 15 workers: at the end some finish a third row while others
  wait (Amdahl in miniature).
- **Heat scales badly**: every step, each strip needs its neighbours' edge rows before it can
  go on. With 15 workers a strip is two rows, so a worker spends more time sending and receiving
  32 words than computing 28 cells, and everyone waits for the slowest neighbour each step. This
  is the classic surface-to-volume problem of parallel computing: bigger grids per worker would
  scale better. Both programs check every result against the boss's own single-core run, and
  `dv/test_demo.py` checks those against a Python model (`model/mc_model.py`).
- **The baseline is fair**: "1 alone" is the same core, clock, memories and compiled function
  running on the boss with no messages at all, timed the same way (`mcycle` on tile 0). The
  Mandelbrot runs include unpacking results into the picture (the boss does that alone too);
  the heat runs leave out collecting the result rows afterwards, which the boss alone doesn't
  need, so heat's speed-up is the computation only.

## 66.9 Size, speed, and the board

Open-source estimates (`make -C manycore est`, `study/timing/manycore/`; guide 31 for how far
to trust them). "LUTs" includes the LUTs used as RAM:

| | Yosys LUTs | flip-flops | DSP | block RAM |
|---|---|---|---|---|
| one router (middle) | ~780 | ~390 | 0 | 0 |
| one tile (core + memories + NI) | ~3,000 | ~1,300 | 4 | 6 RAMB36 + 1 RAMB18 |
| whole chip, 4 x 4 | ~47,800 | ~22,200 | 64 | 96 RAMB36 + 16 RAMB18 |

The first version was ~63,500 LUTs and ~38,600 flip-flops, and the XC7A100T has 63,400 LUTs.
Yosys counts more LUTs than Vivado, but by how much depends on the design: in this repo Vivado
came out 0.79x of the Yosys count on the core and on the FPGA-in-the-FPGA (guide 63) and 0.93x
on the gzip compressor (guide 65). So the first version would have been 50,000 to 59,000 real
LUTs, 79% to 93% of the part: maybe fitting, likely hard to route.

The biggest single block was the core's register file: 31 x 32 flip-flops with two 31-to-1 read
muxes, about 1,200 LUTs and 990 flip-flops in every tile, because every register was cleared at
reset, and a memory with a reset can't be built from LUT RAM. The RISC-V spec doesn't require
that reset (crt0 sets sp and gp, and compiled code never reads a register it hasn't written), so
the core has an `RF_RESET` parameter, and the tiles set it to 0: the registers become 32 x 32
LUT RAM (a few dozen LUTs). In Yosys that took ~1,100 LUTs and ~990 flip-flops out of every
tile. The demo test runs the chip with every uninitialised flop and memory random to check
nothing relied on zeros. **At first Vivado did not follow** (table below): with the reset
chosen inside the register file's clocked process, Vivado still built it from flip-flops, so
the Yosys figure was no prediction of the Vivado size (the blind spot in guide 31, the other
way round). The core now picks reset or no reset with a generate branch, so the RAM version's
process has no reset in it at all, and Vivado builds each register file as RAM32M (two copies,
one per read port). That took ~8,700 LUTs and ~15,900 flip-flops off the chip. If space gets
tight, a 4 x 3 grid is one Vivado option away (`-tclargs -h 3`). The worst estimated path
is ~11.4 ns, inside one router (header -> route -> arbiter -> crossbar -> the next router's
buffer), so the board top runs everything at 50 MHz from an MMCM, with room to spare.

**Vivado 2023.2, after placement and routing:**

| | LUTs | flip-flops | DSP | block RAM | slices | 50 MHz |
|---|---|---|---|---|---|---|
| whole chip, first version (33c64c3) | 53,475 (84%) | 33,904 | 64 | 104 | 97.4% | met: WNS +5.045 ns, WHS +0.024 ns |
| whole chip, `RF_RESET=0` written in the process (7335416) | 53,486 (84%) | 33,904 | 64 | 104 | 96.6% | met: WNS +5.908 ns, WHS +0.036 ns |
| **whole chip, register files as RAM (c45fd38)** | **44,798 (70.7%)**, 2,968 as RAM | **18,023** | 64 | 94 | **80.1%** | met: WNS +5.994 ns, WHS +0.026 ns |
| one tile (first version) | ~3,000 | | 4 | | | |
| the mesh (16 routers) | ~6,600 | | 0 | 0 | | |

No critical warnings in any of them. The first two are the same size because the register
files were still flip-flops (33,904 in both); slices ~97% occupied meant that version filled the
part. The third has the register files in RAM and leaves a fifth of the slices free. The current
chip's 44,798 LUTs are 0.94x the ~47,800 Yosys estimate, close to the gzip compressor's 0.93x.
For the first version: there is
almost no room to grow it. Compared with the estimate for the same commit (~63,100 Yosys LUTs,
38,700 flip-flops), Vivado came out at 0.85x the LUTs and 0.88x the flip-flops, inside the
0.79-0.93x range above. Worst path: +5.045 ns of slack on a 20 ns clock means the slowest path
takes about 15 ns once routed, slower than the ~11.5 ns estimate (which leaves out most
routing delay), but with room to spare at 50 MHz.

`board/nexys_a7_mc_top.sv`: the console on the USB-UART at 1 Mbaud, one LED per tile (lit while
that core works on something: watch the Mandelbrot spread across the board), CPU_RESET starts
over. `scripts/build.tcl` and the XDC built the table above; the board itself hasn't run the demo yet.

## 66.10 Things to try

- Give the boss a smarter hand-out: half rows, or more rows in flight per worker, and watch the
  15-worker Mandelbrot number move.
- Make the heat grid taller (the tiles have 16 KiB of data) and find where it starts scaling.
- Add a hardware barrier (a wire-OR across tiles), and compare it with a software barrier made
  of messages.
- Try `DEPTH=4` buffers in `mc_soc`, and see what it does to the heat demo and to the size.
- Write a ring all-reduce (each tile adds a number from its left neighbour and passes it on) and
  measure it against everyone sending to tile 0.
- Read Dally and Towles, *Principles and Practices of Interconnection Networks*, chapters 14
  (deadlock) and 16 (router architecture): this router is the simplest one there.
