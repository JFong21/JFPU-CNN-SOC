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

Everything here is simulated and checked; nothing has been built in Vivado or run on the board
yet (section 66.9). Size and speed figures are open-source **estimates** (guide 31).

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
predictor or timer, block-RAM memories), with `HART_ID` set to its number.

## 66.7 What is proven, and what isn't

**The router's contract**, `formal/router/router_formal.sv`, proven for *any* length of run
(ABC's PDR engine finds the inductive invariant itself) at four positions: a middle router of a
3 x 3 mesh, a corner, an edge, and (15, 9) of a 16 x 16 mesh. The inputs are completely free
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

Since every guarantee is exactly the next router's assumption, routers proven this way can be
wired into a mesh of any size (assume-guarantee reasoning). Then:

- **No corruption, loss or reordering** across the mesh follows from G1-G4 hop by hop.
- **No deadlock** follows from G2 + the cycle-free channel dependency graph (`cdg.py`, every
  mesh up to 16 x 16) + Dally and Seitz.
- **No starvation, and bounded delay**: G5 says a flit waits only for at most 4 packets ahead of
  it at each router, and those are short (<= 65 flits) and go out without gaps; by induction
  along the cycle-free order of the links, every flit gets out in bounded time.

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

**The one assumption.** All of this assumes every tile keeps reading what arrives. If a tile
stops reading, its buffer fills, the network backs up behind it, and eventually other tiles
can't send. Worse, software can deadlock itself even with a perfect network: tile A blocks
sending to B while B blocks sending to A, both receive buffers full, neither reading. This is
*message-dependent* (protocol) deadlock, and no router proof can rule it out; it's the
program's job. The demo avoids it by keeping messages few and small relative to the 512-word
buffers and by always reading before sending more (the heat workers, for example, send their
two edge rows and then read until they have both neighbours' rows, keeping any early row for
the next step). Real systems use separate networks or virtual channels for requests and replies.

**Checked by mutation.** `formal/mutate.py` breaks the router 7 ways (let go of an output
mid-packet, Y-first routing, pop a flit that wasn't taken, overrun a full buffer, don't hold
the winner while waiting, treat body flits as headers, fixed priority instead of round robin).
Each must make a proof fail, so none of them is vacuous.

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
    --   266   266   273
   266   273   273   273
   273   273   273   273
   273   280   280   280

Mandelbrot 64x32, rows handed out one at a time:
 workers     cycles  speedup  same image
  1 alone    1623382     1.00   (reference)
       1     1610102    1.00   yes
       2      808165    2.00   yes
       4      408963    3.96   yes
       8      229562    7.07   yes
      12      147678    10.99   yes
      15      132402    12.26   yes

Heat 16x30, 40 steps, strips swap edges every step:
 workers     cycles  speedup  same result
  1 alone     352593     1.00   (reference)
       2      214540    1.64   yes
       4      166610    2.11   yes
       8      121878    2.89   yes
      15      100542    3.50   yes
```

What it shows:

- **The network is fast; software is slow.** The hardware adds one cycle per router crossed,
  so the farthest tile (6 hops away) costs 10 cycles more per round trip than a neighbour
  (5 more hops each way). The
  ~266 cycles are the two programs writing and polling registers. The steps of 7 are the length
  of the polling loop: a reply that arrives a few cycles later is noticed one loop later.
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

## 66.9 Size, speed, and the board

Open-source estimates (`make -C manycore est`, `study/timing/manycore/`; guide 31 for how far
to trust them):

| | Yosys LUTs | flip-flops | DSP | block RAM |
|---|---|---|---|---|
| one router (middle) | ~780 | ~390 | 0 | 0 |
| one tile (core + memories + NI) | ~3,600 | ~2,100 | 4 | 6 RAMB36 + 1 RAMB18 |
| whole chip, 4 x 4 | ~63,000 | ~38,700 | 64 | 96 RAMB36 + 16 RAMB18 |

The XC7A100T has 63,400 LUTs. Yosys counts about 20% more LUTs than Vivado on this design style
(guide 31), so the real figure may be around 50,000 (~80%): it should fit, but it is the
fullest design in this repo and routing may get hard. If it doesn't fit, a 4 x 3 grid is one
Vivado option away (`-tclargs -h 3`). The worst estimated path is ~11.5 ns, inside one router
(header -> route -> arbiter -> crossbar -> the next router's buffer), so the board top runs
everything at 50 MHz from an MMCM, with room to spare.

`board/nexys_a7_mc_top.sv`: the console on the USB-UART at 1 Mbaud, one LED per tile (lit while
that core works on something: watch the Mandelbrot spread across the board), CPU_RESET starts
over. `scripts/build.tcl` and the XDC are written but have **never been run**.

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
