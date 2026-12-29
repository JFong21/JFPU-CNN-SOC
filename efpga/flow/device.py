"""The fabric's architecture: one place that says what the hardware is.

Everything else (the flow, the bitstream simulator, the RTL's bit order, the board pin map) is
written against this file. The RTL (efpga/rtl/ef_tile.sv) builds the same muxes in the same
order; a test loads flow bitstreams into the RTL and compares it with this model.

The fabric is a grid of NX x NY tiles. Each tile has N basic logic elements (BLEs): a K=4 input
look-up table and a flip-flop. Tiles talk through unidirectional length-1 wires: every tile
drives W wires out of each of its four sides, and every one of those wires is the output of a
mux in the tile that drives it. Wires that would arrive from outside the grid come from input
pads instead, and wires that leave the grid go to output pads.

    side numbers: 0 = north (y+1), 1 = east (x+1), 2 = south (y-1), 3 = west (x-1)

Configuration bits of one tile, in chain order (bit 0 first):
    for each BLE k:      LUT table bits 0..15, ff_en, ff_init           (18 bits)
    for each BLE k, input j:   input mux select, SI bits LSB first       (N*K*SI bits)
    for each side d, track t:  output wire mux select, SO bits LSB first (4*W*SO bits)
Tiles are chained in order y*NX + x. After the last tile come NPAD output-enable bits, one per
pad (pad p at NX*NY*tile_bits + p): an output pad whose bit is 0 is not driven, and the board
top holds that pin at its idle level (LED off, display segment off), as a real FPGA leaves an
unused pin floating with a pull resistor. Bit b of the whole chain is bit b of the bitstream
payload (bytes LSB first).

Input mux sources of BLE input (k, j), select value s:
    0                      constant 0
    1 + s*W + u            the wire arriving from side s, track u      (s = 0..3)
    1 + 4*W + k'           the tile's own BLE k' output
Output wire mux sources of the wire leaving side d, track t:
    0                      constant 0
    1 + i*W + u            the wire arriving from side (d+1+i) % 4, track u   (i = 0..2: no U-turns)
    1 + 3*W + k'           the tile's own BLE k' output
Select values past the last source read constant 0.
"""
from dataclasses import dataclass, field
import math

DX = (0, 1, 0, -1)
DY = (1, 0, -1, 0)
SIDE = 'NESW'


def opp(s):
    return (s + 2) % 4


@dataclass(frozen=True)
class Delays:
    """Delays in ns per element of the fabric as Vivado 2023.2 builds it in an Artix-7 -1, used by
    sta.py to pick the loader's clock divider.

    Fitted to Vivado's post-route timing of the six examples (scripts/fabric_sta.tcl, the
    bitstream as case analysis on the routed board, slow corner; 30 endpoints, the 5 slowest of
    each design): wire 4.03 and ipin + lut 4.68 ns by least squares. The open-source estimate
    (scripts/est.sh) had wire 2.4: a hop between tiles is a long net on the real die (the 64
    tiles spread over most of it) plus a mux of LUT6 + MUXF7, not one short element. With these
    numbers the slowest endpoints of the six designs are 0.90x to 1.14x the estimate, so the
    estimate is a fit, not a bound: sta.py multiplies it by Device.margin (1.25) before rounding
    up to whole host clocks. flow/calibrate.py refits from new fabric_sta.tcl results.
    """
    pad_in: float = 0.8      # input register (clock enabled with the fabric) to the edge tile
    wire: float = 4.1        # one output wire mux (23:1) and the net to the next tile
    ipin: float = 2.5        # a BLE input mux (29:1)
    lut: float = 2.2         # the LUT (16:1 mux of its table bits) and the FF/LUT output select
    clk_q: float = 0.5       # fabric flop clock to output
    setup: float = 0.3
    pad_out: float = 0.5


@dataclass(frozen=True)
class Device:
    NX: int = 8
    NY: int = 8
    W: int = 6
    N: int = 4
    K: int = 4
    delays: Delays = field(default_factory=Delays)
    host_mhz: float = 100.0
    div_min: int = 4         # the loader refuses a faster fabric clock (ef_loader DIV_MIN)
    margin: float = 1.25     # divider covers the estimated period x this (see Delays)
    settle: int = 1024       # host clocks after ghigh falls or a restart before the first fabric
                             # clock (ef_loader SETTLE): paths from ghigh get settle + div

    # ---- sizes
    @property
    def MI(self):  # input mux sources
        return 1 + 4 * self.W + self.N

    @property
    def MO(self):  # output wire mux sources
        return 1 + 3 * self.W + self.N

    @property
    def SI(self):
        return max(1, math.ceil(math.log2(self.MI)))

    @property
    def SO(self):
        return max(1, math.ceil(math.log2(self.MO)))

    @property
    def ble_bits(self):
        return (1 << self.K) + 2

    @property
    def tile_bits(self):
        return self.N * self.ble_bits + self.N * self.K * self.SI + 4 * self.W * self.SO

    @property
    def nbits(self):
        return self.NX * self.NY * self.tile_bits + self.npad

    def off_pad(self, p):
        return self.NX * self.NY * self.tile_bits + p

    def __post_init__(self):
        assert self.K == 4, 'the LUT table layout assumes 4-input LUTs'
        assert self.nbits % 8 == 0, 'the loader shifts whole bytes'

    @property
    def npad(self):
        return 2 * (self.NX + self.NY) * self.W

    def tile_index(self, x, y):
        return y * self.NX + x

    # ---- bit offsets within the chain
    def off_ble(self, x, y, k):
        """Offset of BLE k's LUT bit 0; ff_en at +16, ff_init at +17."""
        return self.tile_index(x, y) * self.tile_bits + k * self.ble_bits

    def off_imux(self, x, y, k, j):
        return self.tile_index(x, y) * self.tile_bits + self.N * self.ble_bits + (k * self.K + j) * self.SI

    def off_omux(self, x, y, d, t):
        return (self.tile_index(x, y) * self.tile_bits + self.N * self.ble_bits + self.N * self.K * self.SI
                + (d * self.W + t) * self.SO)

    # ---- pads
    # Pad p sits on one edge of the grid at one tile and one track. Pads are numbered side by side,
    # in the side numbering's order (N, E, S, W), each side along its tiles (x or y from 0) then tracks.
    # Its input drives the wire arriving at that tile from outside; its output is the wire the tile
    # sends outward.
    def pad_loc(self, p):
        """-> (side, x, y, t): the edge tile and track of pad p; side is the grid edge it sits on."""
        W = self.W
        for s in range(4):
            n = self.NX if s in (0, 2) else self.NY
            if p < n * W:
                i, t = divmod(p, W)
                if s == 0:
                    return s, i, self.NY - 1, t
                if s == 1:
                    return s, self.NX - 1, i, t
                if s == 2:
                    return s, i, 0, t
                return s, 0, i, t
            p -= n * W
        raise ValueError('no such pad')

    def pad_at(self, s, x, y, t):
        W = self.W
        base = 0
        for s2 in range(s):
            base += (self.NX if s2 in (0, 2) else self.NY) * W
        i = x if s in (0, 2) else y
        return base + i * W + t

    def arriving(self, x, y, s, u):
        """What drives the wire arriving at tile (x,y) from side s, track u:
        ('wire', x2, y2, d, u) for the neighbour's output wire, or ('pad', p)."""
        x2, y2 = x + DX[s], y + DY[s]
        if 0 <= x2 < self.NX and 0 <= y2 < self.NY:
            return ('wire', x2, y2, opp(s), u)
        return ('pad', self.pad_at(s, x, y, u))

    def omux_sources(self, x, y, d):
        """Sources of any output wire leaving side d (index 0 = const 0)."""
        src = [('const',)]
        for i in range(3):
            s = (d + 1 + i) % 4
            for u in range(self.W):
                src.append(self.arriving(x, y, s, u))
        for k in range(self.N):
            src.append(('ble', x, y, k))
        return src

    def imux_sources(self, x, y):
        src = [('const',)]
        for s in range(4):
            for u in range(self.W):
                src.append(self.arriving(x, y, s, u))
        for k in range(self.N):
            src.append(('ble', x, y, k))
        return src

    def describe(self):
        return (f'{self.NX}x{self.NY} tiles, {self.N} BLEs of LUT{self.K}+FF per tile '
                f'({self.NX * self.NY * self.N} BLEs), {self.W} wires per tile side, '
                f'{self.npad} pads, {self.nbits} configuration bits')


# ---- the Nexys A7 "package": which board pin sits on which pad.
# Switches and buttons come in on the west and north edges, LEDs leave on the east, the
# 7-segment display on the south. The board top (efpga/board/nexys_a7_ef_top.sv) wires the same
# pins to the same pad numbers; the board test checks it.
def board_pins(dev=Device()):
    pins = {}
    for i in range(16):                      # SW0..15: west edge, two per row, tracks 0,1
        pins[f'SW{i}'] = ('in', dev.pad_at(3, 0, i // 2, i % 2))
    for i, b in enumerate(['BTNC', 'BTNU', 'BTNL', 'BTNR', 'BTND']):   # north edge, track 0
        pins[b] = ('in', dev.pad_at(0, i + 1, dev.NY - 1, 0))
    for i in range(16):                      # LED0..15: east edge, two per row
        pins[f'LED{i}'] = ('out', dev.pad_at(1, dev.NX - 1, i // 2, i % 2))
    for i in range(8):                       # AN0..7 (active low): south edge, track 0
        pins[f'AN{i}'] = ('out', dev.pad_at(2, i, 0, 0))
    for i, c in enumerate(['CA', 'CB', 'CC', 'CD', 'CE', 'CF', 'CG', 'DP']):  # south edge, track 1
        pins[c] = ('out', dev.pad_at(2, i, 0, 1))
    return pins


def pad_names(dev=Device()):
    """pad number -> board pin name (pads with no pin are left out)."""
    return {p: n for n, (_, p) in board_pins(dev).items()}
