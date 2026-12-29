"""Tests of the FPGA-in-an-FPGA (efpga/, docs/learn/63-fpga-in-an-fpga.md).

    make -C efpga test         (pytest -q dv/test_ef.py)

The reference for every design is its own Verilog, simulated by Icarus Verilog. The flow's
bitstream must make
  - the fabric model (flow/fabsim.py, which only knows device.py's bit layout),
  - the RTL fabric (rtl/ef_fabric.sv, Verilator, the chain loaded directly), and
  - the whole board top (board/nexys_a7_ef_top.sv) loaded over the UART and driven from its pins
behave exactly like the Verilog, output for output, cycle for cycle.
"""
import os
import struct
import subprocess
import sys
import zlib

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
EF = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(EF, 'flow'))
sys.path.insert(0, HERE)

import efflow                       # noqa: E402
import efcheck                      # noqa: E402
import randdesign                   # noqa: E402
import bitstream                    # noqa: E402
from device import Device, board_pins   # noqa: E402
from synth import FlowError         # noqa: E402
from place import read_pins         # noqa: E402

EX = os.path.join(EF, 'examples')
VFLAGS = ['--binary', '--timing', '-Wno-fatal', '-Wno-UNOPTFLAT', '-j', '4']
RTL = [os.path.join(EF, 'rtl', f) for f in ('ef_tile.sv', 'ef_fabric.sv')]

# example -> (test parameters, input hold probabilities for the random stimulus)
EXAMPLES = {
    'blinky':   ({'WIDTH': 10}, {'pause': 0.995, 'clear': 0.9995}),
    'adder':    (None, None),
    'knight':   (None, {'hold': 0.99, 'speed[1]': 1, 'speed[2]': 1, 'speed[3]': 1}),
    'hexcount': ({'AUTO': 6, 'REFRESH': 4}, {'up': 0.9, 'down': 0.9, 'clear': 0.995, 'run': 0.999}),
    'lock':     (None, {'enter': 0.7, 'reset': 0.995}),
    'mult':     (None, None),
}


@pytest.fixture(scope='session')
def work(tmp_path_factory):
    return str(tmp_path_factory.mktemp('ef'))


def build(top, srcs, work, name):
    d = os.path.join(work, name)
    exe = os.path.join(d, name)
    if not os.path.exists(exe):
        subprocess.run(['verilator'] + VFLAGS + ['--top-module', top, '-Mdir', d, '-o', name] + srcs,
                       check=True, capture_output=True)
    return exe


@pytest.fixture(scope='session')
def fabric_exe(work):
    return build('ef_fabric_tb', RTL + [os.path.join(HERE, 'tb', 'ef_fabric_tb.sv')], work, 'vfab')


@pytest.fixture(scope='session')
def board_exe(work):
    srcs = [os.path.join(EF, '..', 'la', 'rtl', 'la_uart.sv'), os.path.join(EF, 'rtl', 'ef_loader.sv')] + RTL + \
           [os.path.join(EF, 'board', 'nexys_a7_ef_top.sv'), os.path.join(HERE, 'tb', 'ef_board_tb.sv')]
    return build('ef_board_tb', srcs, work, 'vbrd')


_flow_cache = {}


def flow(name, work, **kw):
    key = (name, tuple(sorted(kw.items())))
    if key not in _flow_cache:
        params, _ = EXAMPLES[name]
        d = os.path.join(work, name)
        os.makedirs(d, exist_ok=True)
        _flow_cache[key] = efflow.run([os.path.join(EX, f'{name}.v')], name, os.path.join(EX, f'{name}.pins'),
                                      out=os.path.join(d, f'{name}.jfb'), quiet=True, params=params, **kw)
    return _flow_cache[key]


# ---------------------------------------------------------------- the flow, on the fabric model
@pytest.mark.parametrize('name', list(EXAMPLES))
def test_example_model(name, work):
    r = flow(name, work)
    v = efcheck.random_vectors(r.netlist, 2000, seed=7, hold=EXAMPLES[name][1])
    ref = efcheck.ref_trace([os.path.join(EX, f'{name}.v')], r.netlist, v, os.path.join(work, name))
    assert sum(1 for i in range(1, len(ref)) if ref[i] != ref[i - 1]) > 5, 'stimulus too weak'
    efcheck.compare(ref, efcheck.fab_trace(r, v), 'fabric model')


# ---------------------------------------------------------------- the same bitstreams on the RTL
@pytest.mark.parametrize('name', list(EXAMPLES))
def test_example_rtl(name, work, fabric_exe):
    r = flow(name, work)
    v = efcheck.random_vectors(r.netlist, 2000, seed=8, hold=EXAMPLES[name][1])
    wd = os.path.join(work, name)
    ref = efcheck.ref_trace([os.path.join(EX, f'{name}.v')], r.netlist, v, wd)
    efcheck.compare(ref, efcheck.rtl_trace(r, v, fabric_exe, wd, readback=True), 'RTL fabric')


# ---------------------------------------------------------------- random designs (a fuzzer)
def _random(seed, work, size):
    d = os.path.join(work, f'rnd{size}_{seed}')
    os.makedirs(d, exist_ok=True)
    g = randdesign.Gen(seed, **({} if size == 'small' else dict(n_regs=14, n_wires=24, depth=4)))
    src = os.path.join(d, 'rnd.v')
    with open(src, 'w') as f:
        f.write(g.module())
    r = efflow.run([src], 'rnd', randdesign.PINS, quiet=True, workdir=d, seed=seed, effort=0.5)
    v = efcheck.random_vectors(r.netlist, 300, seed=seed)
    return r, v, efcheck.ref_trace([src], r.netlist, v, d), d


@pytest.mark.parametrize('seed', range(40))
def test_random_small(seed, work):
    r, v, ref, _ = _random(seed, work, 'small')
    efcheck.compare(ref, efcheck.fab_trace(r, v), f'fabric model (seed {seed})')


@pytest.mark.parametrize('seed', range(100, 112))
def test_random_big(seed, work, fabric_exe):
    r, v, ref, d = _random(seed, work, 'big')
    efcheck.compare(ref, efcheck.fab_trace(r, v), f'fabric model (seed {seed})')
    efcheck.compare(ref, efcheck.rtl_trace(r, v, fabric_exe, d), f'RTL fabric (seed {seed})')


# ---------------------------------------------------------------- what the flow must refuse
def _flow_text(work, name, src, pins, dev=None):
    d = os.path.join(work, 'err_' + name)
    os.makedirs(d, exist_ok=True)
    f = os.path.join(d, f'{name}.v')
    with open(f, 'w') as fh:
        fh.write(src)
    top = src.split('module', 1)[1].split()[0].split('(')[0]
    return efflow.run([f], top, pins, quiet=True, workdir=d, dev=dev)


def test_flow_errors(work):
    cases = [
        ('too big', 'module big(input [15:0] sw, output [15:0] led); assign led = sw[7:0] * sw[15:8] * sw[11:4]; endmodule',
         ''.join(f'set_io sw[{i}] SW{i}\nset_io led[{i}] LED{i}\n' for i in range(16)), None, 'BLEs, the fabric has 256'),
        ('no pin', 'module np(input a, output y); assign y = ~a; endmodule', 'set_io a SW0\n', None, 'no pin constraint'),
        ('wrong way', 'module ww(input a, output y); assign y = ~a; endmodule', 'set_io a LED0\nset_io y LED1\n', None,
         'is an input but pin LED0'),
        ('pin twice', 'module pt(input a, input b, output y); assign y = a ^ b; endmodule',
         'set_io a SW0\nset_io b SW0\nset_io y LED0\n', None, 'given to both'),
        ('no such pin', 'module ns(input a, output y); assign y = ~a; endmodule', 'set_io a SW99\nset_io y LED0\n', None,
         'no board pin'),
        ('async reset', 'module ar(input clk, input rst, input d, output reg q); always @(posedge clk or posedge rst) '
         'if (rst) q <= 0; else q <= d; endmodule', 'set_io rst SW0\nset_io d SW1\nset_io q LED0\n', None, 'asynchronous set or reset'),
        ('two clocks', 'module tc(input c1, input c2, input d, output reg a = 0, output reg b = 0); '
         'always @(posedge c1) a <= d; always @(posedge c2) b <= d; endmodule',
         'set_io c1 SW0\nset_io c2 SW1\nset_io d SW2\nset_io a LED0\nset_io b LED1\n', None, 'more than one clock'),
        ('loop', 'module lp(input a, output y); wire w; assign w = ~(w & a); assign y = w; endmodule',
         'set_io a SW0\nset_io y LED0\n', None, 'combinational loop'),
        ('too few wires', open(os.path.join(EX, 'mult.v')).read(), open(os.path.join(EX, 'mult.pins')).read(),
         Device(W=4), 'did not converge'),
    ]
    for name, src, pins, dev, want in cases:
        with pytest.raises(FlowError) as e:
            _flow_text(work, name.replace(' ', '_'), src, pins, dev)
        assert want in str(e.value), f'{name}: {e.value}'


# ---------------------------------------------------------------- file format, pins
def test_bitstream_file(work):
    r = flow('lock', work)
    dims, div, bits = bitstream.unpack_file(r.file)
    assert dims == (8, 8, 6, 4) and div == r.div and bytes(bits) == bytes(r.bits)
    for i in (0, 20, 100, len(r.file) - 1):
        bad = bytearray(r.file)
        bad[i] ^= 0x10
        with pytest.raises(ValueError):
            bitstream.unpack_file(bytes(bad))
    with pytest.raises(ValueError):
        bitstream.unpack_file(r.file[:-1])


def test_casefile(work):
    """flow/casefile.py: the bitstream as the Tcl that scripts/fabric_sta.tcl sources (the
    Vivado sign-off of one fabric design): chain bit i = character i, div and the estimate."""
    import re
    import casefile
    r = flow('hexcount', work)
    text = casefile.case_tcl('hexcount', r.file, casefile.period_from_rpt(r.report))
    v = dict(re.findall(r'^set (ef_\w+) (.*)$', text, re.M))
    assert v['ef_div'] == str(r.div) and v['ef_nbits'] == str(r.dev.nbits) == str(len(v['ef_bits']))
    assert v['ef_bits'] == ''.join('1' if b else '0' for b in r.bits)
    assert v['ef_dims'] == '{8 8 6 4}' and float(v['ef_period']) > 0
    with pytest.raises(ValueError):
        casefile.case_tcl('bad', r.file[:-1] + bytes([r.file[-1] ^ 1]))
    # the endpoints: from the bits alone, every BLE whose flip-flop is enabled; with the flow's
    # ends.csv also the plain-LUT BLEs (ff 0, calibration only), each with its estimate
    nff = sum(b.ff for b in r.packed.bles)
    eps = re.findall(r'\{(\d+) (\d+) (\d+) ([01]) (-?[0-9.]+)\}', v['ef_ends'])
    assert len(eps) == nff and all(e[3] == '1' and e[4] == '-1.000' for e in eps)
    assert v['ef_settle'] == str(r.dev.settle)
    ends = casefile.read_ends(efflow.ends_csv(r.timing))
    text = casefile.case_tcl('hexcount', r.file, None, ends)
    eps = re.findall(r'\{(\d+) (\d+) (\d+) ([01]) (-?[0-9.]+)\}', re.search(r'^set ef_ends (.*)$', text, re.M).group(1))
    assert len(eps) == len(r.packed.bles) and sum(e[3] == '1' for e in eps) == nff
    for x, y, k, ff, est in eps:
        assert r.bits[r.dev.off_ble(int(x), int(y), int(k)) + 16] == (ff == '1')
        assert abs(float(est) - r.timing['ends'][(int(x), int(y), int(k))][0]) < 1e-3
    (x, y, k), (t, ff, c) = next(iter(r.timing['ends'].items()))
    ends[(x, y, k)] = (not ff, t)
    with pytest.raises(ValueError):
        casefile.case_tcl('hexcount', r.file, None, ends)


def test_timing_margin_and_calibration(work):
    """sta.py: the divider covers the estimate x Device.margin; each endpoint's estimate is the
    sum of what its slowest path is made of (the counts flow/calibrate.py fits to); calibrate.py
    gets the delays back from arrivals made with known ones."""
    import math
    import dataclasses
    import calibrate
    r = flow('knight', work)
    tm, dev = r.timing, r.dev
    assert r.div == max(dev.div_min, math.ceil(tm['period_ns'] * dev.margin / 10.0 - 1e-9))
    assert r.div * 10.0 >= tm['period_ns'] * dev.margin
    for t, ff, c in tm['ends'].values():
        cd = dict(zip(('clk_q', 'pad_in', 'wire', 'ipin', 'lut'), c))
        assert abs(calibrate.estimate(cd, dev.delays) - t) < 1e-6
    # fake Vivado results: arrivals with wire 5.0 and ipin + lut 5.2, in the files' own format
    ends = os.path.join(work, 'knight_cal.ends.csv')
    with open(ends, 'w') as f:
        f.write(efflow.ends_csv(tm))
    true = dataclasses.replace(dev.delays, wire=5.0, ipin=2.8, lut=2.4)
    rows = ['x,y,k,ff,est_ns,vivado_ns,slack,levels,ghigh_ns,ghigh_slack']
    for (x, y, k), (t, ff, c) in tm['ends'].items():
        cd = dict(zip(('clk_q', 'pad_in', 'wire', 'ipin', 'lut'), c))
        rows.append(f'{x},{y},{k},{int(ff)},{t},{calibrate.estimate(cd, true):.4f},0,0,-1,')
    fe = os.path.join(work, 'knight_cal.fabric_ends.csv')
    with open(fe, 'w') as f:
        f.write('\n'.join(rows) + '\n')
    got = calibrate.rows_for(fe)
    assert len(got) == len(tm['ends'])
    w, b = calibrate.fit(got)
    assert abs(w - 5.0) < 1e-3 and abs(b - 5.2) < 1e-3


def test_settle_matches_rtl():
    """ef_loader's SETTLE (host clocks between ghigh falling or a restart and the divider
    starting) is the settle scripts/fabric_sta.tcl budgets ghigh paths with (device.py)."""
    import re
    with open(os.path.join(EF, 'rtl', 'ef_loader.sv')) as f:
        m = re.search(r'parameter int SETTLE = (\d+)', f.read())
    assert m and int(m.group(1)) == Device().settle


def test_pin_map_is_complete():
    pins = board_pins()
    assert len(pins) == 16 + 5 + 16 + 16
    pads = [p for _, p in pins.values()]
    assert len(set(pads)) == len(pads)
    dev = Device()
    for p in pads:                          # every pad decodes back to itself
        s, x, y, t = dev.pad_loc(p)
        assert dev.pad_at(s, x, y, t) == p
    assert read_pins('set_io a SW0  # comment\n\nset_io b[3] LED15\n') == {'a': 'SW0', 'b[3]': 'LED15'}


# ---------------------------------------------------------------- the whole board over the UART
def _pins_word(r, outs_by_port, pins):
    """{output port bit: value} -> the bench's 34-bit {LED16_R, LED16_G, DP..CA, AN, LED} word
    (unused pins: LEDs 0, display 1, as the board top drives them; LED16_G 1)."""
    seg = ['CA', 'CB', 'CC', 'CD', 'CE', 'CF', 'CG', 'DP']
    val = {f'LED{i}': 0 for i in range(16)}
    val.update({f'AN{i}': 1 for i in range(8)})
    val.update({s: 1 for s in seg})
    for port, v in outs_by_port.items():
        val[pins[port]] = v
    w = sum(val[f'LED{i}'] << i for i in range(16))
    w |= sum(val[f'AN{i}'] << (16 + i) for i in range(8))
    w |= sum(val[s] << (24 + i) for i, s in enumerate(seg))
    return w | (1 << 32)


def _in_word(vec, pins):
    order = [f'SW{i}' for i in range(16)] + ['BTNC', 'BTNU', 'BTNL', 'BTNR', 'BTND']
    w = 0
    for port, v in vec.items():
        w |= v << order.index(pins[port])
    return w


def _run_board(exe, work, name, script, vec=None, log=None):
    d = os.path.join(work, 'board_' + name)
    os.makedirs(d, exist_ok=True)
    with open(f'{d}/script.txt', 'w') as f:
        f.write(script)
    cmd = [exe, f'+script={d}/script.txt', f'+out={d}/out.txt']
    if vec is not None:
        with open(f'{d}/vec.txt', 'w') as f:
            f.write(''.join(f'{x:06x}\n' for x in vec))
        cmd.append(f'+vec={d}/vec.txt')
    p = subprocess.run(cmd, capture_output=True, text=True)
    assert p.returncode == 0 and 'fatal' not in p.stdout.lower(), p.stdout[-3000:] + p.stderr[-2000:]
    if log is not None:
        log.extend(p.stdout.splitlines())
    return open(f'{d}/out.txt').read().split()


def hexs(data):
    return ' '.join(f'{b:02x}' for b in data)


def test_board_program_and_run(work, board_exe):
    """Status, program over the UART, the design runs from the pins exactly like its Verilog
    (hexcount: 7-segment and anodes), readback returns the configuration."""
    r = flow('hexcount', work)
    pins = read_pins(os.path.join(EX, 'hexcount.pins'))
    v = efcheck.random_vectors(r.netlist, 400, seed=11, hold=EXAMPLES['hexcount'][1])
    nb = r.dev.nbits // 8
    sc = [
        'expect 0ffff0000',                          # unconfigured: LEDs off, display off, DONE low
        'tx 53', 'rx 53 00 08 08 06 04 04 00',       # 'S': not configured, 8x8, W 6, N 4, div 4
        'tx 50 ' + hexs(r.file), 'rx 4b',            # 'P' + file -> 'K'
        'wait 10',
        'tx 53', f'rx 53 01 08 08 06 04 {r.div & 255:02x} {r.div >> 8:02x}',
        f'run {len(v)}',
        'tx 52', 'rx 52', f'rxn {nb}',               # readback
        'tx 7a', 'rx 3f',                            # unknown command -> '?'
    ]
    out = _run_board(board_exe, work, 'prog', '\n'.join(sc) + '\n', [_in_word(x, pins) for x in v])
    assert out[0] == 'pre'
    pre = int(out[1])
    out = out[2:]
    # the design ran `pre` cycles with every input low before the vectors began, and it sees each
    # vector one fabric clock late (the board top's input register)
    zero = {b: 0 for b in v[0]}
    ref = efcheck.ref_trace([os.path.join(EX, 'hexcount.v')], r.netlist, [zero] * (pre + 1) + v[:-1],
                            os.path.join(work, 'hexcount'))[pre:]
    got = [int(x, 16) for x in out[:len(v)]]
    want = [_pins_word(r, o, pins) for o in ref]
    for t, (a, b) in enumerate(zip(want, got)):
        assert a == b, f'cycle {t}: pins {b:09x}, Verilog says {a:09x}'
    rb = bytes.fromhex(out[len(v)])
    assert rb == r.file[bitstream.HDR.size:bitstream.HDR.size + nb], 'readback differs from the payload'


def test_board_errors(work, board_exe):
    """Refused bitstreams leave the fabric dark; a good one after each works; restart (G)."""
    r = flow('knight', work)
    good = r.file
    crc_bad = bytearray(good)
    crc_bad[100] ^= 1                                # one payload bit flipped
    payload = good[bitstream.HDR.size:-4]

    def file_with(*hdr):
        body = bitstream.HDR.pack(*hdr) + payload
        return body + struct.pack('<I', zlib.crc32(body) & 0xFFFFFFFF)
    other = file_with(b'JFB1', 8, 8, 7, 4, r.div, 0, r.dev.nbits)    # built for W = 7
    fast = file_with(b'JFB1', 8, 8, 6, 4, 2, 0, r.dev.nbits)         # divider 2 < 4
    magic = b'XFB1' + good[4:]
    sc = [
        'in 010000',                                                 # BTNC: knight holds still
        'tx 50 ' + hexs(crc_bad), 'rx 45 04', 'wait 20',            # CRC mismatch
        'expect 2ffff0000', 'tx 53', 'rx 53 42 08 08 06 04 04 00',   # dark, red LED; failed, code 4
        'tx 50 ' + hexs(other[:40]), 'rx 45 02', 'tx ' + hexs(other[40:200]), 'quiet 150000',   # other device, drained
        'tx 50 ' + hexs(fast[:30]), 'rx 45 05', 'quiet 120000',      # divider below the minimum
        'tx 50 ' + hexs(magic[:20]), 'rx 45 01', 'quiet 120000',     # not a bitstream
        'tx 50 ' + hexs(good[:500]), 'rx 45 06',                     # the PC stops mid-file: timeout
        'expect 2ffff0000',
        'tx 50 ' + hexs(good), 'rx 4b', 'wait 10',                   # and a good one still works
        'expect 1ffff0001',                                          # LED0: knight's initial value
        'in 000003', f'wait {r.div * 200}', 'in 010003', 'wait 100', # let it run, then hold
        'tx 47', 'rx 4b', 'wait 10',                                 # 'G': back to the start
        'expect 1ffff0001',
        'tx 53', f'rx 53 01 08 08 06 04 {r.div:02x} 00',
    ]
    _run_board(board_exe, work, 'errors', '\n'.join(sc) + '\n')


def test_board_readback_pauses(work, board_exe):
    """Readback while a design runs pauses it and leaves it as it was, whatever the phase of the
    fabric clock when 'R' arrives (the bench checks every fabric flip-flop before and after, and
    that no flip-flop loads within 4 clocks of ghigh falling: the XDC's multicycle)."""
    r = flow('knight', work)
    nb = r.dev.nbits // 8
    pl = hexs(r.file[bitstream.HDR.size:bitstream.HDR.size + nb])
    sc = ['tx 50 ' + hexs(r.file), 'rx 4b', 'in 000001', 'wait 3000']
    for i in range(r.div + 1):                  # 'R' at each phase of the fabric clock
        sc += [f'wait {1 + i}', 'tx 52', 'rx 52', 'rx ' + pl, 'wait 200']
    sc += ['tx 53', f'rx 53 01 08 08 06 04 {r.div:02x} 00']
    log = []
    _run_board(board_exe, work, 'readback', '\n'.join(sc) + '\n', log=log)
    ph = {int(ln.split()[5]) for ln in log if ln.startswith('readback at fabric clock phase')}
    assert ph >= set(range(r.div)), f'readback phases {sorted(ph)}: not every phase tried'


# ---------------------------------------------------------------- formal: bitstream == Verilog
import efprove                      # noqa: E402


@pytest.mark.parametrize('name', list(EXAMPLES))
def test_prove_example(name, work):
    """ABC's PDR proves the miter of the design's Verilog and the RTL fabric holding the bitstream
    never differs, for any inputs, in any number of cycles (flow/efprove.py)."""
    r = flow(name, work)
    d = os.path.join(work, 'prove_' + name)
    os.makedirs(d, exist_ok=True)
    res = efprove.prove([os.path.join(EX, f'{name}.v')], r, d)
    assert res['proved'], res['log'][-1500:]
    assert res['gate_cells'] <= 2 * len(r.packed.bles) + 10   # the configuration folded to the design


def test_prove_catches_mutants(work):
    """Change one configuration bit of a working bitstream (a LUT entry, a flip-flop's init or
    enable, a routing mux select, a pad's output enable). Whenever simulation shows the change matters, the proof must
    fail, with a counterexample; a mutant the proof passes must also pass simulation."""
    import copy
    import random as rnd
    r = flow('lock', work)
    rng = rnd.Random(5)
    dev = r.dev
    v = efcheck.random_vectors(r.netlist, 3000, seed=9, hold=EXAMPLES['lock'][1])
    ref = efcheck.ref_trace([os.path.join(EX, 'lock.v')], r.netlist, v, os.path.join(work, 'lock'))
    used_wires = [n for t in r.trees.values() for n in t if r.rr.kind(n) == 'wire' and t[n] is not None]
    muts = []
    for i in range(3):
        b = rng.randrange(len(r.packed.bles))
        x, y, k = r.place.loc[b]
        muts.append((f'LUT bit of {r.packed.bles[b].name}', dev.off_ble(x, y, k) + rng.randrange(16)))
    ffs = [i for i, b in enumerate(r.packed.bles) if b.ff]
    x, y, k = r.place.loc[ffs[0]]
    muts.append(('flip-flop init', dev.off_ble(x, y, k) + 17))
    muts.append(('flip-flop enable', dev.off_ble(x, y, k) + 16))
    for _ in range(2):
        x, y, dd, t = r.rr.wire_loc(rng.choice(used_wires))
        muts.append((f'wire mux select ({x},{y}) side {dd} track {t}', dev.off_omux(x, y, dd, t)))
    out_pad = r.place.pad[sorted(r.netlist.outputs)[0]]
    muts.append(('output enable of a used pad', dev.off_pad(out_pad)))
    muts.append(('output enable of an unused pad', dev.off_pad(next(p for p in range(dev.npad)
                                                                  if p not in r.place.pad.values()))))
    caught = 0
    for what, bit in muts:
        m = copy.copy(r)
        m.bits = bytearray(r.bits)
        m.bits[bit] ^= 1
        try:
            got = efcheck.fab_trace(m, v)
            sim_diff = got != ref
        except RuntimeError:            # the mutant made a combinational loop
            sim_diff = True
        d = os.path.join(work, f'mut_{bit}')
        os.makedirs(d, exist_ok=True)
        res = efprove.prove([os.path.join(EX, 'lock.v')], m, d)
        assert not (sim_diff and res['proved']), f'{what}: simulation differs but the proof passed'
        if not res['proved']:
            assert res['cex_frame'] is not None or res.get('loop') or res.get('oe'), \
                f'{what}: not proved, but no counterexample'
            caught += 1
    assert caught >= 7, f'only {caught} of {len(muts)} mutants caught'


def test_host_program_bytes(work):
    """efprog.py sends 'S', then 'P' + the file, and decodes the replies (a fake serial port)."""
    sys.path.insert(0, os.path.join(EF, 'host'))
    import efprog
    r = flow('adder', work)

    class Fake:
        def __init__(self, replies):
            self.replies, self.sent = bytearray(replies), bytearray()

        def write(self, d):
            self.sent += d

        def read(self, n):
            d, self.replies = bytes(self.replies[:n]), self.replies[n:]
            return d

        def reset_input_buffer(self):
            pass
    status = bytes([ord('S'), 0, 8, 8, 6, 4, 4, 0])
    f = Fake(status + b'K')
    assert efprog.Board(None, ser=f).program(r.file) == r.div
    assert bytes(f.sent) == b'S' + b'P' + r.file
    f = Fake(status + b'E\x04')
    with pytest.raises(IOError, match='CRC'):
        efprog.Board(None, ser=f).program(r.file)
    f = Fake(bytes([ord('S'), 0, 8, 8, 4, 4, 4, 0]))
    with pytest.raises(IOError, match='fabric'):
        efprog.Board(None, ser=f).program(r.file)
