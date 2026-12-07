#!/usr/bin/env python3
"""System tests: real firmware in the whole-SoC Verilator model, driven by the real host code.

  python scripts/sys_test.py detect [-n 20] [-k name]   # fw/detect.c: UART, Ethernet, errors, resets
  python scripts/sys_test.py infer                      # fw/infer.c: buttons, display, UART images

The model (make sim PROG=...) runs with its UART on TCP (+tcp) and a PC on its RMII pins
bridged to UDP (+udp, see sim/tb_soc.cpp). On Windows it's started through WSL. Every grid and
score is checked bit-exact against the integer model. The model runs at about 1 MHz, so 100 ms
of board time is ~10 s here.
"""
import argparse
import os
import socket
import struct
import subprocess
import sys
import threading
import time
import zlib

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path[:0] = [os.path.join(ROOT, 'ml'), os.path.join(ROOT, 'host')]
TCP, UDP = 5004, 5005               # UDP 5005 so detect_cam.py --eth 127.0.0.1 reaches the model
T = 120.0                           # host timeouts, in wall seconds
PC_MAC, BOARD_MAC = bytes.fromhex('112233445566'), bytes.fromhex('024a46505501')
PC_IP, BOARD_IP = bytes([192, 168, 7, 1]), bytes([192, 168, 7, 2])
SEG = {0x3F: 0, 0x06: 1, 0x5B: 2, 0x4F: 3, 0x66: 4, 0x6D: 5, 0x7D: 6, 0x07: 7, 0x7F: 8, 0x6F: 9,
       0x77: 0xA, 0x7C: 0xB, 0x39: 0xC, 0x5E: 0xD, 0x79: 0xE, 0x71: 0xF}


class Sim:
    """The model and its testbench control channel."""
    def __init__(self, prog, sw):
        exe = os.path.join(ROOT, 'sim', 'obj', prog, 'Vsoc_top')
        args = [f'+tcp={TCP}', f'+udp={UDP}', f'+sw={sw:#x}', '+cycles=100000000000']
        if os.name == 'nt':                     # C:\x\y -> /mnt/c/x/y
            cmd = ['wsl', '-e', '/mnt/' + exe[0].lower() + exe[2:].replace('\\', '/')] + args
        else:
            cmd = [exe] + args
        self.p = subprocess.Popen(cmd, stdout=subprocess.PIPE, text=True, cwd=ROOT)
        self.out = []
        for _ in range(2):
            self.out.append(self.p.stdout.readline())
        assert any('tcp' in l for l in self.out) and any('udp' in l for l in self.out), self.out
        threading.Thread(target=self._drain, daemon=True).start()
        self.ctl = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.ctl.settimeout(T)

    def _drain(self):
        for l in self.p.stdout:
            self.out.append(l)
            if 'ETH TX' in l or 'SIM' in l:
                print('  model:', l.rstrip())

    def send(self, b):
        self.ctl.sendto(b, ('127.0.0.1', UDP))

    def recv(self, timeout=T):
        self.ctl.settimeout(timeout)
        return self.ctl.recv(4096)

    def state(self):
        """(LEDs, 7-seg digits 7..0 as ints or None when blank/other, cycle)"""
        self.send(b'GET!')
        while True:
            r = self.recv()
            if r[:2] == b'ST':
                break
        leds = r[2] | r[3] << 8
        digits = [SEG.get(~r[4 + k] & 0x7F) if r[4 + k] != 0xFF else None for k in range(7, -1, -1)]
        return leds, digits, struct.unpack('<Q', r[12:20])[0]

    def wait_cycles(self, n):
        c0 = self.state()[2]
        while self.state()[2] - c0 < n:
            time.sleep(0.2)

    def reset(self):
        self.send(b'RST!')

    def end(self):
        self.send(b'END!')
        try:
            self.p.wait(30)
        except subprocess.TimeoutExpired:
            self.p.kill()


def eth_frame(dst, src, typ, payload):
    return dst + src + typ + payload


def ipv4_udp(sport, dport, app, src=PC_IP, dst=BOARD_IP):
    udp = struct.pack('>HHHH', sport, dport, 8 + len(app), 0) + app
    h = bytearray(bytes([0x45, 0]) + struct.pack('>H', 20 + len(udp)) + bytes([0, 0, 0x40, 0, 64, 17, 0, 0]) + src + dst)
    s = sum(struct.unpack('>10H', bytes(h)))
    while s >> 16:
        s = (s & 0xFFFF) + (s >> 16)
    h[10:12] = struct.pack('>H', ~s & 0xFFFF)
    return bytes(h) + udp


def wait_boot(sim, timeout=T):
    t0 = time.time()
    while time.time() - t0 < timeout:
        leds = sim.state()[0]
        if leds & 0xC000:
            return leds
        time.sleep(0.5)
    raise AssertionError('firmware never finished its self-test')


# ---- fw/detect.c -----------------------------------------------------------------------------
def detect_tests(a):
    import det_export as de
    import det_netdef as nd
    from detect_cam import UartLink, UdpLink
    q = de.load_q()
    rng = np.random.default_rng(7)

    def frames(n):
        out = []
        cache = a.cache if a.cache and os.path.exists(os.path.join(a.cache, 'val_imgs.npy')) else None
        imgs = np.load(os.path.join(cache, 'val_imgs.npy'), mmap_mode='r') if cache else None
        for i in range(n):
            if imgs is not None and i % 2 == 0:
                out.append(de.to_frame(de.resize_val(np.asarray(imgs[i]))))
            else:
                out.append(rng.integers(0, 128, (nd.IMG_C, nd.IMG_H, nd.IMG_W)).astype(np.int8))
        return out

    def check(grid, frame, what):
        want = de.run_int(q, frame)[-1]
        bad = int((grid != want).sum())
        assert bad == 0, f'{what}: {bad} grid bytes differ from the integer model'

    sim = Sim('detect', 0)
    results = []

    def test(name):
        def deco(f):
            if a.k and a.k not in name:
                return f
            t0 = time.time()
            try:
                f()
                results.append((name, 'pass', ''))
                print(f'PASS {name} ({time.time() - t0:.0f} s)', flush=True)
            except Exception as e:                       # report it and go on to the next test
                results.append((name, 'FAIL', str(e)))
                print(f'FAIL {name}: {type(e).__name__}: {e}', flush=True)
            return f
        return deco

    leds = wait_boot(sim)
    print(f'booted, LEDs {leds:#06x}')
    uart = UartLink(f'socket://127.0.0.1:{TCP}', 4_000_000, timeout=T)
    udp = UdpLink('127.0.0.1', timeout=T)
    udp.addr = ('127.0.0.1', UDP)

    def drain(quiet=15):
        """read until the board has been silent for `quiet` s: past its 100 ms frame timeout"""
        uart.s.timeout = quiet
        while uart.s.read(4096):
            pass
        uart.s.timeout = T

    def raw_uart(b, n, timeout=T):
        uart.s.timeout = timeout
        uart.s.write(b)
        r = uart.s.read(n)
        uart.s.timeout = T
        return r

    @test('boot: golden self-test passes, LED15')
    def _():
        assert leds & 0xC000 == 0x8000, f'LEDs {leds:#x}'

    # ---- people counting (fw/counter.h, fw/people.h): first, while the board has no tracks ----
    # The golden frame has two people; rolled sideways a few pixels per frame they walk across the
    # line. The board's crossings must equal host/people_counter.py run on the integer model's
    # boxes for the same frames, message for message.
    import json
    import people_counter as pcm
    import counter_listen as cl
    tables = nd.box_tables(json.load(open(os.path.join(ROOT, 'mem', 'det', 'meta.json')))['s_out'])
    golden = np.load(os.path.join(ROOT, 'golden', 'det_golden.npz'))['frame']
    rep = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rep.bind(('127.0.0.1', 5006))           # the board reports to 192.168.7.1:5006
    model = pcm.Counter()
    seqs = []

    def board_cmd(payload, src_mac=PC_MAC, src_ip=PC_IP, sport=5006):
        sim.send(b'RAW!' + eth_frame(BOARD_MAC, src_mac, b'\x08\x00', ipv4_udp(sport, 5006, payload, src=src_ip)))

    def reports(timeout=0.5, until=None):
        """JSON messages that reached 192.168.7.1:5006, until one of type `until` (or silence)"""
        out = []
        while True:
            rep.settimeout(T if until and not any(m['t'] == until for m in out) else timeout)
            try:
                m = json.loads(rep.recv(4096))
            except socket.timeout:
                if until and not any(m['t'] == until for m in out):
                    raise AssertionError(f'no {until} message; got {out}')
                return out
            assert m['v'] == 1 and m['dev'] == 'jfcam-5501', m
            if 're' not in m and m['t'] != 'error':
                seqs.append(m['seq'])
            out.append(m)
            if until and m['t'] == until:
                return out

    def ask(payload):
        """a command from the PC; (its reply, any reports that came first)"""
        board_cmd(payload)
        want = 'status' if payload[:1] == b'C' and len(payload) >= 2 else 'error'
        ms = []
        while True:
            ms += reports(until=want)
            if want == 'error' or ms[-1].get('re') == payload[:2].decode():
                return ms[-1], ms[:-1]

    def raw_frames(n, timeout=T):
        """the next n frames the board sent that the testbench didn't deliver as UDP to the PC"""
        out = []
        while len(out) < n:
            r = sim.recv(timeout)
            if r[:4] == b'RAW!':
                out.append(r[4:])
        return out

    def udp_json(b):
        assert b[12:14] == b'\x08\x00' and b[23] == 17, b[:24].hex()
        ulen = struct.unpack('>H', b[38:40])[0]
        return struct.unpack('>HH', b[34:38]), json.loads(b[42:34 + ulen])

    @test('count: reports before the PC is known: broadcast MAC plus one ARP request; ARP reply learned')
    def _():
        other_mac, other_ip = bytes.fromhex('020000000077'), bytes([192, 168, 7, 77])
        # from another host, so the board learns nothing about 192.168.7.1: status every 20 ms
        board_cmd(cl.cmd_period(20), src_mac=other_mac, src_ip=other_ip, sport=4000)
        got = raw_frames(3)                     # the reply, the ARP request, the first status
        replies = [b for b in got if b[:6] == other_mac]
        arps = [b for b in got if b[12:14] == b'\x08\x06']
        bcast = [b for b in got if b[:6] == b'\xff' * 6 and b[12:14] == b'\x08\x00']
        assert replies and udp_json(replies[0])[0] == (5006, 4000) and udp_json(replies[0])[1]['re'] == 'CP', replies
        assert len(arps) == 1 and got.index(arps[0]) < got.index(bcast[0]) if bcast else False, \
            f'{len(arps)} ARP requests in {len(got)} frames, the first report must come after one'
        a = arps[0]
        assert a[:6] == b'\xff' * 6 and a[6:12] == BOARD_MAC and a[14:22] == bytes([0, 1, 8, 0, 6, 4, 0, 1]), a.hex()
        assert a[22:28] == BOARD_MAC and a[28:32] == BOARD_IP and a[38:42] == PC_IP, a.hex()
        assert bcast, 'no report to the broadcast MAC'
        ports, st = udp_json(bcast[0])
        assert ports == (5006, 5006) and bcast[0][30:34] == PC_IP and st['t'] == 'status' and 're' not in st, st
        arp_reply = bytes([0, 1, 8, 0, 6, 4, 0, 2]) + PC_MAC + PC_IP + BOARD_MAC + BOARD_IP
        sim.send(b'RAW!' + eth_frame(BOARD_MAC, PC_MAC, b'\x08\x06', arp_reply))
        st = reports(until='status')[-1]        # now addressed to the PC's MAC: delivered as UDP
        assert st['t'] == 'status' and 're' not in st, st
        board_cmd(cl.cmd_period(0), src_mac=other_mac, src_ip=other_ip, sport=4000)
        while True:
            try:
                sim.recv(3)
            except socket.timeout:
                break
        reports(timeout=1)

    def walk(dxs):
        """frames rolled by each dx through the board over Ethernet; (board crossings, model's)"""
        got, want = [], []
        for dx in dxs:
            f = np.roll(golden, dx, axis=2)
            grid = udp.infer(f)[0]
            check(grid, f, f'counting frame dx={dx}')
            for tid, d in model.update(nd.decode_int(de.run_int(q, f)[-1], tables)):
                want.append((tid, d, model.n_in, model.n_out, model.occupancy()))
            for m in reports():
                assert m['t'] == 'cross', m
                got.append((m['id'], m['dir'], m['in'], m['out'], m['occ']))
        return got, want

    @test('count: status on request, periodic status off, line set')
    def _():
        st, _ = ask(cl.cmd_status())
        assert st['t'] == 'status' and st['tracks'] == 0 and st['in'] == st['out'] == st['occ'] == 0, st
        assert st['line'] == [0, 0, 0, 0] and st['src'] == 'none' and st['selftest'] is True, st
        st, _ = ask(cl.cmd_period(0))
        st, _ = ask(cl.cmd_line(80, 0, 80, 119))
        assert st['line'] == [80, 0, 80, 119], st
        model.set_line(80, 0, 80, 119)

    @test('count: two people walk left to right: crossings match the model, "in"')
    def _():
        got, want = walk(range(-60, 41, 10))
        print(f'  board {got}')
        assert got == want, f'board {got}, model {want}'
        assert model.n_in >= 1 and model.n_out == 0, (model.n_in, model.n_out)
        st, _ = ask(cl.cmd_status())
        assert (st['in'], st['out'], st['tracks'], st['src']) == (model.n_in, model.n_out, model.tracks(), 'eth'), st

    @test('count: and back right to left: "out", occupancy back to 0')
    def _():
        got, want = walk(range(40, -61, -10))
        print(f'  board {got}')
        assert got == want, f'board {got}, model {want}'
        assert model.n_out >= 1, model.n_out
        st, _ = ask(cl.cmd_status())
        assert (st['in'], st['out'], st['occ']) == (model.n_in, model.n_out, model.occupancy()), st

    @test('count: SW2 shows in and out on the 7-seg, decimal')
    def _():
        sim.send(b'SW!!' + struct.pack('<H', 0x4))
        walk([-60])                         # the display is refreshed with each frame
        d = sim.state()[1]
        sim.send(b'SW!!' + struct.pack('<H', 0))
        n_in, n_out = (min(v, 9999) for v in (model.n_in, model.n_out))
        assert d == [int(c) for c in f'{n_in:04d}{n_out:04d}'], f'7-seg {d}, in {n_in} out {n_out}'

    @test('count: CR zeroes the totals, BTND too, BTNU steps the line presets')
    def _():
        st, _ = ask(cl.cmd_reset())
        assert (st['in'], st['out'], st['occ']) == (0, 0, 0), st
        model.reset_counts()
        for want in ([80, 0, 80, 119], [0, 60, 159, 60], [0, 0, 0, 0]):  # BTNU: vertical, horizontal, off
            sim.send(b'BTN!' + bytes([0x02]) + struct.pack('<I', 2000))
            sim.wait_cycles(20000)
            st, _ = ask(cl.cmd_status())
            assert st['line'] == want, (st, want)
        board_cmd(cl.cmd_line(80, 0, 80, 119))
        reports(until='status')
        model.set_line(80, 0, 80, 119)
        walk(range(-60, 41, 10))
        assert ask(cl.cmd_status())[0]['in'] == model.n_in > 0
        sim.send(b'BTN!' + bytes([0x10]) + struct.pack('<I', 2000))     # BTND
        sim.wait_cycles(20000)
        st, _ = ask(cl.cmd_status())
        assert (st['in'], st['out']) == (0, 0), st
        model.reset_counts()

    @test('count: bad commands get error replies')
    def _():
        e, _ = ask(b'X')
        assert (e['t'], e['code']) == ('error', 1), e
        e, _ = ask(b'C')
        assert (e['t'], e['code']) == ('error', 2), e
        board_cmd(b'CZ')
        e = reports(until='error')[-1]
        assert e['code'] == 1, e
        board_cmd(b'CL' + bytes([1, 2]))
        e = reports(until='error')[-1]
        assert e['code'] == 2, e
        board_cmd(b'CP' + bytes([1]))
        assert reports(until='error')[-1]['code'] == 2

    @test('count: CH moves the report host, frames are well-formed, periodic status arrives')
    def _():
        host_mac, host_ip = bytes.fromhex('020000000050'), bytes([192, 168, 7, 50])
        while True:                          # anything stale on the control channel
            try:
                sim.recv(0.5)
            except socket.timeout:
                break
        board_cmd(cl.cmd_host(6000), src_mac=host_mac, src_ip=host_ip, sport=4321)

        def frame_to_host():
            r = sim.recv()
            assert r[:4] == b'RAW!', r[:20]
            b = r[4:]
            assert b[:6] == host_mac and b[6:12] == BOARD_MAC and b[12:14] == b'\x08\x00', b[:14].hex()
            ip = b[14:34]
            assert ip[0] == 0x45 and ip[9] == 17 and ip[12:16] == BOARD_IP and ip[16:20] == host_ip, ip.hex()
            s16 = sum(struct.unpack('>10H', ip))
            while s16 >> 16:
                s16 = (s16 & 0xFFFF) + (s16 >> 16)
            assert s16 == 0xFFFF, 'IP header checksum'
            ilen, sport, dport, ulen = struct.unpack('>H', ip[2:4])[0], *struct.unpack('>HHH', b[34:40])
            assert ilen == 20 + ulen and sport == 5006, (ilen, ulen, sport)
            return dport, json.loads(b[42:34 + ulen])
        dport, st = frame_to_host()          # the reply goes to the sender's own port
        assert dport == 4321 and st['t'] == 'status', (dport, st)
        board_cmd(cl.cmd_period(20))                        # every 20 ms = 2 M cycles
        reports(until='status')                                         # that reply comes back here
        dport, st = frame_to_host()
        assert dport == 6000 and st['t'] == 'status', (dport, st)
        dport, st2 = frame_to_host()
        assert dport == 6000 and st2['seq'] > st['seq'] and st2['up'] >= st['up'], (st, st2)
        board_cmd(cl.cmd_period(0))
        reports(until='status')
        board_cmd(cl.cmd_host(0))                         # back to 192.168.7.1:5006
        st = reports(until='status')[-1]
        while True:                          # a periodic status sent before CP 0 took effect
            try:
                sim.recv(2)
            except socket.timeout:
                break
        assert seqs == sorted(seqs) and len(set(seqs)) == len(seqs), f'report seq must count up, one per report: {seqs}'

    @test('count: line off again, nothing more reported')
    def _():
        st, _ = ask(cl.cmd_line_off())
        assert st['line'] == [0, 0, 0, 0], st
        model.set_line(0, 0, 0, 0)
        got, want = walk([-60, 0, 40])
        assert got == want == [], (got, want)
        rep.close()

    @test('uart: frames bit-exact, 7-seg counts frames, LED12')
    def _():
        fs = frames(a.n_uart)
        d0 = sim.state()[1]
        n0 = int(''.join(f'{v:x}' for v in d0[0:4]), 16) if None not in d0[0:4] else 0   # the counting tests ran frames
        for i, f in enumerate(fs):
            grid, cyc = uart.infer(f)
            check(grid, f, f'uart frame {i}')
        l, d, _ = sim.state()
        assert l & 0x1000, f'LED12 off: {l:#x}'
        assert d[0:4] == [int(c, 16) for c in f'{n0 + len(fs):04x}'], f'7-seg frame count {d}, {n0} before'

    @test('uart: unknown command -> E4, ping still works')
    def _():
        assert raw_uart(b'X', 2) == b'E\x04'
        assert raw_uart(b'P', 5) == b'pDET1'

    @test('uart: bad checksum -> E1, next frame fine')
    def _():
        f = frames(1)[0]
        raw = f.astype(np.uint8).tobytes()
        assert raw_uart(b'F' + raw + bytes([(sum(raw) + 1) & 0xFF]), 2) == b'E\x01'
        check(uart.infer(f)[0], f, 'after bad checksum')

    @test('uart: host stops mid-frame -> E2 after 100 ms, next frame fine')
    def _():
        assert raw_uart(b'F' + bytes(1000), 2) == b'E\x02'
        f = frames(1)[0]
        check(uart.infer(f)[0], f, 'after timeout')

    @test('uart: PHY management read')
    def _():
        r = raw_uart(b'M\x02', 3)
        assert r == b'm' + struct.pack('<H', 0x7C0F ^ 2 * 0x1111), r   # tb_soc.cpp MdioModel::phy_reg(2)

    board_mac = [None]

    @test('eth: ARP for the board answered, ARP for others ignored')
    def _():
        arp = bytes([0, 1, 8, 0, 6, 4, 0, 1]) + PC_MAC + PC_IP + bytes(6)
        sim.send(b'RAW!' + eth_frame(b'\xff' * 6, PC_MAC, b'\x08\x06', arp + bytes([192, 168, 7, 99])))
        sim.send(b'RAW!' + eth_frame(b'\xff' * 6, PC_MAC, b'\x08\x06', arp + BOARD_IP))
        r = sim.recv()
        assert r[:4] == b'RAW!', r[:20]
        b = r[4:]
        assert b[:6] == PC_MAC and b[12:14] == b'\x08\x06' and b[20:22] == b'\x00\x02', b[:22].hex()
        assert b[28:32] == BOARD_IP and b[32:38] == PC_MAC and b[38:42] == PC_IP, b.hex()
        board_mac[0] = b[22:28]
        assert board_mac[0] == BOARD_MAC

    @test('eth: long stream bit-exact through detect_cam UdpLink, 7-seg, LED13')
    def _():
        n0 = sim.state()[1]
        fs = frames(a.n)
        t0 = time.time()
        for i, f in enumerate(fs):
            grid, cyc = udp.infer(f)
            check(grid, f, f'eth frame {i}')
        print(f'  {len(fs)} frames in {time.time() - t0:.0f} s, {cyc} cycles per frame')
        l, d, _ = sim.state()
        assert l & 0x2000, f'LED13 off: {l:#x}'
        assert d[0:4] != n0[0:4], f'7-seg frame count did not move: {n0} -> {d}'

    def send_frame(sock, f, fid, skip=(), bad=(), after=b''):
        raw = f.astype(np.uint8).tobytes()
        port = sock.getsockname()[1]
        for k, off in enumerate(range(0, len(raw), 1400)):
            app = b'VF' + struct.pack('<HI', fid, off) + raw[off:off + 1400]
            if k in skip:
                continue
            if k in bad:
                sim.send(b'BAD!' + eth_frame(BOARD_MAC, PC_MAC, b'\x08\x00', ipv4_udp(port, 5005, app)))
            else:
                sock.sendto(app, ('127.0.0.1', UDP))
        if after:
            sim.send(after)

    def reply(sock, timeout=T):
        sock.settimeout(timeout)
        b = sock.recv(2048)
        assert b[0] == ord('R'), b[:8]
        udp.last_cycles = struct.unpack('<I', b[1 + nd.GRID_BYTES:5 + nd.GRID_BYTES])[0]
        return np.frombuffer(b[1:1 + nd.GRID_BYTES], np.int8).reshape(nd.GRID_C, nd.GRID_H, nd.GRID_W)

    @test('eth: broadcast from the PC right after a frame: reply still reaches the sender')
    def _():
        f = frames(1)[0]
        mdns = b'RAW!' + eth_frame(b'\x01\x00\x5e\x00\x00\xfb', PC_MAC, b'\x08\x00',
                                   ipv4_udp(5353, 5353, bytes(40), dst=bytes([224, 0, 0, 251])))
        send_frame(udp.s, f, 900, after=mdns)
        try:
            check(reply(udp.s, 60), f, 'frame followed by mDNS')
        except socket.timeout:
            raise AssertionError('no reply: it went to the broadcast\'s sender address instead')

    @test('eth: lost packet -> no reply, next frame fine')
    def _():
        f = frames(1)[0]
        send_frame(udp.s, f, 901, skip={5})
        try:
            reply(udp.s, 30)
            raise AssertionError('a reply for an incomplete frame')
        except socket.timeout:
            pass
        check(udp.infer(f)[0], f, 'after a lost packet')

    @test('eth: packet with a bad FCS -> no reply, counted, next frame fine')
    def _():
        f = frames(1)[0]
        send_frame(udp.s, f, 902, bad={3})
        try:
            reply(udp.s, 30)
            raise AssertionError('a reply for a frame with a corrupt packet')
        except socket.timeout:
            pass
        check(udp.infer(f)[0], f, 'after a bad FCS')

    @test('mixed: UART frame and Ethernet frame at the same time, both bit-exact')
    def _():
        fu, fe = frames(2)
        raw = fu.astype(np.uint8).tobytes()
        uart.s.reset_input_buffer()
        uart.s.write(b'F' + raw + bytes([sum(raw) & 0xFF]))   # ~9 M cycles on the wire
        sim.wait_cycles(2_000_000)
        send_frame(udp.s, fe, 903)                           # lands while the UART frame is coming in
        tag = uart.s.read(1)
        assert tag == b'R', f'UART reply {tag + uart.s.read(1)!r}'
        b = uart.s.read(nd.GRID_BYTES + 4)
        gu = np.frombuffer(b[:nd.GRID_BYTES], np.int8).reshape(nd.GRID_C, nd.GRID_H, nd.GRID_W)
        ge = reply(udp.s)
        errs = []
        for g, f, w in ((gu, fu, 'UART'), (ge, fe, 'Ethernet')):
            try:
                check(g, f, w)
            except AssertionError as e:
                errs.append(str(e))
        assert not errs, '; '.join(errs)

    @test('mixed: UART frame while an Ethernet frame is being inferred -> E3 overrun, then fine')
    def _():
        fe, fu = frames(2)
        # The UART frame has to start while the Ethernet frame is being inferred: too early and
        # the firmware takes the UART frame first, too late and nothing is lost. A fixed wait
        # doesn't survive a faster array (8x16 halves the inference), so time one frame first.
        c0 = sim.state()[2]
        send_frame(udp.s, fe, 903)
        reply(udp.s)
        total = sim.state()[2] - c0
        infer = udp.last_cycles
        land = total - infer
        c0 = sim.state()[2]
        send_frame(udp.s, fe, 904)
        while sim.state()[2] - c0 < land + infer // 4:       # no sleep: overshoot must stay small
            pass
        print(f'  frame lands ~{land} cycles in, inference {infer}; UART starts at {sim.state()[2] - c0}')
        raw = fu.astype(np.uint8).tobytes()
        uart.s.reset_input_buffer()
        uart.s.write(b'F' + raw + bytes([sum(raw) & 0xFF]))
        check(reply(udp.s), fe, 'Ethernet frame')
        r = uart.s.read(2)
        drain()
        assert r == b'E\x03', f'UART got {r!r}'
        check(uart.infer(fu)[0], fu, 'UART after')

    @test('reset mid UART frame: board reboots, self-test passes, frames work')
    def _():
        f = frames(2)[1]            # random: COCO val frame 0 is the golden frame itself
        check(udp.infer(f)[0], f, 'an Ethernet frame first, so the frame RAM no longer holds the golden frame')
        raw = f.astype(np.uint8).tobytes()
        uart.s.write(b'F' + raw[:20000])
        sim.wait_cycles(1_000_000)
        sim.reset()
        time.sleep(1)
        sim.wait_cycles(4_000_000)  # past the self-test
        l = wait_boot(sim)
        print(f'  LEDs after reset {l:#06x}')
        drain()                     # the rest of the frame reached the new firmware as commands
        assert raw_uart(b'P', 5) == b'pDET1'
        check(uart.infer(f)[0], f, 'UART after reset')
        assert l & 0xC000 == 0x8000, f'self-test after reset failed: LEDs {l:#x}'

    @test('reset mid Ethernet frame: frames work after')
    def _():
        f = frames(1)[0]
        send_frame(udp.s, f, 905, skip=set(range(20, 99)))
        sim.reset()
        time.sleep(1)
        sim.wait_cycles(4_000_000)
        wait_boot(sim)
        check(udp.infer(f)[0], f, 'Ethernet after reset')

    uart.s.close()                  # the model takes one UART client at a time

    @test('host tool: detect_cam.py check over the UART')
    def _():
        if not a.cache:
            return
        r = subprocess.run([sys.executable, os.path.join(ROOT, 'host', 'detect_cam.py'), 'check', '-n', '2',
                            '--port', f'socket://127.0.0.1:{TCP}', '--timeout', str(T), '--cache', a.cache],
                           capture_output=True, text=True)
        print('  ' + r.stdout.strip().replace('\n', '\n  '))
        assert r.returncode == 0, r.stderr[-500:]

    @test('host tool: detect_cam.py video over Ethernet, recorded and compared')
    def _():
        if not a.cache or UDP != 5005:
            return
        import tempfile
        import cv2
        d = tempfile.mkdtemp()
        imgs = np.load(os.path.join(a.cache, 'val_imgs.npy'), mmap_mode='r')
        os.makedirs(os.path.join(d, 'in'))
        for i in range(3):
            cv2.imwrite(os.path.join(d, 'in', f'{i}.png'), cv2.cvtColor(np.asarray(imgs[100 + i]), cv2.COLOR_RGB2BGR))
        r = subprocess.run([sys.executable, os.path.join(ROOT, 'host', 'detect_cam.py'), '--eth', '127.0.0.1',
                            '--timeout', str(T), '--images', os.path.join(d, 'in'), '--no-window', '--compare',
                            '--record', os.path.join(d, 'run')], capture_output=True, text=True)
        print('  ' + r.stdout.strip().replace('\n', '\n  '))
        assert r.returncode == 0, r.stderr[-500:]
        assert "'frames': 3" in r.stdout and "'skipped': 0" in r.stdout, r.stdout

    sim.end()
    return results


# ---- fw/infer.c ------------------------------------------------------------------------------
def infer_tests(a):
    from cnn_host import Board
    sim = Sim('infer', 0)
    results = []

    def test(name, f):
        if a.k and a.k not in name:
            return
        try:
            f()
            results.append((name, 'pass', ''))
            print(f'PASS {name}', flush=True)
        except Exception as e:
            results.append((name, 'FAIL', str(e)))
            print(f'FAIL {name}: {type(e).__name__}: {e}', flush=True)

    def press(mask):
        sim.send(b'BTN!' + bytes([mask]) + struct.pack('<I', 50))
        time.sleep(0.3)

    def settle(n=300_000):
        sim.wait_cycles(n)
        return sim.state()

    wait_boot(sim)

    def first():
        l, d, _ = settle()
        assert l & 0x8000, f'image 0 scores differ from the integer model: LEDs {l:#x}'
        assert d[0:2] == [0, 0], f'7-seg shows image {d[0:2]}'
    test('board: image 0 at power-up, scores match (LED15)', first)

    def btnc():
        for i in range(1, 4):
            press(0x01)
            l, d, _ = settle()
            assert d[0:2] == [0, i], f'BTNC {i}: 7-seg {d}'
            assert l & 0x8000, f'BTNC {i}: LEDs {l:#x}'
            assert bin(l & 0x3FF).count('1') == 1, f'one-hot prediction: {l:#x}'
    test('buttons: BTNC steps through images, each matches', btnc)

    def btnu():
        press(0x02)
        l, d, _ = settle(40_000_000)
        assert d[0] == 0xA and l & 0x8000, f'BTNU: 7-seg {d}, LEDs {l:#x}'
        assert d[5:8] == [0, 0, 0], f'mismatches {d[5:8]}'
    test('buttons: BTNU runs all 100, 0 mismatches', btnu)

    def btnd():
        press(0x10)
        l, d, _ = settle(3_000_000)
        assert d == [0xD, 1, 0xA, 9, 6, 0, 0, 0xD] and l & 0x8000, f'BTND: 7-seg {d}, LEDs {l:#x}'
        press(0x01)                     # any button leaves the diagnostics screen
        l, d, _ = settle()
        assert d[0:2] == [0, 4], f'after diagnostics: {d}'
    test('buttons: BTND diagnostics good, any button returns', btnd)

    board = Board(f'socket://127.0.0.1:{TCP}', 0, T)

    def uart_mode():
        board.ping()
        board.selftest()
        rng = np.random.default_rng(3)
        for i in range(3):
            pred, *_ = board.classify(rng.integers(0, 256, 784))
        l, d, _ = settle()
        assert l & 0x1000 and d[0] == 0xC, f'UART mode display: {d}, LEDs {l:#x}'
        assert d[2:6] == [0, 0, 0, 3] and d[7] == pred, f'UART count/pred {d}'
        press(0x04)                     # BTNL: no action of its own, but leaves UART mode
        l, d, _ = settle()
        assert d[0] != 0xC and not l & 0x1000, f'still in UART mode: {d}'
    test('uart: images classified, display switches to UART mode and back', uart_mode)

    def draw_digit():
        r = subprocess.run([sys.executable, os.path.join(ROOT, 'host', 'test_draw_digit.py'),
                            '--port', f'socket://127.0.0.1:{TCP}', '--timeout', str(T)],
                           capture_output=True, text=True)
        print('  ' + r.stdout.strip().replace('\n', '\n  ')[-600:])
        assert r.returncode == 0, r.stderr[-500:]
    board.s.close()
    test('host tool: test_draw_digit.py, drawn digits bit-exact', draw_digit)

    def mnist():
        if not os.path.exists(os.path.join(ROOT, 'ml', 'data', 'MNIST')):
            print('  skipped: no MNIST download in ml/data (ml/train.py fetches it)')
            return
        r = subprocess.run([sys.executable, os.path.join(ROOT, 'host', 'cnn_host.py'), '--port',
                            f'socket://127.0.0.1:{TCP}', '--timeout', str(T), 'mnist', '-n', '5', '--start', '9950'],
                           capture_output=True, text=True)
        print('  ' + r.stdout.strip().replace('\n', '\n  ')[-400:])
        assert r.returncode == 0, r.stderr[-500:]
    test('host tool: cnn_host.py mnist, bit-exact', mnist)
    sim.end()
    return results


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('prog', choices=['detect', 'infer'])
    ap.add_argument('-n', type=int, default=20, help='frames in the long Ethernet stream')
    ap.add_argument('--n-uart', type=int, default=3)
    ap.add_argument('-k', help='only tests whose name contains this')
    ap.add_argument('--cache', default='J:/cnn_soc/det_cache' if os.name == 'nt' else None,
                    help='det_cache with val_imgs.npy: real COCO frames as well as random ones')
    ap.add_argument('--ports', type=int, nargs=2, default=[TCP, UDP], metavar=('TCP', 'UDP'),
                    help='the model\'s UART and Ethernet ports; detect_cam --eth needs UDP 5005')
    a = ap.parse_args()
    globals().update(TCP=a.ports[0], UDP=a.ports[1])
    res =(detect_tests if a.prog == 'detect' else infer_tests)(a)
    bad = [r for r in res if r[1] != 'pass']
    print(f'\n{len(res) - len(bad)} of {len(res)} passed')
    for name, _, why in bad:
        print(f'  FAIL {name}: {why}')
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
