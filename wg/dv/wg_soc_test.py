#!/usr/bin/env python3
"""The WireGuard build end to end (make wg-soc-test, root): the whole chip in Verilator on a
Linux TAP device, against an unmodified wireguard-go.

    Linux 192.168.7.1 (wgtap0) --- RMII --- the simulated chip 192.168.7.2, UDP 51820
    Linux tunnel 10.7.0.1 (wireguard-go, wgsim0)  <== WireGuard ==>  the chip's tunnel 10.7.0.2

Part 1, the PC starts: ping and UDP echo through the tunnel (answered by the hardware), the
status line from the firmware (UDP 4000), forged / replayed / truncated / unknown packets
(captured from wireguard-go's own traffic, then changed), a replayed and a forged handshake
initiation, and wireguard-go's own rekey after 120 s. Part 2, a fresh chip starts: it sends a
datagram, which makes it start the handshake, then a datagram every 2 s, and rekeys itself after
120 (board) seconds. The firmware's timers run 100x fast (fw/Makefile WG_TDIV), about as much as
the simulation is slower than a board, so the two sides' clocks roughly agree.

    python3 wg/dv/wg_soc_test.py sim/obj/wg_sim/Vsoc_top [--quick]   (--quick: no rekeys)
"""
import argparse
import os
import re
import socket
import struct
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'model'))
import wgnet  # noqa: E402

TAP, WGIF = 'wgtap0', 'wgsim0'
PC_IP, BOARD_IP = '192.168.7.1', '192.168.7.2'
PC_TUN, BOARD_TUN = '10.7.0.1', '10.7.0.2'
PORT = 51820
BOARD_PUB = 'TEST-ONLY-board.pub'

results = []
MODEL_ARGS = []           # extra plusargs for the model (wg-soc-test-50: +eth1x)


def step(name, ok, detail=''):
    results.append((name, ok))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}{'  (' + detail + ')' if detail else ''}", flush=True)
    return ok


def sh(cmd, check=True):
    r = subprocess.run(cmd, shell=True, capture_output=True, text=True)
    if check and r.returncode:
        sys.exit(f'wg-soc: {cmd}: {r.stderr.strip()}')
    return r


class Chip:
    """The simulated chip: its console in a list, read by a thread."""

    def __init__(self, model, sw, log):
        self.lines, self.cv = [], threading.Condition()
        self.p = subprocess.Popen([model, f'+tap={TAP}', f'+sw={sw:#x}', '+cycles=0xffffffffffff'] + MODEL_ARGS,
                                  stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
        self.log = log
        threading.Thread(target=self._rx, daemon=True).start()

    def _rx(self):
        for ln in self.p.stdout:
            self.log.write(ln)
            self.log.flush()
            with self.cv:
                self.lines.append(ln.rstrip('\n'))
                self.cv.notify_all()

    def count(self, pat):
        with self.cv:
            return sum(1 for ln in self.lines if re.search(pat, ln))

    def wait(self, pat, n=1, timeout=300):
        end = time.time() + timeout
        with self.cv:
            while sum(1 for ln in self.lines if re.search(pat, ln)) < n:
                if time.time() > end or self.p.poll() is not None:
                    return False
                self.cv.wait(1)
        return True

    def stop(self):
        self.p.terminate()
        try:
            self.p.wait(5)
        except subprocess.TimeoutExpired:
            self.p.kill()


def setup_tap():
    if sh(f'ip link show {TAP}', check=False).returncode:
        sh(f'ip tuntap add dev {TAP} mode tap')
    sh(f'ip addr flush dev {TAP}')
    sh(f'ip addr add {PC_IP}/24 dev {TAP}')
    sh(f'ip link set {TAP} mtu 1500 up')
    sh(f'ip neigh flush dev {TAP}', check=False)


def wg_up():
    board_pub = open(os.path.join(wgnet.KEYS, BOARD_PUB)).read().strip()
    import base64
    wgnet.wggo_up(WGIF, PORT, base64.b64decode(board_pub), f'{BOARD_IP}:{PORT}', PC_TUN, f'{BOARD_TUN}/32')
    sh(f'ip link set {WGIF} mtu 1420')
    return board_pub


def ping(count, timeout=20, size=56, interval=1.0):
    r = sh(f'ping -n -c {count} -i {interval} -W {timeout} -s {size} {BOARD_TUN}', check=False)
    m = re.search(r'(\d+) received', r.stdout)
    return int(m.group(1)) if m else 0


def udp_echo(payloads, port=7, timeout=20):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind((PC_TUN, 0))
    s.settimeout(timeout)
    good = 0
    for p in payloads:
        s.sendto(p, (BOARD_TUN, port))
        try:
            while True:
                d, a = s.recvfrom(2048)
                if d == p:
                    good += 1
                    break
        except socket.timeout:
            pass
    s.close()
    return good


def status():
    """The firmware's status line (inner UDP to port 4000) as a dict of counters."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind((PC_TUN, 0))
    s.settimeout(20)
    for _ in range(3):
        s.sendto(b'status?', (BOARD_TUN, 4000))
        try:
            d, _ = s.recvfrom(2048)
            s.close()
            return {k: int(v) for k, v in (w.split('=') for w in d.decode().split())}
        except socket.timeout:
            pass
    s.close()
    return {}


class Capture:
    """wireguard-go's packets to the chip, as Linux sends them on the TAP (a raw socket)."""

    def __init__(self):
        self.pkts, self.run = [], True
        self.s = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.htons(0x0003))   # ETH_P_ALL
        self.s.bind((TAP, 0))
        self.s.settimeout(0.5)
        threading.Thread(target=self._rx, daemon=True).start()

    def _rx(self):
        while self.run:
            try:
                f, addr = self.s.recvfrom(4096)
            except socket.timeout:
                continue
            if addr[2] != socket.PACKET_OUTGOING:
                continue
            if f[12:14] != b"\x08\x00":
                continue
            ip = f[14:]
            if ip[9] != 17 or socket.inet_ntoa(ip[16:20]) != BOARD_IP:
                continue
            ihl = (ip[0] & 15) * 4
            dport = struct.unpack('>H', ip[ihl + 2:ihl + 4])[0]
            if dport == PORT:
                ulen = struct.unpack('>H', ip[ihl + 4:ihl + 6])[0]
                self.pkts.append(bytes(ip[ihl + 8:ihl + ulen]))

    def of_type(self, t):
        return [p for p in self.pkts if p[0] == t]

    def stop(self):
        self.run = False


def outer_send(payloads):
    """Datagrams straight to the chip's UDP 51820, from the PC's own address (not through wg)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind((PC_IP, 0))
    for p in payloads:
        s.sendto(p, (BOARD_IP, PORT))
        time.sleep(0.05)
    s.close()


def part1(a, log):
    print('part 1: the PC starts the handshake', flush=True)
    chip = Chip(a.sim, 0, log)
    try:
        step('chip boots, X25519 self-test, public key matches wg/keys',
             chip.wait(r'listening on UDP 51820', timeout=120) and
             chip.count(re.escape(open(os.path.join(wgnet.KEYS, BOARD_PUB)).read().strip())) == 1)
        cap = Capture()
        wg_up()
        t0 = time.time()
        n = ping(1, timeout=60)
        step('first ping: wireguard-go starts the handshake, the chip answers', n == 1,
             f'{time.time() - t0:.1f} s wall incl. handshake')
        step('firmware answered one initiation, keypair confirmed by the first data',
             chip.count('handshake answered') == 1 and chip.wait('confirmed', timeout=30))
        t0 = time.time()
        n = ping(10, interval=0.5)
        step('10 pings through the tunnel (answered in the hardware)', n == 10, f'{time.time() - t0:.1f} s')
        n = ping(3, size=1392)
        step('3 pings of 1420 bytes (the tunnel MTU)', n == 3)
        sizes = [0, 1, 15, 16, 17, 100, 511, 1000, 1372]
        n = udp_echo([bytes((i * 7 + k) & 255 for k in range(sz)) for i, sz in enumerate(sizes)])
        step(f'UDP echo port 7, {len(sizes)} sizes 0..1372 bytes', n == len(sizes), f'{n}/{len(sizes)}')
        st = status()
        step('status line from the firmware (UDP 4000, the CPU path)', bool(st) and st.get('auth') == 0,
             ' '.join(f'{k}={v}' for k, v in st.items()))
        hs = wgnet.wg_show(WGIF)[0]
        step('wg show: a handshake and traffic both ways', int(hs['handshake']) > 0 and int(hs['rx']) > 0)

        # ---- hostile packets, made from wireguard-go's own
        data = cap.of_type(4)
        init = cap.of_type(1)
        step('captured wireguard-go data messages and its initiation', len(data) >= 10 and len(init) >= 1,
             f'{len(data)} data, {len(init)} init')
        base = status()
        old = data[-8:]
        outer_send(old)                                                     # replayed
        # forged: fresh counters (ahead of the window), so only the tag can refuse them
        last = data[-1]
        top = max(struct.unpack('<Q', p[8:16])[0] for p in data)
        fresh = lambda p, c: p[:8] + struct.pack('<Q', c) + p[16:]
        forged = []
        for i in range(4):
            f = bytearray(fresh(last, top + 1000 + i))
            f[16 + (i * 13) % (len(last) - 16)] ^= 0x01 << i                # one bit: ciphertext or tag
            forged.append(bytes(f))
        forged.append(fresh(last, top + 2000))                              # only the counter changed
        forged.append(fresh(last, top + 3000)[:-1])                         # a byte short of its tag
        outer_send(forged)
        trunc = [last[:n] for n in (4, 16, 20, 31)]                        # shorter than a keepalive
        outer_send(trunc)
        other = [b'\x04\x00\x00\x00' + b'\xff' * 4 + last[8:],           # unknown receiver index
                 b'\x05' + last[1:], b'\x04\x01' + last[2:],               # bad type, reserved bits
                 b'\x07' + bytes(range(200))]
        outer_send(other)
        time.sleep(3)
        st = status()
        d = {k: st.get(k, 0) - base.get(k, 0) for k in st}
        step('8 replayed data messages refused by the replay window', d.get('replay') == 8, f"replay +{d.get('replay')}")
        step('6 forged data messages (bit flips, new counter, cut tag) fail the tag', d.get('auth') == 6,
             f"auth +{d.get('auth')}")
        step('4 truncated + 4 malformed refused before any decrypt; tunnel unharmed',
             d.get('bad') == 8 and ping(3) == 3, f"bad +{d.get('bad')}")
        hs2 = wgnet.wg_show(WGIF)[0]
        step('endpoint not moved by the hostile packets (sent from another port)',
             hs2['endpoint'] == f'{BOARD_IP}:{PORT}' and ping(1) == 1)

        mark = chip.count('replayed')
        outer_send(init[:1])
        step('replayed handshake initiation refused (old timestamp)', chip.wait('initiation replayed', mark + 1, 60))
        b = bytearray(init[0]); b[120] ^= 0x80
        outer_send([bytes(b)])
        step('initiation with a wrong mac1 refused', chip.wait('initiation: bad mac1', 1, 60))
        b = bytearray(init[0]); b[50] ^= 0x01
        from wgref import add_macs  # noqa: E402  the right mac1 over the changed message
        import base64
        pub = base64.b64decode(open(os.path.join(wgnet.KEYS, BOARD_PUB)).read().strip())
        b = bytearray(add_macs(bytes(b[:116]), pub))
        outer_send([bytes(b)])
        step('initiation with a changed static key field refused (AEAD)', chip.wait("static doesn't open", 1, 60))
        b = bytearray(init[0]); b[8:40] = bytes(32)                         # ephemeral u = 0: low order
        outer_send([add_macs(bytes(b[:116]), pub)])
        step('initiation with a low-order ephemeral key refused (all-zero DH)', chip.wait('low-order ephemeral', 1, 60))
        step('still one keypair in use: ping', ping(3) == 3 and chip.count('handshake answered') == 1)
        cap.stop()

        if not a.quick:
            # wireguard-go rekeys 120 s after its handshake, when it sends (REKEY_AFTER_TIME)
            print('  ... pinging for ~130 s for wireguard-go\'s own rekey', flush=True)
            t_end = time.time() + 150
            sent = got = 0
            while time.time() < t_end and chip.count('handshake answered') < 2:
                got += ping(1, timeout=5); sent += 1
                time.sleep(1)
            for _ in range(10):
                got += ping(1, timeout=5); sent += 1
            step('wireguard-go rekeys after 120 s: answered, confirmed, pings go on',
                 chip.count('handshake answered') == 2 and chip.count('confirmed') == 2 and got >= sent - 2,
                 f'{got}/{sent} pings')
            st = status()
            step('no tag failures from the rekey', st.get('auth', 0) == 6, ' '.join(f'{k}={v}' for k, v in st.items()))
    finally:
        chip.stop()
        wgnet.wggo_down(WGIF)


def part2(a, log):
    print('part 2: the chip starts the handshake (it has a datagram to send)', flush=True)
    wg_up()                                               # a fresh peer: forgets part 1's timestamps
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind((PC_TUN, 4001))
    rx.settimeout(120)
    chip = Chip(a.sim, 0x3, log)                          # SW0 hello, SW1 a datagram every 2 s
    try:
        try:
            d, src = rx.recvfrom(2048)
        except socket.timeout:
            d, src = b'', None
        step('chip initiates; wireguard-go answers; its hello arrives through the tunnel',
             d == b'hello from the board\n' and src == (BOARD_TUN, 4001) and chip.count('handshake complete') == 1)
        n = 0
        rx.settimeout(10)
        for _ in range(3):
            try:
                if rx.recvfrom(2048)[0] == b'tick\n':
                    n += 1
            except socket.timeout:
                pass
        step('the chip\'s periodic datagrams arrive', n == 3)
        step('ping works on the keypair the chip started', ping(3) == 3)
        if not a.quick:
            print('  ... waiting ~150 s for the chip\'s own rekey', flush=True)
            ok = chip.wait(r'wg: rekey', 1, 300) and chip.wait('handshake complete', 2, 60)
            n = 0
            for _ in range(3):
                try:
                    if rx.recvfrom(2048)[0] == b'tick\n':
                        n += 1
                except socket.timeout:
                    pass
            step('the chip rekeys after 120 board seconds; datagrams go on', ok and n >= 2,
                 f'{chip.count("handshake complete")} handshakes')
            step('ping on the new keypair', ping(3) == 3)
            st = status()
            step('no tag failures after the rekey', st.get('auth', 1) == 0,
                 ' '.join(f'{k}={v}' for k, v in st.items()))
    finally:
        rx.close()
        chip.stop()
        wgnet.wggo_down(WGIF)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('sim')
    ap.add_argument('plusargs', nargs='*', help='passed to the model, e.g. +eth1x')
    ap.add_argument('--quick', action='store_true')
    ap.add_argument('--log', default='wg_soc_console.log')
    ap.add_argument('--part', type=int, default=0, help='run only part 1 or 2')
    a = ap.parse_args()
    MODEL_ARGS.extend(a.plusargs)
    if os.geteuid() != 0:
        sys.exit('wg-soc: needs root (TAP and TUN devices)')
    setup_tap()
    with open(a.log, 'w') as log:
        if a.part != 2:
            part1(a, log)
        if a.part != 1:
            part2(a, log)
    fails = [n for n, ok in results if not ok]
    print(f'wg-soc: {len(results) - len(fails)}/{len(results)} passed (console in {a.log})')
    sys.exit(1 if fails else 0)


if __name__ == '__main__':
    main()
