"""The PC side of the learning build without a board (pytest, guide 51).

A fake fw/learn.c answers 'P', 'I', 'T', 'L', 'W', 'U' and 'X' over a fake serial port (its
"network" is a stand-in: the real numbers are checked by make learn-test and make
learn-board-test), so these check host/learn_digits.py and host/draw_digit.py alone:
  - the layer checksum is the firmware's (learn/ml/learn_export.py, which fw/learn.c matches)
  - a profile file round-trips; a damaged one, another version or a bad label is refused; only
    the newest 33 digits are kept
  - upload sends what 'U' expects and checks the board's checksum; restore = forget, upload,
    teach again; save/restore through the CLI
  - draw_digit's teach/learn/save/restore/forget (the window's widgets stubbed): the digits it
    keeps follow the board's 33 slots, learn reports before/after on them and saves the profile,
    restore puts layer and digits back, forget keeps the file
"""
import os
import struct
import sys
import types

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(REPO, 'learn', 'model'))
import learn_digits as ld  # noqa: E402


def feat(px):
    return (np.asarray(px, dtype=np.int64).reshape(-1)[:400] >> 1)


class FakeFirmware:
    """fw/learn.c's protocol on a byte stream, with a toy layer."""

    def __init__(self):
        rng = np.random.default_rng(0)
        self.W0 = rng.integers(-3000, 3000, (10, 400))
        self.B0 = rng.integers(-10000, 10000, 10)
        self.forget()
        self.inbuf, self.out = b'', b''
        self.timeout = 1.0
        self.uploads = 0

    def forget(self):
        self.W, self.B = self.W0.copy(), self.B0.copy()
        self.slots, self.next = [], 0

    def scores(self, px):
        return [int(v) for v in (self.B + self.W @ feat(px)) >> 7]

    # serial-port side
    def write(self, b):
        self.inbuf += bytes(b)
        while self.step():
            pass

    def read(self, n=1):
        r, self.out = self.out[:n], self.out[n:]
        return r

    def reset_input_buffer(self):
        self.out = b''

    def close(self):
        pass

    def need(self, n):
        return len(self.inbuf) >= n

    def step(self):
        if not self.inbuf:
            return False
        c = self.inbuf[0:1]
        if c == b'P':
            self.inbuf = self.inbuf[1:]
            self.out += b'pODL1'
        elif c == b'X':
            self.inbuf = self.inbuf[1:]
            self.forget()
            self.out += b'x'
        elif c == b'W':
            self.inbuf = self.inbuf[1:]
            self.out += b'w' + self.W.astype('<i2').tobytes() + self.B.astype('<i4').tobytes()
        elif c == b'I':
            if not self.need(786):
                return False
            px = np.frombuffer(self.inbuf[1:785], np.uint8)
            self.inbuf = self.inbuf[786:]
            sc = self.scores(px)
            self.out += b'R' + bytes([int(np.argmax(sc))]) + struct.pack('<10i', *sc) + struct.pack('<4I', 1, 2, 3, 4)
        elif c == b'T':
            if not self.need(787):
                return False
            y, px, s = self.inbuf[1], np.frombuffer(self.inbuf[2:786], np.uint8), self.inbuf[786]
            self.inbuf = self.inbuf[787:]
            if s != int(px.sum()) & 0xFF:
                self.out += b'E\x01'
                return True
            if y > 9:
                self.out += b'E\x06'
                return True
            pred = int(np.argmax(self.scores(px)))
            if len(self.slots) < 33:
                self.slots.append((y, px.copy()))
                slot = 30 + len(self.slots) - 1
            else:
                slot = 30 + self.next
                self.slots[self.next] = (y, px.copy())
            self.next = (self.next + 1) % 33
            self.out += bytes([ord('t'), slot, pred, len(self.slots)])
        elif c == b'L':
            if not self.need(3):
                return False
            self.inbuf = self.inbuf[3:]
            if not self.slots:
                self.out += b'E\x07'
                return True
            for y, px in self.slots:            # a toy update: push the right class up
                self.W[y] = np.clip(self.W[y] + (feat(px) << 3), -32768, 32767)
            self.out += b'l' + struct.pack('<4I', 879 * len(self.slots), len(self.slots), len(self.slots),
                                           ld.layer_cksum(self.W, self.B))
        elif c == b'U':
            if not self.need(1 + 8044):
                return False
            p = self.inbuf[1:8045]
            self.inbuf = self.inbuf[8045:]
            W = np.frombuffer(p[:8000], '<i2').reshape(10, 400).astype(np.int64)
            B = np.frombuffer(p[8000:8040], '<i4').astype(np.int64)
            ck = ld.layer_cksum(W, B)
            if ck != int.from_bytes(p[8040:], 'little'):
                self.out += b'E\x01'
                return True
            self.W, self.B = W, B
            self.uploads += 1
            self.out += b'u' + ck.to_bytes(4, 'little')
        else:
            self.inbuf = self.inbuf[1:]
            self.out += b'E\x04'
        return True


def board():
    fw = FakeFirmware()
    b = ld.LearnBoard.__new__(ld.LearnBoard)
    b.s = fw
    assert b.ping() == 'ODL1'
    return b, fw


def digit(seed, label):
    rng = np.random.default_rng(seed)
    px = rng.integers(0, 256, 784).astype(np.uint8)
    px[label * 30:(label + 1) * 30] = 255            # something the toy layer can learn from
    return px


def test_cksum_is_firmwares():
    import learn_export          # learn/ml: fw/learn.c's layer_cksum, checked there against the RTL
    rng = np.random.default_rng(5)
    for _ in range(5):
        W = rng.integers(-32768, 32768, (10, 400))
        B = rng.integers(-2**31, 2**31, 10)
        assert ld.layer_cksum(W, B) == learn_export.layer_cksum(W, B)


@pytest.fixture(autouse=True)
def ml_path():
    sys.path.insert(0, os.path.join(REPO, 'learn', 'ml'))
    yield


def test_profile_round_trip(tmp_path):
    rng = np.random.default_rng(1)
    W = rng.integers(-32768, 32768, (10, 400))
    B = rng.integers(-2**31, 2**31, 10)
    imgs = [digit(i, i % 10) for i in range(40)]
    labs = [i % 10 for i in range(40)]
    p = str(tmp_path / 'p.npz')
    ld.save_profile(p, W, B, imgs, labs)
    W2, B2, i2, l2 = ld.load_profile(p)
    assert (W2 == W).all() and (B2 == B).all()
    assert len(i2) == 33 and (i2.reshape(33, -1) == np.array(imgs[-33:])).all() and list(l2) == labs[-33:]
    assert not os.path.exists(p + '.tmp.npz')
    ld.save_profile(p, W, B)                         # the layer alone (learn_digits.py save)
    assert len(ld.load_profile(p)[2]) == 0


def test_profile_refused(tmp_path):
    W, B = np.zeros((10, 400), int), np.zeros(10, int)
    p = str(tmp_path / 'p.npz')
    ld.save_profile(p, W, B, [digit(0, 1)], [1])
    d = dict(np.load(p))
    d['W'] = d['W'].copy()
    d['W'][3, 7] += 1
    np.savez(str(tmp_path / 'bad.npz'), **d)
    with pytest.raises(ValueError, match='checksum'):
        ld.load_profile(str(tmp_path / 'bad.npz'))
    d = dict(np.load(p))
    d['version'] = 99
    np.savez(str(tmp_path / 'v.npz'), **d)
    with pytest.raises(ValueError, match='version'):
        ld.load_profile(str(tmp_path / 'v.npz'))
    d = dict(np.load(p))
    d['lab'] = np.array([12], np.uint8)
    np.savez(str(tmp_path / 'l.npz'), **d)
    with pytest.raises(ValueError, match='label'):
        ld.load_profile(str(tmp_path / 'l.npz'))
    with pytest.raises(ValueError, match='int16'):
        ld.layer_bytes(np.full((10, 400), 40000), B)


def test_upload_and_restore():
    b, fw = board()
    rng = np.random.default_rng(2)
    W = rng.integers(-32768, 32768, (10, 400))
    B = rng.integers(-2**31, 2**31, 10)
    assert b.upload(W, B) == ld.layer_cksum(W, B)
    W2, B2 = b.weights()
    assert (W2 == W).all() and (B2 == B).all()
    imgs = [digit(i, i % 10) for i in range(5)]
    b.teach(imgs[0], 0)
    n = b.restore(W, B, imgs, [i % 10 for i in range(5)])
    assert n == 5 and [y for y, _ in fw.slots] == [0, 1, 2, 3, 4]       # forgot the old digit first
    assert (fw.W == W).all()                         # teaching didn't change the layer


def test_upload_checks_board_checksum():
    b, fw = board()

    def lying_step(orig=fw.step):
        r = orig()
        if fw.out.startswith(b'u'):
            fw.out = b'u' + (1).to_bytes(4, 'little')
        return r
    fw.step = lying_step
    with pytest.raises(RuntimeError, match='checksum'):
        b.upload(fw.W0, fw.B0)


def test_cli_save_restore(tmp_path):
    b, fw = board()
    b.teach(digit(1, 3), 3)
    b.learn()
    W, B = b.weights()
    p = str(tmp_path / 'cli.npz')
    ld.cmd_save(b, types.SimpleNamespace(file=p))
    b.forget()
    ld.cmd_restore(b, types.SimpleNamespace(file=p))
    assert (fw.W == W).all() and (fw.B == B).all()


class Label:
    def __init__(self):
        self.text = ''

    def configure(self, text=None, image=None):
        if text is not None:
            self.text = text


def app(tmp_path):
    import draw_digit
    b, fw = board()
    a = draw_digit.App.__new__(draw_digit.App)
    a.board, a.strokes, a.last_px = b, [], None
    a.profile = str(tmp_path / 'mine.npz')
    a.taught = []
    a.profile_ok = True
    a.pred, a.status = Label(), Label()
    return a, b, fw


def test_app_teach_learn_save_restore(tmp_path):
    a, b, fw = app(tmp_path)
    for i in range(36):                              # past the board's 33 slots
        a.last_px = digit(100 + i, i % 10)
        a.teach(i % 10)
        assert ('oldest was dropped' in a.status.text) == (i >= 33), (i, a.status.text)
    assert len(a.taught) == 33 and len(fw.slots) == 33
    assert [y for _, y in a.taught] == [i % 10 for i in range(3, 36)]
    assert 'oldest was dropped' in a.status.text
    a.last_px = digit(999, 7)
    a.learn()
    assert 'Your 33 digits:' in a.status.text and 'Saved to mine.npz' in a.status.text, a.status.text
    before, after = [int(t.split()[0]) for t in a.status.text.split('digits: ')[1].split(', ')]
    assert after >= before
    assert a.pred.text == str(int(np.argmax(fw.scores(a.last_px))))
    W, B, imgs, labs = ld.load_profile(a.profile)
    assert (W == fw.W).all() and len(imgs) == 33
    a.forget()
    assert a.taught == [] and fw.slots == [] and os.path.exists(a.profile)
    assert (fw.W == fw.W0).all()
    a.restore()
    assert (fw.W == W).all() and len(fw.slots) == 33 and len(a.taught) == 33
    assert 'Restored' in a.status.text


def test_app_needs_learning_build(tmp_path):
    a, b, fw = app(tmp_path)
    a.board = object()                               # e.g. fw/infer.c's plain Board
    a.last_px = digit(1, 1)
    a.teach(1)
    a.learn()
    a.restore()
    assert 'learning build' in a.status.text and fw.slots == []


def test_app_keeps_earlier_profile(tmp_path):
    """After a power cycle the first L must not overwrite the learning saved last time."""
    a, b, fw = app(tmp_path)
    W0 = fw.W.copy() + 1
    ld.save_profile(a.profile, W0, fw.B, [digit(1, 1)], [1])
    a.profile_ok = False                             # what __init__ sets when the file exists
    a.last_px = digit(2, 2)
    a.teach(2)
    a.learn()
    assert 'Not saved' in a.status.text, a.status.text
    assert (ld.load_profile(a.profile)[0] == W0).all()
    a.save()                                         # S: the person chose to overwrite
    assert (ld.load_profile(a.profile)[0] == fw.W).all()
    a.learn()
    assert 'Saved to mine.npz' in a.status.text
