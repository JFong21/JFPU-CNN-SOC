"""host/llm_chat.py without a board (pytest): the protocol against a fake fw/llmchat.c.

The fake board answers 'S', 'L' and 'G' as the firmware does (with a fixed story; the real
firmware's text is checked by make llm-chat-test), so these check the PC side alone:
the vocabulary and checksum agree with the firmware's headers, prompts are cleaned, a load sends
the whole image and checks the board's checksum, a story arrives character by character and its
stats line is read, a stop request goes out (Ctrl-C too), and "#err" replies raise.
"""
import os
import re
import struct
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import llm_chat  # noqa: E402


def test_vocab_matches_firmware():
    s = open(os.path.join(REPO, 'fw', 'llm_params.h')).read()
    m = re.search(r'LLM_CHARS\[LLM_V \+ 1\] = "(.*)";', s)
    assert m.group(1).encode().decode('unicode_escape') == llm_chat.VOCAB


def test_checksum_matches_firmware_header():
    data = llm_chat.image_bytes(llm_chat.DEFAULT_MODEL)
    h = open(os.path.join(REPO, 'fw', 'llm_sum.h')).read()
    assert int(re.search(r'LLM_IMAGE_SUM (0x[0-9a-f]+)u', h).group(1), 16) == llm_chat.checksum(data)
    assert int(re.search(r'LLM_IMAGE_BYTES (0x[0-9a-f]+)', open(os.path.join(REPO, 'fw', 'llm_params.h')).read()) \
        .group(1), 16) == len(data)


def test_clean_prompt():
    assert llm_chat.clean_prompt('ROMEO:') == ('ROMEO:\n', False)
    assert llm_chat.clean_prompt('Is it 2 "o\'clock"?') == ("Is it  o'clock?", True)
    assert llm_chat.clean_prompt('') == ('', False)


class FakeBoard:
    """fw/llmchat.c's replies, byte for byte, to what the PC writes."""

    def __init__(self, story='\nFirst Citizen:\nWe are accounted poor.', stop_after=None, mem=None):
        self.out = bytearray(b'' if mem else b'llmchat: no model in DDR2, run host/llm_chat.py --load\n')
        self.inp = bytearray()
        self.mem = bytearray(mem or b'')
        self.story = story
        self.stop_after = stop_after
        self.timeout = 1
        self.writes = []
        self.gen = None

    def write(self, b):
        self.writes.append(bytes(b))
        self.inp += b
        self.step()

    def step(self):
        while self.inp:
            if self.gen is not None:              # writing: any byte is the stop request
                self.inp.pop(0)
                self.gen['stop'] = True
                continue
            c = chr(self.inp[0])
            if c == 'S':
                del self.inp[:1]
                s = llm_chat.checksum(bytes(self.mem))
                self.out += b'#sum %08x %s\n' % (s, b'ok' if self.ok() else b'bad')
            elif c == 'L':
                if len(self.inp) < 5:
                    return
                n = struct.unpack('<I', self.inp[1:5])[0]
                if len(self.inp) < 5 + n:
                    return
                self.mem[:n] = self.inp[5:5 + n]
                del self.inp[:5 + n]
                self.out += b'#load %08x %s\n' % (llm_chat.checksum(bytes(self.mem[:n])), b'ok' if self.ok() else b'bad')
            elif c == 'G':
                if 0 not in self.inp[8:]:
                    return
                end = self.inp.index(0, 8)
                n = struct.unpack('<H', self.inp[2:4])[0]
                del self.inp[:end + 1]
                if not self.ok():
                    self.out += b'#err nomodel\n'
                else:
                    self.gen = {'text': self.story[:n], 'i': 0, 'stop': False}
            else:
                del self.inp[:1]

    def ok(self):
        return self.mem == self.good

    def read(self, n=1):
        if not self.out and self.gen is not None:
            g = self.gen
            if g['i'] < len(g['text']) and not g['stop']:
                self.out += g['text'][g['i']].encode()
                g['i'] += 1
            else:
                self.out += b'\x04#stats chars %d cycles %d per_char 400000 engine 1 slides 0%s\n' % (
                    g['i'], g['i'] * 500000, b' stopped' if g['stop'] else b'')
                self.gen = None
        b, self.out[:] = bytes(self.out[:n]), self.out[n:]
        return b


@pytest.fixture
def image():
    return bytes(range(256)) * 64


def test_load_then_story(image):
    fb = FakeBoard()
    fb.good = image
    b = llm_chat.Board(fb, out=open(os.devnull, 'w'))
    assert b.line('llmchat:').startswith('llmchat: no model')
    assert b.sum()[1] is False
    with pytest.raises(RuntimeError, match='nomodel'):
        b.generate('ROMEO:\n', 5, 1)
    assert b.load(image, progress=False) is True
    assert b'L' + struct.pack('<I', len(image)) in fb.writes
    got = []
    text, st = b.generate('ROMEO:\n', 20, 7, emit=got.append)
    assert text == fb.story[:20] and ''.join(got) == text
    assert st == {'chars': 20, 'cycles': 10_000_000, 'per_char': 400000, 'engine': 1, 'slides': 0, 'stopped': False}
    g = fb.writes[-1]
    assert g[:8] == b'G' + struct.pack('<BHI', 0, 20, 7) and g.endswith(b'ROMEO:\n\0')


def test_stop(image):
    fb = FakeBoard(mem=image)
    fb.good = image
    b = llm_chat.Board(fb, out=open(os.devnull, 'w'))
    got = []
    text, st = b.generate('KING:\n', 100, 3, greedy=True, soft=True, emit=got.append, stop=lambda: len(got) >= 4)
    assert st['stopped'] and 4 <= st['chars'] <= 6 and fb.writes[0][1] == 3
    assert fb.writes[-1] == b'x'


def test_bad_checksum_raises(image):
    fb = FakeBoard()
    fb.good = image
    real = fb.step

    def lossy():                                  # the line drops a byte: the board's sum differs
        if fb.inp[:1] == b'L' and len(fb.inp) >= 5 + len(image):
            fb.inp[100] ^= 1
        real()
    fb.step = lossy
    b = llm_chat.Board(fb, out=open(os.devnull, 'w'))
    with pytest.raises(RuntimeError, match='bytes were lost'):
        b.load(image, progress=False)


def test_prompt_is_cut_to_the_firmware_buffer(image):
    fb = FakeBoard(mem=image)
    fb.good = image
    b = llm_chat.Board(fb, out=open(os.devnull, 'w'))
    b.generate('A' * 400 + 'B', 1, 1)
    assert fb.writes[0][8:] == b'A' * 254 + b'B\0'


def test_ctrl_c_sends_the_stop_byte(image):
    """Ctrl-C while the board writes: the stop byte goes out and the story ends normally (no
    KeyboardInterrupt out of generate, wherever in the loop the signal lands)."""
    import signal
    fb = FakeBoard(mem=image)
    fb.good = image
    b = llm_chat.Board(fb, out=open(os.devnull, 'w'))
    got = []

    def emit(ch):
        got.append(ch)
        if len(got) == 3:
            signal.raise_signal(signal.SIGINT)
    text, st = b.generate('KING:\n', 100, 3, emit=emit)
    assert st['stopped'] and 3 <= st['chars'] <= 5 and fb.writes[-1] == b'x'
    assert signal.getsignal(signal.SIGINT) is signal.default_int_handler


def test_load_timeout_explains(image):
    """The board dropped a load whose bytes stopped coming ("#err timeout")."""
    fb = FakeBoard()
    fb.good = image
    real = fb.step

    def short():
        if fb.inp[:1] == b'L' and len(fb.inp) >= 5 + len(image):
            del fb.inp[:]
            fb.out += b'#err timeout\n'
        real()
    fb.step = short
    b = llm_chat.Board(fb, out=open(os.devnull, 'w'))
    with pytest.raises(RuntimeError, match='dropped the load'):
        b.load(image, progress=False)
