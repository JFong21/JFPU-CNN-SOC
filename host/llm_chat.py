#!/usr/bin/env python3
"""Chat with the tiny language model on the Nexys A7 board (guide 47).

The board runs fw/llmchat.c on board/nexys_a7_llm_top.sv. This program loads the model into the
board's DDR2 when it isn't there yet (DDR2 starts empty after programming the FPGA; ~9 s), then
sends your prompt and prints the story as the board writes it, a character at a time.

    python host/llm_chat.py                          # finds the board, asks for prompts
    python host/llm_chat.py --port COM6 --chars 600
    python host/llm_chat.py --prompt "ROMEO:" --seed 7 --greedy
    python host/llm_chat.py --port socket://127.0.0.1:5556 --timeout 900   # the Verilator model:
                                                     # make run PROG=llmchat (DDR2 empty, ~5 min load)

At the prompt: type a line (a play's speaker, like ROMEO:, or the start of a line); an empty line
goes on with the story so far; Ctrl-C while it writes stops it; Ctrl-D or "quit" leaves.
A prompt ending in ':' gets a newline after it, the way speakers' names stand in the play.
The model knows 65 characters (no digits but 3, no quotes or brackets); others are left out.
"""
import argparse
import os
import random
import signal
import struct
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
DEFAULT_MODEL = os.path.join(REPO, 'mem', 'llm', 'model.hex')
# the model's characters, LLM_CHARS in fw/llm_params.h (host/test_llm_chat.py checks they agree)
VOCAB = "\n !$&',-.3:;?ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz"
PROMPT_MAX = 255            # fw/llmchat.c keeps the last 255 bytes
EOT = b'\x04'


def image_bytes(path):
    """mem/llm/model.hex: one 128-bit word per line, the line's last two digits byte 0."""
    out = bytearray()
    for line in open(path):
        line = line.strip()
        if len(line) == 32:
            out += bytes.fromhex(line)[::-1]
    return bytes(out)


def checksum(data):
    """fw/ddrboot.c's checksum, as fw/llmchat.c computes it over DDR2."""
    s = 0
    for i in range(0, len(data) - len(data) % 4, 4):
        s = ((((s << 1) | (s >> 31)) & 0xFFFFFFFF) + int.from_bytes(data[i:i + 4], 'little')) & 0xFFFFFFFF
    return s


def clean_prompt(text):
    """The characters the model knows; a trailing ':' (a speaker) gets its newline."""
    kept = ''.join(c for c in text if c in VOCAB)
    if kept.endswith(':'):
        kept += '\n'
    return kept, len(kept.rstrip('\n')) != len(text.rstrip('\n'))


class Board:
    """fw/llmchat.c's protocol over a pyserial port (or anything with read/write/timeout)."""

    def __init__(self, port, out=sys.stdout):
        self.port = port
        self.out = out

    def line(self, prefix, timeout=30.0):
        """Read lines until one starts with prefix; other text (the banner) is shown."""
        buf, end = b'', time.time() + timeout
        while time.time() < end:
            b = self.port.read(1)
            if not b:
                continue
            if b == b'\n':
                text = buf.decode('latin-1')
                if text.startswith(prefix):
                    return text
                if text.startswith('#err'):
                    raise RuntimeError('board: ' + text)
                if text:
                    print('board: ' + text, file=self.out)
                buf = b''
            else:
                buf += b
        raise TimeoutError(f'no "{prefix}" from the board (is fw/llmchat.c running, at this baud rate?)')

    def drain(self, secs=0.3):
        old, self.port.timeout = self.port.timeout, secs
        seen = b''
        while True:
            b = self.port.read(4096)
            if not b:
                break
            seen += b
        self.port.timeout = old
        for text in seen.decode('latin-1').splitlines():
            if text.strip():
                print('board: ' + text, file=self.out)

    def sum(self):
        """(DDR2's image checksum, whether it is the good model)"""
        self.port.write(b'S')
        f = self.line('#sum').split()
        return int(f[1], 16), f[2] == 'ok'

    def load(self, data, progress=True, timeout=None):
        """Send the image to DDR2 byte 0. Returns whether the board now has a good model."""
        self.port.write(b'L' + struct.pack('<I', len(data)))
        step = 16384
        t0 = time.time()
        for i in range(0, len(data), step):
            self.port.write(data[i:i + step])
            if progress:
                done = min(i + step, len(data))
                print(f'\rloading the model into DDR2: {done * 100 // len(data):3d}%', end='', file=self.out)
                self.out.flush()
        try:
            f = self.line('#load', timeout=timeout or 60 + len(data) / 20000).split()
        except RuntimeError as e:               # "#err timeout": the board got fewer bytes
            raise RuntimeError(f'{e}: bytes were lost on the line, so the board dropped the load; '
                               'run this again (it sends the model again)') from None
        if progress:
            print(f' ({time.time() - t0:.1f} s)', file=self.out)
        if int(f[1], 16) != checksum(data):
            raise RuntimeError(f'the board stored checksum {f[1]}, the file has {checksum(data):08x}: '
                               'bytes were lost on the line, try again (or a lower --baud on both sides)')
        return f[2] == 'ok'

    def generate(self, prompt, n, seed, greedy=False, soft=False, emit=None, stop=None):
        """Send a prompt; emit(ch) for every character as it arrives. stop() returning True sends
        the stop byte. Returns (text, stats dict)."""
        flags = (1 if greedy else 0) | (2 if soft else 0)
        p = prompt.encode('ascii')[-PROMPT_MAX:]
        self.port.write(b'G' + struct.pack('<BHI', flags, n, seed & 0xFFFFFFFF) + p + b'\0')
        text, sent_stop = bytearray(), False
        # Ctrl-C: a flag the loop turns into the stop byte. A KeyboardInterrupt could land anywhere
        # in the loop (on Windows never inside the serial read), end the program and leave the
        # board writing on its own.
        ctrl_c = []
        try:
            old_int = signal.signal(signal.SIGINT, lambda *_: ctrl_c.append(1))
        except ValueError:                      # not the main thread: no Ctrl-C handling
            old_int = None
        old, self.port.timeout = self.port.timeout, 0.1
        last = time.time()
        try:
            while True:
                if not sent_stop and (ctrl_c or (stop and stop())):
                    self.port.write(b'x')
                    sent_stop = True
                b = self.port.read(1)
                if not b:
                    if time.time() - last > 60:
                        raise TimeoutError('the board stopped sending')
                    continue
                last = time.time()
                if b == EOT:
                    break
                if b == b'#' and not text:          # "#err nomodel" instead of a story
                    raise RuntimeError('board: #' + self.line('').strip())
                text += b
                if emit:
                    emit(b.decode('latin-1'))
        finally:
            self.port.timeout = old
            if old_int is not None:
                signal.signal(signal.SIGINT, old_int)
        f = self.line('#stats').split()
        stats = {f[i]: int(f[i + 1]) for i in range(1, len(f) - 1, 2) if f[i + 1].isdigit()}
        stats['stopped'] = f[-1] == 'stopped'
        return text.decode('latin-1'), stats


def open_board(a):
    import serial
    port = a.port
    if not port:
        sys.path.insert(0, HERE)
        from detect_cam import find_port
        port = find_port()
    return serial.serial_for_url(port, a.baud, timeout=1)


def ensure_model(board, a):
    s, ok = board.sum()
    if ok and not a.load:
        print(f'model in DDR2 (checksum {s:08x})')
        return
    data = image_bytes(a.model)
    print(f'{"reloading" if ok else "no model in DDR2 yet"}: sending {a.model} ({len(data)} bytes)')
    if not board.load(data, timeout=a.timeout):
        sys.exit('the board does not see a good model after the load (another model file than '
                 'the firmware was built for? rebuild fw/llmchat.c: make fw)')


def story(board, a, prompt, seed, echo=True):
    """One story from prompt, printed as it arrives (the prompt too, unless echo is False: going
    on from text already on the screen). Returns the text written."""
    def emit(ch):
        sys.stdout.write(ch)
        sys.stdout.flush()

    if echo:
        sys.stdout.write(prompt)
        sys.stdout.flush()
    text, st = board.generate(prompt, a.chars, seed, a.greedy, a.soft, emit)
    cps = st['chars'] * a.clk_mhz * 1e6 / st['cycles'] if st.get('cycles') else 0
    print(f'\n[{st.get("chars", 0)} characters, {cps:.0f} per second on the board, '
          f'context slid {st.get("slides", 0)} times{", stopped" if st["stopped"] else ""}]')
    return text


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--port', help='serial port or socket://host:port (default: find the board)')
    ap.add_argument('--baud', type=int, default=1_000_000)
    ap.add_argument('--model', default=DEFAULT_MODEL, help='the image to load (mem/llm/model.hex)')
    ap.add_argument('--load', action='store_true', help='send the model even if DDR2 has it')
    ap.add_argument('--chars', type=int, default=400, help='characters per answer (max 65535)')
    ap.add_argument('--seed', type=int, help='sampling seed (default: a new one every prompt)')
    ap.add_argument('--greedy', action='store_true', help='always the likeliest character')
    ap.add_argument('--soft', action='store_true', help='every product on the CPU (~10x slower)')
    ap.add_argument('--prompt', help='write one story from this prompt and quit')
    ap.add_argument('--timeout', type=float, default=120,
                    help='seconds to wait for the load to finish (the Verilator model needs ~900)')
    ap.add_argument('--clk-mhz', type=float, default=100, help='the board clock, for characters per second')
    a = ap.parse_args()
    a.chars = max(1, min(a.chars, 65535))

    board = Board(open_board(a))
    board.port.write(b'x')      # a board still writing a story (an earlier run that was killed) stops;
    board.drain()               # an idle one ignores the byte
    ensure_model(board, a)
    rng = random.Random()

    def seed():
        return a.seed if a.seed is not None else rng.randrange(1, 1 << 32)

    if a.prompt is not None:
        p, dropped = clean_prompt(a.prompt.replace('\\n', '\n'))
        if dropped:
            print('(left out characters the model does not know)', file=sys.stderr)
        story(board, a, p or '\n', seed())
        return

    print('Type a prompt (e.g. ROMEO:), an empty line to go on, Ctrl-C to stop it writing, "quit" to leave.')
    so_far = ''
    while True:
        try:
            line = input('\nprompt> ')
        except (EOFError, KeyboardInterrupt):
            print()
            return
        if line.strip() == 'quit':
            return
        if line == '' and so_far:
            # go on: the end of the story so far is the prompt, and the new text follows it
            so_far += story(board, a, so_far[-PROMPT_MAX:], seed(), echo=False)
            continue
        p, dropped = clean_prompt(line)
        if dropped:
            print('(left out characters the model does not know)')
        p = p or '\n'
        so_far = p + story(board, a, p, seed(), echo=False)     # the prompt is on the screen already


if __name__ == '__main__':
    main()
