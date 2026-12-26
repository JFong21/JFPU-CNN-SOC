#!/usr/bin/env python3
"""Draw a digit with the mouse; the CNN SoC on the board classifies it.

  python host/draw_digit.py              # finds the Nexys A7's USB serial port
  python host/draw_digit.py --port COM5

Every time the pen lifts, the drawing goes through the same steps that made MNIST
(fit a 20x20 box, centre by centre of mass in 28x28) and over the UART to fw/infer.c.
The board shows the prediction on digit 0 of the 7-segment display and replies with
the scores, which appear here too. Needs pyserial, numpy and Pillow.

With the learning build (fw/learn.c, guides 50 and 51) on the board, more keys teach it your
handwriting: 0-9 tells it the last drawing was that digit, L trains on what you taught
(plus the 30 rehearsal digits in its ROM), X forgets it all (back to the shipped weights).
After each L the tool checks your taught digits before and after, redraws its guess for the last
drawing, and saves what the board learned (layer + your digits) to the profile file; R puts that
file back on the board (it forgets everything when it loses power), S saves it by hand.

  python host/draw_digit.py --profile mine.npz     # default: ~/jfpu_learned_digits.npz
"""
import argparse
import os
import sys

import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cnn_host import Board, CLK_HZ
from learn_digits import LearnBoard, MAX_KEPT, load_profile, save_profile

# In tenths of an MNIST pixel, so 180 + 25 fills the 20 pixel box with a 2.5 pixel stroke.
# The stroke is redrawn at this width, so a small drawing isn't a fat one after scaling.
DIGIT_SPAN, PEN = 180, 25
MIN_SPAN = 10           # canvas pixels; anything smaller is a stray click, not a digit
FTDI_VID = 0x0403
DEFAULT_PROFILE = os.path.join(os.path.expanduser('~'), 'jfpu_learned_digits.npz')


def strokes_to_bitmap(strokes):
    """strokes: lists of (x, y) in any units. Returns a white-on-black PIL image."""
    pts = np.array([p for s in strokes for p in s], dtype=float)
    origin = pts.min(axis=0)
    scale = DIGIT_SPAN / max(np.ptp(pts, axis=0).max(), 1.0)
    size = DIGIT_SPAN + 2 * PEN
    img = Image.new('L', (size, size))
    d = ImageDraw.Draw(img)
    for s in strokes:
        xy = [tuple((np.array(p) - origin) * scale + PEN) for p in s]
        d.line(xy, fill=255, width=PEN, joint='curve')
        for x, y in (xy[0], xy[-1]):        # round the ends; also makes a lone click a dot
            d.ellipse((x - PEN / 2, y - PEN / 2, x + PEN / 2, y + PEN / 2), fill=255)
    return img


def fit_mnist(bitmap):
    """White-on-black PIL 'L' image -> 28x28 uint8, the way MNIST itself was made."""
    box = bitmap.getbbox()
    if box is None:
        return np.zeros((28, 28), dtype=np.uint8)
    digit = bitmap.crop(box)
    k = 20 / max(digit.size)
    digit = digit.resize((max(1, round(digit.width * k)), max(1, round(digit.height * k))), Image.LANCZOS)
    a = np.asarray(digit, dtype=float)
    cy = (a.sum(axis=1) * np.arange(a.shape[0])).sum() / a.sum()
    cx = (a.sum(axis=0) * np.arange(a.shape[1])).sum() / a.sum()
    # image centre is 13.5; a very lopsided digit stops at the edge rather than being cut off
    left = int(np.clip(round(13.5 - cx), 0, 28 - digit.width))
    top = int(np.clip(round(13.5 - cy), 0, 28 - digit.height))
    out = Image.new('L', (28, 28))
    out.paste(digit, (left, top))
    return np.asarray(out, dtype=np.uint8)


def preprocess(strokes):
    return fit_mnist(strokes_to_bitmap(strokes))


def find_port():
    from serial.tools import list_ports
    com = [p.device for p in list_ports.comports() if p.vid == FTDI_VID]
    if not com:
        raise RuntimeError('no Nexys A7 USB serial port found: is it plugged in and on?')
    # with two ports the UART is the higher-numbered one (the other is JTAG)
    return max(com, key=lambda d: (len(d), d))


def open_board(port, baud=1_000_000, timeout=1.0):
    board = Board(port or find_port(), baud, timeout)
    try:
        if board.ping() == 'ODL1':
            board.__class__ = LearnBoard        # the learning build: teach/learn/forget too
    except (OSError, RuntimeError):
        board.s.close()
        raise
    return board


class App:
    SIZE, SHOW = 336, 140      # drawing canvas, and the 28x28 preview

    def __init__(self, root, connect, profile=DEFAULT_PROFILE):
        import tkinter as tk
        self.tk_image = None
        self.connect, self.board, self.strokes, self.last_px = connect, None, [], None
        self.profile = profile
        # An L saves on its own only once this window owns the file: there was none, or it was
        # loaded (R) or written (S) here. Otherwise the first L after a power cycle would
        # overwrite the learning saved last time before R could bring it back.
        self.profile_ok = not os.path.exists(profile)
        self.taught = []            # (pixels, label) the board keeps, oldest first (as its slots)
        root.title('CNN SoC digit')
        self.canvas = tk.Canvas(root, width=self.SIZE, height=self.SIZE, bg='black',
                                highlightthickness=0, cursor='crosshair')
        self.canvas.grid(row=0, column=0, rowspan=3, padx=8, pady=8)
        self.canvas.bind('<ButtonPress-1>', self.pen_down)
        self.canvas.bind('<B1-Motion>', self.pen_move)
        self.canvas.bind('<ButtonRelease-1>', self.pen_up)
        self.pred = tk.Label(root, text='-', font=('TkDefaultFont', 72, 'bold'))
        self.pred.grid(row=0, column=1, padx=8)
        tk.Label(root, text='What the CNN sees:').grid(row=1, column=1, sticky='s')
        self.preview = tk.Label(root, bg='black')
        self.preview.grid(row=2, column=1, padx=8, sticky='n')
        tk.Button(root, text='Clear (C)', command=self.clear).grid(row=3, column=1, pady=4)
        root.bind('c', lambda e: self.clear())
        for d in range(10):
            root.bind(str(d), lambda e, d=d: self.teach(d))
        root.bind('l', lambda e: self.learn())
        root.bind('x', lambda e: self.forget())
        root.bind('s', lambda e: self.save())
        root.bind('r', lambda e: self.restore())
        self.status = tk.Label(root, text='Draw a digit', anchor='w', justify='left', wraplength=self.SIZE)
        self.status.grid(row=3, column=0, sticky='w', padx=8, pady=4)
        self.show_preview(np.zeros((28, 28), dtype=np.uint8))

    def show_preview(self, px):
        from PIL import ImageTk
        big = Image.fromarray(px).resize((self.SHOW, self.SHOW), Image.NEAREST)
        self.tk_image = ImageTk.PhotoImage(big)     # tkinter keeps no reference of its own
        self.preview.configure(image=self.tk_image)

    def pen_down(self, e):
        self.strokes.append([(e.x, e.y)])

    def pen_move(self, e):
        x0, y0 = self.strokes[-1][-1]
        self.canvas.create_line(x0, y0, e.x, e.y, fill='white', width=28, capstyle='round')
        self.strokes[-1].append((e.x, e.y))

    def pen_up(self, e):
        pts = np.array([p for s in self.strokes for p in s])
        if np.ptp(pts, axis=0).max() < MIN_SPAN:
            return
        px = preprocess(self.strokes)
        self.last_px = px
        self.show_preview(px)
        try:
            first = self.board is None
            if first:
                self.board = self.connect()
            pred, scores, cycles, _ = self.board.classify(px)
        except (OSError, RuntimeError) as err:
            # the board may just be reprogramming or on its diagnostics screen, so the next stroke retries
            if self.board is not None:
                self.board.s.close()
                self.board = None
            self.pred.configure(text='?')
            self.status.configure(text=f'{err}\nA button press leaves the diagnostics screen. Next stroke retries.')
            return
        self.pred.configure(text=str(pred))
        ranked = '  '.join(f'{i}:{scores[i]}' for i in np.argsort(scores)[::-1][:3])
        hint = ''
        if isinstance(self.board, LearnBoard):
            hint = '\nLearning build: 0-9 teach this drawing, L learns, X forgets'
            if first and os.path.exists(self.profile):
                hint += (f'\nSaved learning found in {os.path.basename(self.profile)}: R loads it '
                         '(L won\'t overwrite it until you press R or S)')
        self.status.configure(text=f'Top scores  {ranked}\n{cycles} cycles, '
                                   f'{cycles / CLK_HZ * 1e3:.2f} ms at 100 MHz{hint}')

    def learning(self):
        """The board, if it runs the learning build; otherwise says why not."""
        if isinstance(self.board, LearnBoard):
            return self.board
        self.status.configure(text='Teaching needs the learning build (fw/learn.c) on the board.'
                              if self.board else 'Draw a digit first (that connects to the board).')
        return None

    def board_call(self, what, fn):
        try:
            return fn()
        except (OSError, RuntimeError) as err:
            self.status.configure(text=f'{what}: {err}')
            return None

    def teach(self, label):
        b = self.learning()
        if b is None or self.last_px is None:
            return
        r = self.board_call('teach', lambda: b.teach(self.last_px, label))
        if r is not None:
            full = ' (the oldest was dropped)' if len(self.taught) == MAX_KEPT else ''
            self.taught = (self.taught + [(self.last_px.copy(), label)])[-MAX_KEPT:]
            self.status.configure(text=f'Taught as {label}: the board read it as {r[1]}. {r[2]} digits '
                                       f'kept{full}.\nL learns them, X forgets everything.')

    def taught_right(self, b):
        return sum(b.classify(px)[0] == y for px, y in self.taught)

    def learn(self):
        b = self.learning()
        if b is None:
            return
        n = len(self.taught)
        before = self.board_call('learn', lambda: self.taught_right(b))
        r = self.board_call('learn', b.learn)
        if r is None or before is None:
            return
        after = self.board_call('learn', lambda: self.taught_right(b))
        msg = (f'Learned: {r["steps"]} steps in {r["cycles"]} cycles ({r["cycles"] / CLK_HZ * 1e3:.1f} ms).'
               f'\nYour {n} digits: {before} right before, {after} after.')
        if self.last_px is not None:
            p = self.board_call('learn', lambda: b.classify(self.last_px))
            if p is not None:
                self.pred.configure(text=str(p[0]))
        name = os.path.basename(self.profile)
        if not self.profile_ok:
            msg += (f'\nNot saved: {name} holds learning from before (R loads it instead of this, '
                    'S overwrites it with this).')
        elif self.save(quiet=True):
            msg += f'\nSaved to {name}.'
        self.status.configure(text=msg)

    def save(self, quiet=False):
        b = self.learning()
        if b is None:
            return False
        wb = self.board_call('save', b.weights)
        if wb is None:
            return False
        try:
            save_profile(self.profile, *wb, [p for p, _ in self.taught], [y for _, y in self.taught])
        except OSError as err:
            self.status.configure(text=f'save: {err}')
            return False
        self.profile_ok = True
        if not quiet:
            self.status.configure(text=f'Saved what the board learned and your {len(self.taught)} digits '
                                       f'to {self.profile}')
        return True

    def restore(self):
        b = self.learning()
        if b is None:
            return
        try:
            W, B, img, lab = load_profile(self.profile)
        except (OSError, ValueError) as err:
            self.status.configure(text=f'restore: {err}')
            return
        n = self.board_call('restore', lambda: b.restore(W, B, img, lab))
        if n is None:
            return
        self.taught = [(p, int(y)) for p, y in zip(img, lab)]
        self.profile_ok = True
        msg = f'Restored {os.path.basename(self.profile)}: the learned layer and {n} taught digits.'
        if self.last_px is not None:
            p = self.board_call('restore', lambda: b.classify(self.last_px))
            if p is not None:
                self.pred.configure(text=str(p[0]))
        self.status.configure(text=msg)

    def forget(self):
        b = self.learning()
        if b is not None and self.board_call('forget', lambda: b.forget() or True):
            self.taught = []
            self.status.configure(text='Forgotten: back to the shipped weights. '
                                       'The saved file is kept until the next save; R loads it.')

    def clear(self):
        self.strokes = []
        self.canvas.delete('all')
        self.pred.configure(text='-')
        self.status.configure(text='Draw a digit')
        self.show_preview(np.zeros((28, 28), dtype=np.uint8))


def main():
    import tkinter as tk
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', help='serial port; default: find the Nexys A7')
    ap.add_argument('--profile', default=DEFAULT_PROFILE,
                    help='where the learning build\'s learned layer and taught digits are saved')
    a = ap.parse_args()
    root = tk.Tk()
    App(root, lambda: open_board(a.port), a.profile)
    root.mainloop()


if __name__ == '__main__':
    main()
