"""What wt_vga puts on the screen (640 x 480, 4 bits a colour), and pictures for people.

  python3 wt_screen.py [steps] [preset]   build/screen_<preset>.png from the model (and the
                                          float model's speed view beside it, for a look)
"""
import os
import sys

import numpy as np

import wt_model as m
import wt_tables as tb

X0, Y0, Y1 = 64, 64, 240
PS = np.array([[(c >> 8) & 15, (c >> 4) & 15, c & 15] for c in map(tb.rgb12, tb.pal_speed())], dtype=np.uint8)
PV = np.array([[(c >> 8) & 15, (c >> 4) & 15, c & 15] for c in map(tb.rgb12, tb.pal_vort())], dtype=np.uint8)


def c12(v):
    return np.array([(v >> 8) & 15, (v >> 4) & 15, v & 15], dtype=np.uint8)


def render(disp, mask, cx, cy, br, uidx, tidx, gain, paused, parab, busy):
    """disp (H, W) display words, mask (H, W) live mask -> (480, 640, 3) 4-bit colours"""
    h, w = disp.shape
    img = np.zeros((480, 640, 3), dtype=np.uint8)
    ys, xs = np.mgrid[0:h, 0:w]
    brush = (xs - cx) ** 2 + (ys - cy) ** 2 <= br * br + br
    for top, pal, field in ((Y0, PS, (disp >> 8) & 255), (Y1, PV, disp & 255)):
        cells = pal[field]
        cells[mask.astype(bool)] = c12(0x999)
        cells[brush] = 15 - cells[brush]
        img[top:top + 2 * h, X0:X0 + 2 * w] = np.repeat(np.repeat(cells, 2, axis=0), 2, axis=1)
    idx = np.arange(2 * w) // 2
    img[Y0 + 2 * h + 8:Y0 + 2 * h + 16, X0:X0 + 2 * w] = PS[idx][None]
    img[Y1 + 2 * h + 8:Y1 + 2 * h + 16, X0:X0 + 2 * w] = PV[idx ^ 0x80][None]
    img[416:424, X0:X0 + uidx * 12] = c12(0x0c3)
    img[432:440, X0:X0 + tidx * 32] = c12(0xccc)
    img[448:456, X0:X0 + gain * 64] = c12(0x48f)
    if paused:
        img[64:80, 592:608] = c12(0xf00)
    if parab:
        img[96:112, 592:608] = c12(0xfe0)
    if busy:
        img[128:144, 592:608] = c12(0xfff)
    return img


def save_png(img4, path, scale=1):
    from PIL import Image
    im = Image.fromarray((img4 * 17).astype(np.uint8))
    if scale != 1:
        im = im.resize((im.width * scale, im.height * scale), Image.NEAREST)
    im.save(path)


if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 4000
    k = int(sys.argv[2]) if len(sys.argv) > 2 else 1
    mask = tb.preset_mask(k)
    p = m.Params()
    D = m.zero_state(tb.BW, tb.BH)
    D, disp = m.run(D, mask, p.copy(reinit=True), n, want_display=True)
    img = render(disp, mask, -100, -100, 0, p.uidx, p.tidx, p.gain, False, False, False)
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "build")
    os.makedirs(out, exist_ok=True)
    save_png(img, os.path.join(out, "screen_%d.png" % k))
    print("wrote", os.path.join(out, "screen_%d.png" % k))
