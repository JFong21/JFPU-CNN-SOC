"""The person detector: shapes, memory layout and box decoding, shared by training,
quantization, export and the host app (no torch here, the host imports this).

160x120 RGB in, an 8x10 grid out with one box per cell: objectness, x, y, w, h.
All convs are 3x3 with zero padding of 1; stride 2 halves the size, rounding up.
"""
import numpy as np

IMG_H, IMG_W, IMG_C = 120, 160, 3
FRAME_BYTES = IMG_C * IMG_H * IMG_W
GRID_H, GRID_W, GRID_C = 8, 10, 5
GRID_BYTES = GRID_H * GRID_W * GRID_C
CELL = 16                  # input pixels per grid cell

COLS = 16                  # accelerator array columns; board/nexys_a7_det_top.sv COLS must match
WBUF_WORDS = 32768 * 8 // COLS   # words of COLS bytes in the weight buffer (BIG build)
BIAS_WORDS = 512           # int32 entries in the bias RAM
ACT_BYTES = 65536          # per activation buffer

# name, C_out, stride
_NET = [('c1', 12, 2), ('c2', 24, 2), ('c3', 48, 1), ('c4', 48, 2),
        ('c5', 96, 1), ('c6', 96, 2), ('c7', 96, 1), ('head', GRID_C, 1)]


def layout():
    """Every layer's shape and W_BASE / B_BASE, back to back, checked against the memories."""
    out, wb, bb, H, W, C = [], 0, 0, IMG_H, IMG_W, IMG_C
    for name, cout, st in _NET:
        Ho, Wo = (H - 1) // st + 1, (W - 1) // st + 1
        K, n_pad = C * 9, (cout + COLS - 1) // COLS * COLS
        out.append(dict(name=name, H=H, W=W, C=C, KH=3, KW=3, Cout=cout, stride=st, pad=1,
                        relu=name != 'head', raw=False, K=K, N_pad=n_pad, H_out=Ho, W_out=Wo,
                        W_BASE=wb, B_BASE=bb))
        assert H * W * C <= ACT_BYTES and Ho * Wo * cout <= ACT_BYTES, name
        wb += n_pad // COLS * K
        bb += n_pad
        H, W, C = Ho, Wo, cout
    assert (H, W, C) == (GRID_H, GRID_W, GRID_C)
    assert wb <= WBUF_WORDS and bb <= BIAS_WORDS
    return out


def macs():
    return sum(L['H_out'] * L['W_out'] * L['Cout'] * L['K'] for L in layout())


def run_cycles(L, rd_lat=4, cols=None):
    """RUN_CYCLES of one layer on the BIG engine, see accel_engine.sv: per column tile COLS+1
    bias cycles, per output tile LOAD + FEED K + WAIT (rd_lat + array latency - 1) + DRAIN COLS."""
    cols = cols or COLS
    tiles = L['H_out'] * ((L['W_out'] + 7) // 8)
    return 11 + ((L['Cout'] + cols - 1) // cols) * (cols + 1 + tiles * (1 + L['K'] + rd_lat + 7 + cols - 1 + 2 - 1 + cols))


def sigmoid(x):
    return 1.0 / (1.0 + np.exp(-x))


def decode(grid, s_out, conf=0.5, iou=0.45):
    """int8 [5][8][10] from the board -> [(score, x0, y0, x1, y1)], in units of the image
    (0..1), best first, after non-max suppression."""
    g = np.asarray(grid, dtype=np.float64).reshape(GRID_C, GRID_H, GRID_W) * s_out
    obj = sigmoid(g[0])
    yy, xx = np.mgrid[0:GRID_H, 0:GRID_W]
    cx = (xx + 2 * sigmoid(g[1]) - 0.5) / GRID_W
    cy = (yy + 2 * sigmoid(g[2]) - 0.5) / GRID_H
    w, h = sigmoid(g[3]) ** 2, sigmoid(g[4]) ** 2
    keep = np.flatnonzero(obj.ravel() >= conf)
    boxes = [(float(obj.ravel()[i]), cx.ravel()[i] - w.ravel()[i] / 2, cy.ravel()[i] - h.ravel()[i] / 2,
              cx.ravel()[i] + w.ravel()[i] / 2, cy.ravel()[i] + h.ravel()[i] / 2) for i in keep]
    return nms(boxes, iou)


def box_iou(a, b):
    ix = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    iy = max(0.0, min(a[4], b[4]) - max(a[2], b[2]))
    inter = ix * iy
    union = (a[3] - a[1]) * (a[4] - a[2]) + (b[3] - b[1]) * (b[4] - b[2]) - inter
    return inter / union if union > 0 else 0.0


def nms(boxes, iou=0.45):
    out = []
    for b in sorted(boxes, key=lambda t: -t[0]):
        if all(box_iou(b, k) < iou for k in out):
            out.append(b)
    return out


def ap50(dets, gts):
    """dets[i], gts[i]: one image's boxes. dets are (score, x0, y0, x1, y1), gts (x0, y0, x1, y1).
    Average precision at IoU 0.5, all-point interpolation."""
    rows, n_gt = [], 0
    for d, g in zip(dets, gts):
        n_gt += len(g)
        used = [False] * len(g)
        for b in sorted(d, key=lambda t: -t[0]):
            best, bi = 0.5, -1
            for j, gb in enumerate(g):
                v = box_iou(b, (0, *gb))
                if not used[j] and v >= best:
                    best, bi = v, j
            if bi >= 0:
                used[bi] = True
            rows.append((b[0], bi >= 0))
    if not rows or not n_gt:
        return 0.0
    rows.sort(key=lambda r: -r[0])
    tp = np.cumsum([r[1] for r in rows])
    recall = tp / n_gt
    prec = tp / np.arange(1, len(rows) + 1)
    prec = np.maximum.accumulate(prec[::-1])[::-1]
    return float(np.sum(np.diff(np.concatenate(([0.0], recall))) * prec))


if __name__ == '__main__':
    for L in layout():
        print({k: L[k] for k in ('name', 'H', 'W', 'C', 'Cout', 'stride', 'H_out', 'W_out', 'W_BASE', 'B_BASE')})
    print('MACs', macs(), 'cycles', sum(run_cycles(L) for L in layout()))
    # self-check of the metric
    assert abs(ap50([[(0.9, 0, 0, 1, 1)]], [[(0, 0, 1, 1)]]) - 1.0) < 1e-9
    assert ap50([[(0.9, 0, 0, .1, .1)]], [[(.5, .5, 1, 1)]]) == 0.0
    g = np.zeros((5, 8, 10)); g[0] = -100; g[0, 3, 4] = 100
    assert len(decode(g, 0.1)) == 1


# ---- on-board decoding (fw/boxes.h): integer, table-driven, in frame pixels ------------------
BOX_CONF = 0.4             # the host app's default confidence
BOX_IOU_PCT = 45           # NMS: drop a box whose IoU with a kept one is >= 45%
BOX_MAX = 8
AERIAL_BOX_CONF = 0.15     # the drone's weights (mem/det_aerial/meta.json box_conf): the best F1 of finds on aerial val


def box_tables(s_out, conf=BOX_CONF):
    """The tables fw/det_boxes.h carries, indexed by the int8 grid value + 128:
    SCORE  objectness probability * 255
    DX, DY the box centre's offset in its cell, in pixels: (2 sigmoid - 0.5) * 16 or * 15
    BW, BH box size in pixels: sigmoid^2 * 160 or * 120
    and OBJ_Q, the smallest int8 objectness with probability >= conf."""
    q = np.arange(-128, 128)
    s = sigmoid(q * s_out)
    cw, ch = IMG_W // GRID_W, IMG_H // GRID_H          # 16, 15
    t = dict(SCORE=np.round(s * 255), DX=np.round((2 * s - 0.5) * cw), DY=np.round((2 * s - 0.5) * ch),
             BW=np.round(s * s * IMG_W), BH=np.round(s * s * IMG_H))
    t = {k: v.astype(np.int64) for k, v in t.items()}
    t['OBJ_Q'] = int(q[np.flatnonzero(s >= conf)[0]])
    return t


def decode_int(grid, t, iou_pct=BOX_IOU_PCT, max_boxes=BOX_MAX):
    """The firmware's decode, bit for bit: int8 [5][8][10] -> [(score, x0, y0, x1, y1)] in frame
    pixels, clamped to the frame (x0 <= x1 < 160, y0 <= y1 < 120), best first, at most max_boxes.
    Ties in score keep grid order."""
    g = np.asarray(grid, dtype=np.int64).reshape(GRID_C, GRID_H, GRID_W)
    cw, ch = IMG_W // GRID_W, IMG_H // GRID_H
    cand = []
    for y in range(GRID_H):
        for x in range(GRID_W):
            if g[0, y, x] < t['OBJ_Q']:
                continue
            i = lambda c: int(g[c, y, x]) + 128
            cx, cy = x * cw + int(t['DX'][i(1)]), y * ch + int(t['DY'][i(2)])
            w, h = int(t['BW'][i(3)]), int(t['BH'][i(4)])
            x0, y0 = cx - (w >> 1), cy - (h >> 1)
            x1, y1 = x0 + w, y0 + h
            clamp = lambda v, hi: max(0, min(hi, v))
            cand.append((int(t['SCORE'][i(0)]), clamp(x0, IMG_W - 1), clamp(y0, IMG_H - 1),
                         clamp(x1, IMG_W - 1), clamp(y1, IMG_H - 1)))
    cand.sort(key=lambda b: -b[0])                   # stable: ties keep grid order
    out = []
    for b in cand:
        ok = True
        for k in out:
            iw = min(b[3], k[3]) - max(b[1], k[1])
            ih = min(b[4], k[4]) - max(b[2], k[2])
            inter = iw * ih if iw > 0 and ih > 0 else 0
            union = (b[3] - b[1]) * (b[4] - b[2]) + (k[3] - k[1]) * (k[4] - k[2]) - inter
            if union > 0 and inter * 100 >= iou_pct * union:
                ok = False
                break
        if ok:
            out.append(b)
            if len(out) == max_boxes:
                break
    return out
