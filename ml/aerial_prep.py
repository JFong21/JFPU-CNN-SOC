#!/usr/bin/env python3
"""VisDrone 2019 DET -> caches for the aerial person detector (aerial_train.py, aerial_eval.py).

  python ml/aerial_prep.py --visdrone J:/cnn_soc/visdrone --out J:/cnn_soc/aerial_cache

VisDrone (github.com/VisDrone/VisDrone-Dataset) is 10k drone photos, 960x540 to 2000x1500, with
boxes for pedestrians (class 1) and other people (class 2: sitting, lying, crouching). Both count
as a person here. Class 0 marks "ignored regions" (crowds nobody labelled box by box): they are
painted mid grey, so nobody is taught that a crowd is background.

The detector sees 160x120. A whole VisDrone photo shrunk to 160x120 leaves people 1-3 px tall,
so instead every cache is made of windows at a fixed ground scale, "D native pixels per detector
pixel", like a camera that sees a smaller patch of ground (lower altitude or longer lens):

  train   every train photo, downscaled by TRAIN_D (2); aerial_train.py cuts random 160x120
          windows at a random further scale from these on the fly
  val     160x120 windows of the val photos at D = 2, for picking the best epoch
  test_d2 160x120 windows of the test-dev photos at D = 2 (median person ~8 px tall)
  test_d3 the same at D = 3 (median ~5 px)

The two test sets are the aerial benchmark; the training never sees test-dev. Windows cover each
photo edge to edge with as few windows as fit, so neighbouring windows overlap a little (the
overlap is spread evenly: 30 px of 160 on a 680 px row). A person belongs to every window that
holds their centre, so test_d2 counts 38k people for test-dev's 27k; a person cut off at a
window's edge, centre outside, is not a target there. Boxes are stored in units of
the frame (0..1), like det_prep.py's cache, so det_train.Data reads the window caches unchanged.
"""
import argparse
import glob
import os

import numpy as np
from PIL import Image

TRAIN_D = 2
FW, FH = 160, 120
GREY = 114
PERSON = (1, 2)


def load(img_path):
    """-> RGB uint8 photo with ignored regions greyed, person boxes [x0, y0, x1, y1] in photo px"""
    ann = img_path.replace('/images/', '/annotations/').replace('\\images\\', '\\annotations\\')[:-4] + '.txt'
    a = np.loadtxt(ann, delimiter=',', ndmin=2, usecols=range(8)) if os.path.getsize(ann) else np.zeros((0, 8))
    im = np.array(Image.open(img_path).convert('RGB'))
    for x, y, w, h in a[a[:, 5] == 0, :4].astype(int):
        im[y:y + h, x:x + w] = GREY
    p = a[np.isin(a[:, 5], PERSON), :4]
    return im, np.stack((p[:, 0], p[:, 1], p[:, 0] + p[:, 2], p[:, 1] + p[:, 3]), 1) if len(p) else np.zeros((0, 4))


def shrink(im, d):
    h, w = im.shape[:2]
    return np.array(Image.fromarray(im).resize((round(w / d), round(h / d)), Image.BOX))


def windows(n, size):
    """start offsets that tile n with windows of size, the last one flush with the end"""
    if n <= size:
        return [0]
    k = -(-n // size)
    return sorted({round(i * (n - size) / (k - 1)) for i in range(k)})


def build_windows(paths, d, out, name):
    frames, offs, flat = [], [0], []
    for p in paths:
        im, b = load(p)
        sm = shrink(im, d)
        bs = b / d
        H, W = sm.shape[:2]
        for y in windows(H, FH):
            for x in windows(W, FW):
                f = np.full((FH, FW, 3), GREY, np.uint8)
                c = sm[y:y + FH, x:x + FW]
                f[:c.shape[0], :c.shape[1]] = c
                frames.append(f)
                for x0, y0, x1, y1 in bs:
                    cx, cy = (x0 + x1) / 2 - x, (y0 + y1) / 2 - y
                    if 0 <= cx < FW and 0 <= cy < FH:     # a person belongs to the window holding their centre
                        flat.append((max(x0 - x, 0) / FW, max(y0 - y, 0) / FH, min(x1 - x, FW) / FW, min(y1 - y, FH) / FH))
                offs.append(len(flat))
    np.save(os.path.join(out, f'{name}_imgs.npy'), np.stack(frames))
    np.savez(os.path.join(out, f'{name}_boxes.npz'), offs=np.array(offs), boxes=np.array(flat, np.float32).reshape(-1, 4))
    n_pos = sum(offs[i + 1] > offs[i] for i in range(len(offs) - 1))
    print(f'{name}: {len(frames)} frames ({n_pos} with people), {len(flat)} people', flush=True)


def build_train(paths, out):
    """photos shrunk by TRAIN_D, back to back in one flat memmap; boxes in shrunk-photo pixels"""
    shapes = []
    for p in paths:
        w, h = Image.open(p).size
        shapes.append((round(h / TRAIN_D), round(w / TRAIN_D)))
    shapes = np.array(shapes)
    starts = np.concatenate(([0], np.cumsum(shapes[:, 0] * shapes[:, 1] * 3)))
    pix = np.lib.format.open_memmap(os.path.join(out, 'train_pix.npy'), mode='w+', dtype=np.uint8, shape=(int(starts[-1]),))
    boxes = []
    for i, p in enumerate(paths):
        im, b = load(p)
        sm = shrink(im, TRAIN_D)
        assert sm.shape[:2] == tuple(shapes[i]), p
        pix[starts[i]:starts[i + 1]] = sm.ravel()
        boxes.append((b / TRAIN_D).astype(np.float32))
    pix.flush()
    np.savez(os.path.join(out, 'train_meta.npz'), shapes=shapes, starts=starts,
             boffs=np.concatenate(([0], np.cumsum([len(b) for b in boxes]))), boxes=np.concatenate(boxes))
    print(f'train: {len(paths)} photos, {sum(len(b) for b in boxes)} people, {starts[-1] / 1e9:.2f} GB', flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--visdrone', default='J:/cnn_soc/visdrone', help='holds VisDrone2019-DET-{train,val,test-dev}/')
    ap.add_argument('--out', default='J:/cnn_soc/aerial_cache')
    ap.add_argument('--only', choices=('windows', 'train'), help='build just one part')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    ls = lambda s: sorted(glob.glob(os.path.join(a.visdrone, f'VisDrone2019-DET-{s}', 'images', '*.jpg')))
    if a.only != 'train':
        build_windows(ls('val'), 2, a.out, 'val')
        build_windows(ls('test-dev'), 2, a.out, 'test_d2')
        build_windows(ls('test-dev'), 3, a.out, 'test_d3')
    if a.only != 'windows':
        build_train(ls('train'), a.out)


if __name__ == '__main__':
    main()
