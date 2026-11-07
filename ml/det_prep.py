#!/usr/bin/env python3
"""COCO 2017 -> a compact cache for det_train.py: letterboxed 200x150 RGB (uint8) and person
boxes in units of that frame. Reads the zips directly and extracts nothing.

  python ml/det_prep.py --coco J:/cnn_soc/coco --out J:/cnn_soc/det_cache
"""
import argparse
import io
import json
import multiprocessing as mp
import os
import zipfile

import numpy as np
from PIL import Image

CW, CH = 200, 150
_zf = None


def _init(path):
    global _zf
    _zf = zipfile.ZipFile(path)


def _load(name):
    """-> letterboxed image, and the (scale, pad_x, pad_y) that maps source pixels into it."""
    img = Image.open(io.BytesIO(_zf.read(name)))
    img.draft('RGB', (CW, CH))             # fast JPEG downscale, sizes from the real header below
    img = img.convert('RGB')
    return img


def _work(job):
    name, sw, sh = job
    img = _load(name)
    k = min(CW / sw, CH / sh)
    w, h = max(1, round(sw * k)), max(1, round(sh * k))
    canvas = Image.new('RGB', (CW, CH))
    canvas.paste(img.resize((w, h), Image.BILINEAR), ((CW - w) // 2, (CH - h) // 2))
    return np.asarray(canvas, dtype=np.uint8)


def build(split, coco, out, neg_keep, workers):
    with zipfile.ZipFile(os.path.join(coco, 'annotations_trainval2017.zip')) as z:
        ann = json.load(z.open(f'annotations/instances_{split}2017.json'))
    boxes = {}
    for a in ann['annotations']:
        if a['category_id'] == 1 and not a['iscrowd']:
            boxes.setdefault(a['image_id'], []).append(a['bbox'])
    rng = np.random.default_rng(0)
    imgs = [i for i in ann['images'] if i['id'] in boxes or rng.random() < neg_keep]
    print(split, len(imgs), 'images,', sum(i['id'] in boxes for i in imgs), 'with people', flush=True)
    jobs = [(f"{split}2017/{i['file_name']}", i['width'], i['height']) for i in imgs]
    path = os.path.join(out, f'{split}_imgs.npy')
    arr = np.lib.format.open_memmap(path, mode='w+', dtype=np.uint8, shape=(len(imgs), CH, CW, 3))
    zpath = os.path.join(coco, f'{split}2017.zip')
    with mp.Pool(workers, _init, (zpath,)) as pool:
        for n, a in enumerate(pool.imap(_work, jobs, chunksize=64)):
            arr[n] = a
            if n % 10000 == 0:
                print(split, n, flush=True)
    arr.flush()
    offs, flat = [0], []
    for im in imgs:
        sw, sh = im['width'], im['height']
        k = min(CW / sw, CH / sh)
        px, py = (CW - sw * k) / 2, (CH - sh * k) / 2
        for x, y, w, h in boxes.get(im['id'], []):
            flat.append(((x * k + px) / CW, (y * k + py) / CH, ((x + w) * k + px) / CW, ((y + h) * k + py) / CH))
        offs.append(len(flat))
    np.savez(os.path.join(out, f'{split}_boxes.npz'), offs=np.array(offs), boxes=np.array(flat, dtype=np.float32))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--coco', default='J:/cnn_soc/coco')
    ap.add_argument('--out', default='J:/cnn_soc/det_cache')
    ap.add_argument('--workers', type=int, default=10)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    build('val', a.coco, a.out, 1.0, a.workers)
    build('train', a.coco, a.out, 0.4, a.workers)


if __name__ == '__main__':
    main()
