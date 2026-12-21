#!/usr/bin/env python3
"""Write everything the detector's hardware and firmware load, from ml/build/det_qparams.npz.

  mem/det/weights.hex  32768 x 64-bit, bias.hex 512 x int32
  mem/det/images.hex   the frame RAM's power-up contents: one golden frame
  mem/det/meta.json    what the host needs to decode the grid
  fw/det_params.h      layer descriptors, golden checksums
  golden/det_golden.npz every layer's output for the golden frame

numpy only: the golden frame comes from a validation image in the det_prep.py cache.

The drone's aerial weights (ml/aerial_train.py) use the same script with other paths:
  python ml/det_export.py --set aerial --cache J:/cnn_soc/aerial_cache
writes mem/det_aerial/, fw/det_aerial_params.h and golden/det_aerial_golden.npz from
ml/build/det_aerial_qparams.npz.
"""
import argparse
import json
import os

import numpy as np

import det_netdef as nd
import intmodel as im
from export import fw_checksum, write_hex
from netdef import pack_weights

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))


def load_q(path=os.path.join(ROOT, 'ml', 'build', 'det_qparams.npz')):
    d = np.load(path)
    return [dict(w=d[L['name'] + '_w'], b=d[L['name'] + '_b'], M=int(d[L['name'] + '_M']), S=int(d[L['name'] + '_S']),
                 s_out=float(d[L['name'] + '_s_out'])) for L in nd.layout()]


def run_int(q, frame):
    """int8 [3][120][160] -> list of each layer's int8 output"""
    out, x = [], frame
    for L, p in zip(nd.layout(), q):
        x = im.requant(im.conv_acc(x, p['w'], p['b'], L['stride'], L['pad']), p['M'], p['S'], L['relu'])
        out.append(x)
    return out


def to_frame(rgb_hw3):
    """uint8 [120][160][3] -> what the host sends and the frame RAM holds: int8 [3][120][160]"""
    return (np.transpose(rgb_hw3, (2, 0, 1)) >> 1).astype(np.int8)


def resize_val(img):
    """200x150 cache frame -> 160x120, area-weighted. The host's webcam path does the same."""
    import cv2
    return cv2.resize(img, (nd.IMG_W, nd.IMG_H), interpolation=cv2.INTER_AREA)


def first_found(q, imgs, boxes, conf=nd.BOX_CONF, need=2):
    """the first val frame where the firmware's decode (det_netdef.decode_int at BOX_CONF) finds
    at least need people that are really there (IoU >= 0.5): the drone's bench mode
    (fw/sar.c SW13) and its SoC test expect the golden frame to show a find"""
    offs, bx = boxes['offs'], boxes['boxes']
    t = nd.box_tables(q[-1]['s_out'], conf)
    sc = np.array([nd.IMG_W, nd.IMG_H, nd.IMG_W, nd.IMG_H])
    for i in range(len(offs) - 1):
        if offs[i + 1] - offs[i] < need:
            continue
        grid = run_int(q, to_frame(resize_val(np.asarray(imgs[i]))))[-1]
        dets = nd.decode_int(grid, t)
        gts = bx[offs[i]:offs[i + 1]] * sc
        hits = sum(any(nd.box_iou((0, *d[1:]), (0, *gb)) >= 0.5 for gb in gts) for d in dets)
        if hits >= need:
            return i
    raise SystemExit('no val frame where the model finds anyone')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cache', default='J:/cnn_soc/det_cache')
    ap.add_argument('--golden', type=int, default=None, help='validation image index; default first with a person')
    ap.add_argument('--set', default='', help="weight set: '' the ground detector, 'aerial' the drone's")
    ap.add_argument('--box-conf', type=float, default=None,
                    help='the firmware\'s box confidence for this set (meta.json box_conf, det_fw_tables.py); '
                         'default BOX_CONF, AERIAL_BOX_CONF for --set aerial')
    a = ap.parse_args()
    if a.box_conf is None and a.set == 'aerial':
        a.box_conf = nd.AERIAL_BOX_CONF
    tag = f'det_{a.set}' if a.set else 'det'
    mem, params_h = f'mem/{tag}', f'fw/{tag}_params.h'
    q = load_q(os.path.join(ROOT, 'ml', 'build', f'{tag}_qparams.npz'))
    lay = nd.layout()
    os.makedirs(os.path.join(ROOT, mem), exist_ok=True)

    wbuf, bias = [0] * nd.WBUF_WORDS, [0] * nd.BIAS_WORDS
    for L, p in zip(lay, q):
        words = pack_weights(p['w'], L['N_pad'], nd.COLS)
        wbuf[L['W_BASE']:L['W_BASE'] + len(words)] = words
        for f in range(L['Cout']):
            bias[L['B_BASE'] + f] = int(p['b'][f])
    write_hex(os.path.join(ROOT, mem, 'weights.hex'), wbuf, 2 * nd.COLS)
    write_hex(os.path.join(ROOT, mem, 'bias.hex'), bias, 8)

    imgs = np.load(os.path.join(a.cache, 'val_imgs.npy'), mmap_mode='r')
    boxes = np.load(os.path.join(a.cache, 'val_boxes.npz'))
    g = a.golden if a.golden is not None else int(np.argmax(boxes['offs'][1:] > boxes['offs'][:-1]))
    if a.set and a.golden is None:
        g = first_found(q, imgs, boxes, a.box_conf if a.box_conf is not None else nd.BOX_CONF)
    frame = to_frame(resize_val(np.asarray(imgs[g])))
    raw = frame.astype(np.uint8).tobytes()
    assert len(raw) == nd.FRAME_BYTES
    write_hex(os.path.join(ROOT, mem, 'images.hex'), [int.from_bytes(raw[i:i + 4], 'little') for i in range(0, len(raw), 4)], 8)

    outs = run_int(q, frame)
    np.savez_compressed(os.path.join(ROOT, 'golden', f'{tag}_golden.npz'), frame=frame, **{L['name']: y for L, y in zip(lay, outs)})
    with open(os.path.join(ROOT, mem, 'meta.json'), 'w', newline='\n') as f:
        meta = dict(s_out=q[-1]['s_out'], frame_bytes=nd.FRAME_BYTES, golden_val_index=g)
        if a.box_conf is not None:
            meta['box_conf'] = a.box_conf
        json.dump(meta, f, indent=1)

    h = ['// generated by ml/det_export.py' + (f' --set {a.set}' if a.set else '') + ' - do not edit', '#pragma once', '#include <stdint.h>', '',
         'typedef struct {', '    uint32_t shape_in;   // [7:0] H_in, [15:8] W_in, [24:16] C_in',
         '    uint32_t shape_k;    // [3:0] KH, [7:4] KW, [15:8] C_out',
         '    uint32_t mode;       // [0] IN_BUF, [1] OUT_BUF, [3] stride 2, [4] pad 1',
         '    uint32_t w_base;', '    uint32_t b_base;', '    uint32_t req_m;',
         '    uint32_t req_cfg;    // [4:0] S, [8] RELU', '} layer_desc_t;', '',
         f'#define N_LAYERS {len(lay)}', f'#define FRAME_BYTES {nd.FRAME_BYTES}u', f'#define GRID_BYTES {nd.GRID_BYTES}u',
         f'#define GRID_H {nd.GRID_H}', f'#define GRID_W {nd.GRID_W}', '',
         'static const layer_desc_t layers[N_LAYERS] = {']
    ck = []
    for i, (L, p) in enumerate(zip(lay, q)):
        mode = (i & 1) | (((i + 1) & 1) << 1) | ((L['stride'] == 2) << 3) | (L['pad'] << 4)
        cfg = (p['S'] & 0x1F) | ((1 << 8) if L['relu'] else 0)
        h.append(f"    {{0x{L['H'] | L['W'] << 8 | L['C'] << 16:08x}u, 0x{L['KH'] | L['KW'] << 4 | L['Cout'] << 8:08x}u, "
                 f"0x{mode:x}u, {L['W_BASE']}u, {L['B_BASE']}u, {p['M']}u, 0x{cfg:x}u}},  // {L['name']}")
        ck.append(fw_checksum(outs[i]))
    h += ['};', '', '// the golden frame: rotl5-xor checksum of each layer output, and each output size',
          'static const uint32_t golden_ck[N_LAYERS] = {' + ', '.join(f'0x{c:08x}u' for c in ck) + '};',
          'static const uint32_t layer_bytes[N_LAYERS] = {' + ', '.join(str(L['H_out'] * L['W_out'] * L['Cout']) + 'u' for L in lay) + '};', '']
    with open(os.path.join(ROOT, params_h), 'w', newline='\n') as f:
        f.write('\n'.join(h))
    print(f'wrote {mem}/, {params_h}, golden/{tag}_golden.npz; golden val image', g,
          'grid objectness max', int(outs[-1][0].max()), 'cells >= 0:', int((outs[-1][0] >= 0).sum()))


if __name__ == '__main__':
    main()
