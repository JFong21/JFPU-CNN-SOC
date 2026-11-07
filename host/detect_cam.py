#!/usr/bin/env python3
"""Show people found by the detector on the board, boxes drawn over the video.

  python host/detect_cam.py                      # webcam -> board over USB-UART (4 Mbaud)
  python host/detect_cam.py --eth 192.168.7.2    # webcam -> board over Ethernet
  python host/detect_cam.py --video clip.mp4     # a file instead of the webcam
  python host/detect_cam.py --video clip.mp4 --out boxes.mp4   # write the result, no window
  python host/detect_cam.py check -n 50          # dataset frames, checked bit-exact vs the
                                                 #   integer model, and measures the link
  python host/detect_cam.py phy                  # read the Ethernet chip over its management bus

Press Q in the video window to quit. The board's replies are raw grids; boxes are decoded here
(ml/det_netdef.py). The network sees 160x120, so the video is centre-cropped to 4:3 and shrunk.
Needs pyserial, numpy, opencv-python.
"""
import argparse
import json
import os
import socket
import struct
import sys
import time

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.join(ROOT, 'ml'))
import det_netdef as nd

ERRORS = {1: 'bad checksum', 2: 'timeout mid-frame', 3: 'receive overrun', 4: 'unknown command'}
UDP_PORT = 5005
CHUNK = 1400
FTDI_VID = 0x0403


def find_port():
    from serial.tools import list_ports
    com = [p.device for p in list_ports.comports() if p.vid == FTDI_VID]
    if not com:
        raise RuntimeError('no Nexys A7 USB serial port found: is it plugged in and on?')
    return max(com, key=lambda d: (len(d), d))


class UartLink:
    def __init__(self, port, baud, timeout=3.0):
        import serial
        self.s = serial.Serial(port or find_port(), baud, timeout=timeout)
        self.s.reset_input_buffer()
        self.s.write(b'P')
        r = self.s.read(5)
        if r != b'pDET1':
            raise RuntimeError(f'unexpected ping reply {r!r}: is the detector bitstream loaded?')

    def _read(self, n):
        b = self.s.read(n)
        if len(b) != n:
            raise TimeoutError(f'board sent {len(b)} of {n} bytes')
        return b

    def infer(self, frame):
        raw = frame.astype(np.uint8).tobytes()
        assert len(raw) == nd.FRAME_BYTES
        self.s.reset_input_buffer()
        self.s.write(b'F' + raw + bytes([sum(raw) & 0xFF]))
        tag = self._read(1)
        if tag == b'E':
            code = self._read(1)[0]
            raise RuntimeError(f'board error {code}: {ERRORS.get(code, "?")}')
        if tag != b'R':
            raise RuntimeError(f'unexpected reply {tag!r}')
        b = self._read(nd.GRID_BYTES + 4)
        return np.frombuffer(b[:nd.GRID_BYTES], dtype=np.int8).reshape(nd.GRID_C, nd.GRID_H, nd.GRID_W), \
            struct.unpack('<I', b[-4:])[0]

    def phy(self, reg):
        self.s.write(b'M' + bytes([reg]))
        r = self._read(3)
        if r[0] != ord('m'):
            raise RuntimeError(f'bad reply {r!r}')
        return r[1] | r[2] << 8


class UdpLink:
    def __init__(self, ip, timeout=0.3):
        self.addr = (ip, UDP_PORT)
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1 << 20)
        self.s.settimeout(timeout)
        self.id = int(time.time()) & 0xFFFF

    def infer(self, frame):
        raw = frame.astype(np.uint8).tobytes()
        self.id = (self.id + 1) & 0xFFFF
        for off in range(0, len(raw), CHUNK):
            self.s.sendto(b'VF' + struct.pack('<HI', self.id, off) + raw[off:off + CHUNK], self.addr)
        b, _ = self.s.recvfrom(2048)            # a timeout here: a packet was lost, skip the frame
        if b[0] != ord('R') or len(b) < nd.GRID_BYTES + 5:
            raise RuntimeError('bad reply')
        return np.frombuffer(b[1:1 + nd.GRID_BYTES], dtype=np.int8).reshape(nd.GRID_C, nd.GRID_H, nd.GRID_W), \
            struct.unpack('<I', b[1 + nd.GRID_BYTES:5 + nd.GRID_BYTES])[0]


def to_frame(bgr):
    """Any video frame -> int8 [3][120][160], planar RGB, >> 1"""
    import cv2
    h, w = bgr.shape[:2]
    cw, ch = min(w, h * 4 // 3), min(h, w * 3 // 4)
    x0, y0 = (w - cw) // 2, (h - ch) // 2
    crop = bgr[y0:y0 + ch, x0:x0 + cw]
    rgb = cv2.cvtColor(cv2.resize(crop, (nd.IMG_W, nd.IMG_H), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2RGB)
    return (np.transpose(rgb, (2, 0, 1)) >> 1).astype(np.int8), crop


def s_out():
    with open(os.path.join(ROOT, 'mem', 'det', 'meta.json')) as f:
        return json.load(f)['s_out']


def link_from(a):
    return UdpLink(a.eth) if a.eth else UartLink(a.port, a.baud)


def cmd_video(a):
    import cv2
    link = link_from(a)
    s = s_out()
    cap = cv2.VideoCapture(a.video if a.video else a.camera)
    if not cap.isOpened():
        raise RuntimeError('could not open the video source')
    t_last, fps = time.time(), 0.0
    out = cv2.VideoWriter(a.out, cv2.VideoWriter_fourcc(*'mp4v'), 10, (640, 480)) if a.out else None
    while True:
        ok, bgr = cap.read()
        if not ok:
            break
        frame, view = to_frame(bgr)
        try:
            grid, cyc = link.infer(frame)
        except (TimeoutError, socket.timeout) as e:
            print('skipped a frame:', e)
            continue
        view = cv2.resize(view, (640, 480))
        for score, x0, y0, x1, y1 in nd.decode(grid, s, a.conf):
            p0, p1 = (int(x0 * 640), int(y0 * 480)), (int(x1 * 640), int(y1 * 480))
            cv2.rectangle(view, p0, p1, (0, 255, 0), 2)
            cv2.putText(view, f'{score:.2f}', (p0[0], max(14, p0[1] - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        now = time.time()
        fps = 0.9 * fps + 0.1 / max(now - t_last, 1e-3)
        t_last = now
        cv2.putText(view, f'{fps:.1f} fps, {cyc / 1e5:.1f} ms on the board', (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        if out:
            out.write(view)
            continue
        cv2.imshow('person detector (Q quits)', view)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break
    if out:
        out.release()


def cmd_check(a):
    """Dataset frames through the board, every grid compared with the integer model."""
    import det_export as de
    q = de.load_q()
    imgs = np.load(os.path.join(a.cache, 'val_imgs.npy'), mmap_mode='r')
    boxes = np.load(os.path.join(a.cache, 'val_boxes.npz'))
    link = link_from(a)
    s, bad, dets, gts, wire = s_out(), 0, [], [], 0.0
    t0 = time.time()
    for i in range(a.n):
        frame = de.to_frame(de.resize_val(np.asarray(imgs[i])))
        t = time.time()
        grid, cyc = link.infer(frame)
        wire += time.time() - t
        want = de.run_int(q, frame)[-1]
        if not (grid == want).all():
            bad += 1
            print(f'frame {i}: MISMATCH, {(grid != want).sum()} of {grid.size} bytes differ')
        dets.append(nd.decode(grid, s, 0.01))
        gts.append([tuple(b) for b in boxes['boxes'][boxes['offs'][i]:boxes['offs'][i + 1]]])
    n = a.n
    print(f'{n} frames, {bad} mismatches against the integer model; board {cyc} cycles per frame '
          f'({cyc / 1e5:.1f} ms); round trip {wire / n * 1e3:.0f} ms = {n / wire:.1f} fps on this link; '
          f'AP50 on these frames {nd.ap50(dets, gts):.3f}')
    return bad == 0


def cmd_phy(a):
    link = UartLink(a.port, a.baud)
    id1, id2, st = link.phy(2), link.phy(3), link.phy(1)
    print(f'PHY id {id1:04x} {id2:04x} (LAN8720 is 0007 c0fx), status {st:04x}: link {"up" if st & 4 else "down"}')
    return id1 == 0x0007 and (id2 & 0xFFF0) == 0xC0F0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', nargs='?', default='video', choices=['video', 'check', 'phy'])
    ap.add_argument('--port', help='serial port; default: find the Nexys A7')
    ap.add_argument('--baud', type=int, default=4_000_000)
    ap.add_argument('--eth', help="use Ethernet: the board's IP")
    ap.add_argument('--camera', type=int, default=0)
    ap.add_argument('--video', help='a video file instead of the webcam')
    ap.add_argument('--out', help='write the boxes to this video file instead of showing a window')
    ap.add_argument('--conf', type=float, default=0.5)
    ap.add_argument('-n', type=int, default=20)
    ap.add_argument('--cache', default='J:/cnn_soc/det_cache')
    a = ap.parse_args()
    ok = {'video': cmd_video, 'check': cmd_check, 'phy': cmd_phy}[a.cmd](a)
    sys.exit(0 if ok in (None, True) else 1)


if __name__ == '__main__':
    main()
