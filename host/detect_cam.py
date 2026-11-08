#!/usr/bin/env python3
"""Show people found by the detector on the board, boxes drawn over the video.

  python host/detect_cam.py                      # webcam -> board over USB-UART (4 Mbaud)
  python host/detect_cam.py --eth 192.168.7.2    # webcam -> board over Ethernet
  python host/detect_cam.py --video clip.mp4     # a file instead of the webcam
  python host/detect_cam.py --video clip.mp4 --record --compare   # keep a reviewable run
  python host/detect_cam.py review build/runs/<time>                # step through it
  python host/detect_cam.py check -n 50          # dataset frames, checked bit-exact vs the
                                                 #   integer model, and measures the link
  python host/detect_cam.py phy                  # read the Ethernet chip over its management bus

Press Q in the video window to quit. --record keeps boxes.mp4 (green: the board's boxes, thin red\nwith --compare: the integer model's), log.jsonl (every frame's boxes, scores and timing) and summary.json. The board's replies are raw grids; boxes are decoded here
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
        self.s = serial.serial_for_url(port or find_port(), baud, timeout=timeout)    # or socket://host:port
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

    def _resync(self):
        """After an error the board may be inside a frame made of our leftover bytes: once it's
        been quiet past its 100 ms timeout it waits for a command again."""
        time.sleep(0.25)
        self.s.reset_input_buffer()

    def infer(self, frame):
        raw = frame.astype(np.uint8).tobytes()
        assert len(raw) == nd.FRAME_BYTES
        self.s.reset_input_buffer()
        self.s.write(b'F' + raw + bytes([sum(raw) & 0xFF]))
        tag = self._read(1)
        if tag == b'E':
            code = self._read(1)[0]
            self._resync()
            raise RuntimeError(f'board error {code}: {ERRORS.get(code, "?")}')
        if tag != b'R':
            self._resync()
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
        self.s.bind(('', 0))                    # Windows: recvfrom on an unbound socket is WSAEINVAL
        self.timeout = timeout
        self.s.settimeout(timeout)
        self.id = int(time.time()) & 0xFFFF

    def infer(self, frame):
        raw = frame.astype(np.uint8).tobytes()
        self.id = (self.id + 1) & 0xFFFF
        # The reply has no frame id: a reply to a frame we already gave up on (it came in after
        # the timeout) would otherwise be taken as this frame's, and every frame after it too.
        self.s.setblocking(False)
        try:
            while True:
                try:
                    self.s.recvfrom(2048)
                except ConnectionResetError:    # Windows: an ICMP unreachable from earlier
                    pass
        except (BlockingIOError, InterruptedError):
            pass
        finally:
            self.s.settimeout(self.timeout)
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
    t = {'timeout': a.timeout} if a.timeout else {}
    return UdpLink(a.eth, **t) if a.eth else UartLink(a.port, a.baud, **t)


def draw(view, boxes, color, thick, scores=True):
    import cv2
    h, w = view.shape[:2]
    for score, x0, y0, x1, y1 in boxes:
        p0, p1 = (int(x0 * w), int(y0 * h)), (int(x1 * w), int(y1 * h))
        cv2.rectangle(view, p0, p1, color, thick)
        if scores:
            cv2.putText(view, f'{score:.2f}', (p0[0], max(14, p0[1] - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)


def frames_from(a):
    """(bgr frame) from the webcam, a video file, or a folder of images, in order"""
    import cv2
    import glob
    if a.images:
        for f in sorted(glob.glob(os.path.join(a.images, '*'))):
            img = cv2.imread(f)
            if img is not None:
                yield img
        return
    cap = cv2.VideoCapture(a.video if a.video else a.camera)
    if not cap.isOpened():
        raise RuntimeError('could not open the video source')
    while True:
        ok, bgr = cap.read()
        if not ok:
            return
        yield bgr


def cmd_video(a):
    """Run video through the board. Shows a window, and with --record keeps everything needed to
    review it afterwards: the annotated video, every frame's boxes and timing, and (with
    --compare) the integer model's boxes and any byte where the board disagreed with it."""
    import cv2
    link = link_from(a)
    s = s_out()
    q = None
    if a.compare:
        import det_export as de
        q = de.load_q()
    fm = None
    if a.compare_float:
        import torch
        import det_train as dt
        fm = dt.make_model()
        fm.load_state_dict(torch.load(a.float_model, map_location='cpu', weights_only=True))
        fm = fm.to(dt.DEV).eval()
    run = out = log = None
    if a.record:
        run = a.record if a.record != 'auto' else os.path.join(ROOT, 'build', 'runs', time.strftime('%Y%m%d-%H%M%S'))
        os.makedirs(run, exist_ok=True)
        out = cv2.VideoWriter(os.path.join(run, 'boxes.mp4'), cv2.VideoWriter_fourcc(*'mp4v'), a.fps, (640, 480))
        log = open(os.path.join(run, 'log.jsonl'), 'w')
        raw = open(os.path.join(run, 'frames.bin'), 'wb') if a.keep_frames else None
        print('recording to', run)
    t_last, fps, n, stats = time.time(), 0.0, 0, dict(rtt=0.0, board=0, skipped=0, mismatched=0)
    for bgr in frames_from(a):
        frame, view = to_frame(bgr)
        t0 = time.time()
        try:
            grid, cyc = link.infer(frame)
        except (TimeoutError, socket.timeout, RuntimeError) as e:    # a lost or refused frame: go on
            print('skipped a frame:', e)
            stats['skipped'] += 1
            continue
        rtt = time.time() - t0
        boxes = nd.decode(grid, s, a.conf)
        view = cv2.resize(view, (640, 480))
        rec = dict(frame=n, t=round(t0, 3), rtt_ms=round(rtt * 1e3, 1), board_ms=round(cyc / 1e5, 2),
                   boxes=[[round(v, 4) for v in b] for b in boxes])
        if q is not None:
            want = de.run_int(q, frame)[-1]
            ref = nd.decode(want, s, a.conf)
            rec['ref_boxes'] = [[round(v, 4) for v in b] for b in ref]
            rec['mismatch_bytes'] = int((grid != want).sum())
            stats['mismatched'] += rec['mismatch_bytes'] > 0
            draw(view, ref, (0, 0, 255), 1, scores=False)       # integer model: thin red
        if fm is not None:
            # the float model on the GPU sees the same int8 frame, as the float it stands for
            with torch.no_grad():
                p = fm(torch.from_numpy(frame.astype(np.float32) / 128.0)[None].to(dt.DEV))
            fb = dt.dets_from_head(p, a.conf)[0]
            rec['float_boxes'] = [[round(v, 4) for v in b] for b in fb]
            draw(view, fb, (255, 128, 0), 1, scores=False)      # float model: thin blue
        draw(view, boxes, (0, 255, 0), 2)                       # board: green
        now = time.time()
        fps = 0.9 * fps + 0.1 / max(now - t_last, 1e-3)
        t_last = now
        hud = f'#{n}  {fps:.1f} fps  board {cyc / 1e5:.1f} ms  {len(boxes)} people'
        if q is not None:
            hud += '  MISMATCH' if rec['mismatch_bytes'] else '  = int model'
        cv2.putText(view, hud, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        if out:
            out.write(view)
            log.write(json.dumps(rec) + '\n')
            if raw:
                raw.write(frame.astype(np.uint8).tobytes())
        stats['rtt'] += rtt
        stats['board'] += cyc
        n += 1
        if not a.no_window:
            cv2.imshow('person detector (Q quits)', view)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
    summary = dict(frames=n, skipped=stats['skipped'], mean_rtt_ms=round(stats['rtt'] / max(n, 1) * 1e3, 1),
                   mean_board_ms=round(stats['board'] / max(n, 1) / 1e5, 2), conf=a.conf, link='eth' if a.eth else 'uart')
    if q is not None:
        summary['frames_differing_from_int_model'] = stats['mismatched']
    print(summary)
    if out:
        out.release()
        log.close()
        if raw:
            raw.close()
        with open(os.path.join(run, 'summary.json'), 'w') as f:
            json.dump(summary, f, indent=1)
    return stats['mismatched'] == 0


def cmd_review(a):
    """Step through a recorded run: space plays/pauses, D or right arrow next frame, A or left arrow
    previous, P next frame with people, M next frame that differed from the integer model, Q quits."""
    import cv2
    run = a.run
    recs = [json.loads(l) for l in open(os.path.join(run, 'log.jsonl'))]
    cap = cv2.VideoCapture(os.path.join(run, 'boxes.mp4'))
    if not recs:
        raise RuntimeError('empty run')
    print(open(os.path.join(run, 'summary.json')).read() if os.path.exists(os.path.join(run, 'summary.json')) else '')
    i, playing = 0, False
    while True:
        cap.set(cv2.CAP_PROP_POS_FRAMES, i)
        ok, view = cap.read()
        if not ok:
            break
        r = recs[i]
        lines = [f"frame {r['frame']}/{len(recs) - 1}  round trip {r['rtt_ms']} ms  board {r['board_ms']} ms"]
        lines += [f'  person {b[0]:.2f} at ({b[1]:.2f},{b[2]:.2f})-({b[3]:.2f},{b[4]:.2f})' for b in r['boxes'][:5]]
        if 'float_boxes' in r:
            lines.append(f"  float model: {len(r['float_boxes'])} boxes (thin blue)")
        if 'mismatch_bytes' in r:
            lines.append(f"  differs from int model in {r['mismatch_bytes']} bytes" if r['mismatch_bytes'] else '  equals int model')
        panel = np.zeros((18 * len(lines) + 8, view.shape[1], 3), np.uint8)
        for k, t in enumerate(lines):
            cv2.putText(panel, t, (8, 18 + 18 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
        cv2.imshow('review (space play, A/D step, P people, M mismatch, Q quit)', np.vstack([view, panel]))
        key = cv2.waitKeyEx(100 if playing else 0)
        c = key & 0xFF if key >= 0 else -1
        if c == ord('q') or key == 27:
            break
        elif c == ord(' '):
            playing = not playing
        elif c == ord('a') or key in (2424832, 65361):
            i = max(0, i - 1); playing = False
        elif c == ord('p'):
            i = next((k for k in range(i + 1, len(recs)) if recs[k]['boxes']), i)
        elif c == ord('m'):
            i = next((k for k in range(i + 1, len(recs)) if recs[k].get('mismatch_bytes')), i)
        elif c == ord('d') or key in (2555904, 65363) or playing:
            if i + 1 < len(recs):
                i += 1
            else:
                playing = False
    cv2.destroyAllWindows()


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
    id1, id2, _, st = link.phy(2), link.phy(3), link.phy(1), link.phy(1)   # link status latches low: read twice
    print(f'PHY id {id1:04x} {id2:04x} (LAN8720 is 0007 c0fx), status {st:04x}: link {"up" if st & 4 else "down"}')
    spd = (link.phy(31) >> 2) & 7               # LAN8720 special status: 1/5 = 10 Mbit, 2/6 = 100 Mbit
    if st & 4 and spd in (1, 5):
        print('WARNING: link is 10 Mbit; the MAC (video_eth.sv) is 100 Mbit RMII only and will see garbage.'
              ' Use a 100 Mbit port or force 100 Mbit on the PC.')
    link.s.write(b'C')
    r = link.s.read(29)                         # older firmware answers 'E' 4 and times out the rest
    if r[:1] == b'c':
        cnt, est, rxlen = struct.unpack('<III', r[1:13])
        print(f'MAC: {cnt & 0xFFFF} good frames, {cnt >> 16} bad FCS, status {est:#x}, last other frame {rxlen} bytes,'
              f' starts {r[13:].hex(" ")}')
    return id1 == 0x0007 and (id2 & 0xFFF0) == 0xC0F0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', nargs='?', default='video', choices=['video', 'review', 'check', 'phy'])
    ap.add_argument('run', nargs='?', help='review: the run folder --record wrote')
    ap.add_argument('--port', help='serial port; default: find the Nexys A7')
    ap.add_argument('--baud', type=int, default=4_000_000)
    ap.add_argument('--eth', help="use Ethernet: the board's IP")
    ap.add_argument('--timeout', type=float, help='seconds to wait for a reply (the SoC model needs ~60)')
    ap.add_argument('--camera', type=int, default=0)
    ap.add_argument('--video', help='a video file instead of the webcam')
    ap.add_argument('--images', help='a folder of images instead of the webcam')
    ap.add_argument('--record', nargs='?', const='auto', help='keep a reviewable run in this folder '
                    '(default build/runs/<time>): boxes.mp4, log.jsonl, summary.json')
    ap.add_argument('--compare', action='store_true', help='also run the integer model on every frame: '
                    'its boxes drawn thin red, and any byte the board got differently logged')
    ap.add_argument('--compare-float', action='store_true', help='also run the float PyTorch model on the GPU '
                    'on every frame: its boxes drawn thin blue, logged as float_boxes')
    ap.add_argument('--float-model', default='J:/cnn_soc/det_float_v2.pt')
    ap.add_argument('--keep-frames', action='store_true', help='with --record: also the exact frames sent (frames.bin)')
    ap.add_argument('--no-window', action='store_true')
    ap.add_argument('--fps', type=float, default=10, help='frame rate written into boxes.mp4')
    ap.add_argument('--conf', type=float, default=0.4)
    ap.add_argument('-n', type=int, default=20)
    ap.add_argument('--cache', default='J:/cnn_soc/det_cache')
    a = ap.parse_args()
    ok = {'video': cmd_video, 'review': cmd_review, 'check': cmd_check, 'phy': cmd_phy}[a.cmd](a)
    sys.exit(0 if ok in (None, True) else 1)


if __name__ == '__main__':
    main()
