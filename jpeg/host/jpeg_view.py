"""Watch the board's JPEG video in a web browser (or save the frames), no other software needed.

  python3 jpeg/host/jpeg_view.py                       # then open http://localhost:8080/
  python3 jpeg/host/jpeg_view.py --q 80 --src camera   # quality 80, the OV7670
  python3 jpeg/host/jpeg_view.py --save frames/ --count 30

It subscribes to the board (a "JS" datagram to UDP 5004, renewed every 2 s: the board stops
sending 10 s after the last one), receives the RTP/JPEG datagrams (RFC 2435), puts each frame
back together, adds the JPEG headers the board leaves out (the standard Huffman tables and the
quantization tables for the frame's Q), and serves the frames as an MJPEG stream that any
browser shows. Prints frames, sizes and lost datagrams once a second.

Players: with the board's SW15 up it broadcasts to port 5004 without a subscription, and
`ffplay -protocol_whitelist file,udp,rtp jpeg/host/jpeg.sdp` (or VLC with the same file) plays it.
"""
import argparse
import http.server
import os
import socket
import socketserver
import sys
import threading
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "model"))
import jpeg_model as M      # noqa: E402

SRC = {"vga": 1, "qvga": 2, "camera": 3}
latest = {"jpeg": None, "n": 0}
cond = threading.Condition()


def subscriber(sock, board, port, q, src, stop):
    msg = b"JS" + port.to_bytes(2, "big") + bytes([q, src])
    while not stop.is_set():
        sock.sendto(msg, (board, 5004))
        stop.wait(2.0)
    sock.sendto(b"JX", (board, 5004))


class Mjpeg(http.server.BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path != "/":
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        seen = -1
        try:
            while True:
                with cond:
                    cond.wait_for(lambda: latest["n"] != seen, timeout=5)
                    jpg, seen = latest["jpeg"], latest["n"]
                if jpg is None:
                    continue
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpg))
                self.wfile.write(jpg + b"\r\n")
        except (BrokenPipeError, ConnectionResetError):
            pass

    def log_message(self, *a):
        pass


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--board", default="192.168.7.10")
    ap.add_argument("--port", type=int, default=5004, help="UDP port to receive the video on")
    ap.add_argument("--q", type=int, default=0, help="quality 1..99 (0: leave it)")
    ap.add_argument("--src", choices=sorted(SRC), default=None, help="video source (default: the board's switches)")
    ap.add_argument("--http", type=int, default=8080, help="browser port (0: no web page)")
    ap.add_argument("--save", default=None, help="folder to write frame%%05d.jpg into")
    ap.add_argument("--count", type=int, default=0, help="stop after this many frames (0: never)")
    a = ap.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("", a.port))
    sock.settimeout(0.5)
    stop = threading.Event()
    threading.Thread(target=subscriber, args=(sock, a.board, a.port, a.q, SRC.get(a.src, 0), stop),
                     daemon=True).start()
    if a.http:
        srv = socketserver.ThreadingTCPServer(("", a.http), Mjpeg)
        srv.daemon_threads = True
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        print("video at http://localhost:%d/" % a.http)
    if a.save:
        os.makedirs(a.save, exist_ok=True)

    cur, first, last_seq = bytearray(), None, None
    n_frames = n_bytes = lost = total = 0
    t0 = time.time()
    try:
        while True:
            try:
                pkt, _ = sock.recvfrom(2048)
            except socket.timeout:
                pkt = None
            if pkt and len(pkt) > 20 and pkt[0] >> 6 == 2:
                d = M.parse_rtp(pkt)
                if last_seq is not None and (d["seq"] - last_seq) & 0xFFFF != 1:
                    lost += (d["seq"] - last_seq - 1) & 0xFFFF
                last_seq = d["seq"]
                if d["off"] == 0:
                    cur, first = bytearray(), d
                if first is not None and d["off"] == len(cur) and d["ts"] == first["ts"]:
                    cur += d["data"]
                    if d["m"]:
                        jpg = M.jfif(bytes(cur), first["w"], first["h"], first["q"])
                        with cond:
                            latest["jpeg"] = jpg
                            latest["n"] += 1
                            cond.notify_all()
                        if a.save:
                            open(os.path.join(a.save, "frame%05d.jpg" % total), "wb").write(jpg)
                        n_frames += 1
                        total += 1
                        n_bytes += len(jpg)
                        first = None
                        if a.count and total >= a.count:
                            break
                else:
                    first = None
            if time.time() - t0 >= 1.0:
                print("%3d frames/s  %6.1f kB/frame  %4.2f Mbit/s  %d datagrams lost"
                      % (n_frames, n_bytes / max(n_frames, 1) / 1000, n_bytes * 8 / 1e6, lost))
                t0, n_frames, n_bytes = time.time(), 0, 0
    except KeyboardInterrupt:
        pass
    stop.set()
    time.sleep(0.1)


if __name__ == "__main__":
    main()
