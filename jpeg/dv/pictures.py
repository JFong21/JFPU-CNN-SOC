"""Keep a frame of each board test as a .jpg for the docs: the RTP datagrams the simulated board
sent (dv/build/<test>.tx), put back together exactly as jpeg/host/jpeg_view.py does. Run after
`make board` (make picture does both)."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
sys.path.insert(0, HERE)
import jpeg_model as M      # noqa: E402
from test_board import BUILD, PC_IP, PORT, rtp_of      # noqa: E402
from scapy.all import Ether      # noqa: E402

OUT = os.path.join(HERE, "..", "docs", "img")
for test, dst, name in (("camera", PORT, "camera_q75.jpg"), ("pat_qvga", PORT, "pattern_q60.jpg")):
    frames = []
    for line in open(os.path.join(BUILD, test + ".tx")):
        t = line.split()
        if t[0] != "N":
            frames.append((int(t[0]), Ether(bytes.fromhex(t[1])[:-4])))
    pkts = rtp_of(frames, PC_IP, dst)
    got = M.depacketize(pkts)
    hdr, scan = got[-1]
    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(OUT, name), "wb") as f:
        f.write(M.jfif(scan, hdr["w"], hdr["h"], hdr["q"]))
    print(name, "%dx%d Q%d" % (hdr["w"], hdr["h"], hdr["q"]), len(scan), "bytes")
