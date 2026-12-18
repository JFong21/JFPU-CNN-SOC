"""bf_listen.py against packets the RTL model builds, and a real UDP round trip on localhost."""
import os
import socket
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import bf_listen as L     # noqa: E402
import bfmodel as M       # noqa: E402
import acoustics as A     # noqa: E402


def _packets(sw=0):
    bits = A.scene([(A.noise_band(500, 4000), -25)], n=64 * (2 * 256 + 20))
    r = M.run_chain(bits, block_log2=8)
    return r, M.audio_and_packets(r, sw=sw, block_log2=8)


def test_parse_model_packets():
    r, (sel, audio, pkts) = _packets()
    assert L.PAY_LEN == M.PAY_LEN and L.NBEAM == M.NBEAM
    p = L.parse(pkts[1])
    assert p["seq"] == 1 and p["blocks"] == 2
    assert p["doa"] == r["doa"][1] and p["angle"] == -25
    assert p["powers"] == list(r["powers"][1])
    assert p["audio"] == list(audio[256:512])
    assert "-25 deg" in L.radar(p) and "^" in L.radar(p)


def test_rejects_other_traffic():
    for junk in (b"", b"BF" + bytes(10), b"XX" + bytes(M.PAY_LEN - 2)):
        try:
            L.parse(junk)
            assert False
        except ValueError:
            pass


def test_udp_roundtrip(tmp_path):
    _, (_, audio, pkts) = _packets()
    port = 25006
    wav = tmp_path / "beam.wav"
    proc = subprocess.Popen([sys.executable, os.path.join(HERE, "bf_listen.py"), "--port",
                             str(port), "--count", "2", "--wav", str(wav)],
                            stdout=subprocess.PIPE, text=True)
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    import time
    deadline = time.time() + 10
    while proc.poll() is None and time.time() < deadline:
        for p in pkts[:2]:
            s.sendto(p, ("127.0.0.1", port))
        time.sleep(0.2)
    out, _ = proc.communicate(timeout=10)
    assert proc.returncode == 0, out
    import wave
    with wave.open(str(wav)) as w:
        got = np.frombuffer(w.readframes(w.getnframes()), dtype="<i2")
    assert len(got) == 512 and (got[:256] == audio[:256]).all()
