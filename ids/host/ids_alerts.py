"""Print the hardware network threat detector's alerts as they arrive (UDP, port 9301 by default).

    python3 ids_alerts.py [rules/demo.rules] [--port 9301] [--json]

With the rule file the rule's message is shown too. --json prints one JSON object per alert
(what the tests read). The board numbers frames from its reset: frame N is the (N+1)-th frame it
sniffed (everything on the wire with a good FCS that isn't for its own MAC).
"""
import argparse
import json
import os
import socket
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import ids_model as M    # noqa: E402
import ids_rules as R    # noqa: E402


def ip(x):
    return socket.inet_ntoa(x.to_bytes(4, "big"))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("rules", nargs="?")
    ap.add_argument("--port", type=int, default=9301)
    ap.add_argument("--bind", default="0.0.0.0")
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args()
    msgs = {r.id: r.msg for r in R.parse_rules(open(a.rules).read())} if a.rules else {}
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind((a.bind, a.port))
    expect, lost_seen = 0, 0
    while True:
        pl, src = s.recvfrom(2048)
        try:
            seq, lost, recs = M.IDS.parse_alerts(pl)
        except (AssertionError, Exception):
            continue
        if seq != expect and not a.json:
            print("# alert datagrams %d..%d missing" % (expect, seq - 1))
        expect = seq + 1
        if lost != lost_seen and not a.json:
            print("# the board lost %d alerts (FIFO full or no collector)" % (lost - lost_seen))
        lost_seen = lost
        for k, proto, rid, sip, dip, sport, dport, off, fno in recs:
            if a.json:
                print(json.dumps({"kind": k, "proto": proto, "rule": rid, "src": ip(sip), "dst": ip(dip),
                                  "sport": sport, "dport": dport, "offset": off, "frame": fno}), flush=True)
            elif k == M.K_GAP:
                why = "restarted by a SYN" if off == 0 else "stream offset %d, data missing" % off
                print("frame %-6d GAP  %s:%d -> %s:%d  %s: stream state reset" % (
                    fno, ip(sip), sport, ip(dip), dport, why), flush=True)
            elif k == M.K_FRAG:
                print("frame %-6d FRAG %s %s:%d -> %s:%d  IP fragments, not inspected" % (
                    fno, {6: "tcp", 17: "udp"}.get(proto, proto), ip(sip), sport, ip(dip), dport), flush=True)
            else:
                print("frame %-6d %-5d %s %s:%d -> %s:%d  at offset %d  %s" % (
                    fno, rid, {6: "tcp", 17: "udp"}.get(proto, proto), ip(sip), sport, ip(dip), dport, off,
                    msgs.get(rid, "")), flush=True)


if __name__ == "__main__":
    main()
