"""The line walker (sl_line.sv) on every line shape the map can hold: formal/sl_line proves each
step (a king's move towards the end, within half a cell of the line); this checks that every
line, for all dx, dy in 0..511 and all four directions, has exactly max(dx, dy) + 1 cells and stops
on its end, which the proof takes as given (about 1 million lines, 360 million clocks)."""
import os
import re

import sldv as V


def test_every_line():
    stride = int(os.environ.get("SL_LINE_STRIDE", "1"))
    exe = V.build("sl_line_tb", [os.path.join(V.RTL, "sl_line.sv"), os.path.join(V.TB, "sl_line_tb.sv")])
    d = V.run(exe, "line", ["+stride=%d" % stride], timeout=3600)
    out = open(os.path.join(d, "sim.log")).read()
    m = re.search(r"lines (\d+) errors (\d+)", out)
    assert m, out[-2000:]
    n = (len(range(0, 512, stride)) ** 2) * 4
    assert int(m.group(1)) == n and int(m.group(2)) == 0, out[-2000:]
