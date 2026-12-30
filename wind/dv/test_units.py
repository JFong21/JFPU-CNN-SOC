"""wt_prims on their own: the delay lines (several lengths, random clock enable) and the 9-stage
square root on all 65,536 inputs. The solver's stencil taps are only right if every delay is exact."""
import os
import subprocess

import wt_sim as s


def test_delay_lines_and_isqrt():
    exe = s.build("wt_unit_tb", [os.path.join(s.RTL, "wt_prims.sv"), os.path.join(s.HERE, "tb", "wt_unit_tb.sv")], {}, "wt_unit")
    out = subprocess.run([exe], check=True, capture_output=True, text=True).stdout
    rows = [l.split() for l in out.splitlines() if l.startswith("UNIT")]
    assert len(rows) == 7
    for _, name, n, err in rows:
        assert int(n) > 1000 and int(err) == 0, (name, n, err)
