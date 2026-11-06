#!/usr/bin/env python3
"""Turn a firmware run's "@cov <bin>" console lines into a functional coverage JSON.

    fw_cov.py <run name> <console log> <out.json>

Fails if the run did not end in SIM PASS or names a bin tb/fcov.py does not know.
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tb"))
from fcov import Coverage  # noqa: E402

run, log, out = sys.argv[1:4]
c = Coverage(run)
text = open(log).read()
for line in text.splitlines():
    if line.startswith("@cov "):
        c.hit(line.split(None, 1)[1].strip())
if "SIM PASS" not in text:
    sys.exit(f"{run}: the firmware run did not pass")
if os.path.exists(out):
    os.unlink(out)
c.save(out)
