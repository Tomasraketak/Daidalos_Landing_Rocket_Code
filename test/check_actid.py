#!/usr/bin/env python3
"""
The ACTID program exists twice: common/ariadna_actid.h (flies on the Master)
and Diagnostics/diag_actid.py build_plan() (the console and the video
analyser rebuild the nominal command from it). This checks they are the same
segment for segment, for every mask and a few hold times.

Run by `make actid` after actid_test is built.
"""
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "Ariadna_V2", "Diagnostics"))
from diag_actid import build_plan  # noqa: E402

exe = os.path.join(HERE, "actid_test")
fails = 0
cases = 0
for mask in range(1, 32):
    for hold in (200, 1000, 2500):
        out = subprocess.run([exe, "--dump", str(mask), str(hold)], capture_output=True, text=True,
                             check=True).stdout.split("\n")
        c = [ln.split() for ln in out if ln.strip()]
        py = build_plan(mask, hold)
        cases += 1
        if len(c) != len(py):
            print(f"  FAIL mask {mask} hold {hold}: C {len(c)} segments, Python {len(py)}")
            fails += 1
            continue
        for i, (a, b) in enumerate(zip(c, py)):
            same = (a[0] == b["type"] and a[1] == b["led"] and int(a[2]) == b["group"]
                    and abs(float(a[3]) - b["u0"]) < 1e-5 and abs(float(a[4]) - b["u1"]) < 1e-5
                    and abs(float(a[5]) - b["f_hz"]) < 1e-5 and int(a[6]) == b["dur_ms"])
            if not same:
                print(f"  FAIL mask {mask} hold {hold} segment {i}: C {a} Python {b}")
                fails += 1
                break
for bad in ((0, 1000), (31, 100), (31, 6000)):
    if build_plan(*bad):
        print(f"  FAIL build_plan{bad} should be empty")
        fails += 1
print(f"check_actid: {cases} plans compared C vs Python, {fails} failed")
sys.exit(1 if fails else 0)
