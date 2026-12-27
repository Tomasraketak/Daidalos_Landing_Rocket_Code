#!/usr/bin/env python3
"""The GUI's TVC limits (gui/tvc_geom.py) must equal the flight code's."""
import os
import re
import sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "Ariadna_V2")
sys.path.insert(0, os.path.join(ROOT, "Examples", "Actuator_Console", "gui"))
import tvc_geom as tvc  # noqa: E402


def read(name):
    with open(os.path.join(ROOT, "common", name), encoding="utf-8") as f:
        return f.read()


g, l = read("guidance.h"), read("ariadna_linkage.h")
assert float(re.search(r"DG_TVC_Y_MIN_DEG\s+\((\S+?)f\)", g).group(1)) == tvc.Y_MIN_DEG
assert float(re.search(r"DG_TVC_Y_MAX_DEG\s+(\S+?)f", g).group(1)) == tvc.Y_MAX_DEG
body = g[g.index("static inline void dg_tvc_limit"):]
body = body[:body.index("\n}")]
for name, idx in (("lo", 0), ("hi", 1)):
    expr = re.search(rf"const float {name} = (.*?);", body, re.S).group(1)
    steps = [(float(a), float(b)) for a, b in re.findall(r"y <=\s*(-?[\d.]+)f \? (-?[\d.]+)f", expr)]
    last = float(re.findall(r":\s*(-?[\d.]+)f\s*$", expr)[0])
    for i in range(-525, 451):
        y = i / 100.0
        want = next((v for edge, v in steps if y <= edge), last)
        assert tvc.x_limits(y)[idx] == want, (name, y)
for name, link in (("OUTER", tvc.LINK_OUTER), ("INNER", tvc.LINK_INNER), ("FIN", tvc.LINK_FIN)):
    nums = re.search(rf"ARIADNA_LINK_{'' if name == 'FIN' else 'TVC_'}{name}\s*=\s*{{([^}}]*)}}", l).group(1)
    assert tuple(float(x.strip().rstrip("f")) for x in nums.split(",")[:3]) == link, name
    for q in (-8.25, -2.0, 0.0, 4.5, 7.75):
        assert abs(tvc.nozzle_deg(link, tvc.servo_deg(link, q)) - q) < 1e-6
print("tvc_gui: GUI TVC limits match the flight code")
