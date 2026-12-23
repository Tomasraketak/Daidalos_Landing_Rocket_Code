#!/usr/bin/env python3
"""
The 3-D rocket of the diagnostic console must put the fins where the guidance
has them (common/guidance.h FRAMES): fin i at i * 90 deg from g about b, and a
positive deflection turns the leading (nose) edge towards n = b x r.
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "Ariadna_V2", "Diagnostics"))
try:
    import daidalos_widgets as w
except ImportError as e:
    print(f"check_rocket_view: skipped ({e})")
    sys.exit(0)


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


fails = 0
b = tuple(-x for x in w.BODY_NOSE)              # the thrust axis
u1 = w.BODY_FIN1
u2 = cross(b, u1)
want = (u1, u2, tuple(-x for x in u1), tuple(-x for x in u2))
for i in range(4):
    r, pts, normal = w.fin_shape(i, 10.0)
    r, normal = w.airframe(*r), w.airframe(*normal)
    pts = [w.airframe(*v) for v in pts]
    n = cross(b, want[i])
    ok = (dot(r, want[i]) > 0.999                                   # stands where the guidance has it
          and dot(pts[0], n) > 1e-3 and dot(pts[3], n) < -1e-3      # leading edge to n, trailing edge away
          and dot(pts[0], b) < dot(pts[3], b)                       # the first corner is on the nose side
          and all(abs(dot(tuple(p[k] - pts[0][k] for k in range(3)), normal)) < 1e-9 for p in pts))   # flat
    if not ok:
        fails += 1
        print(f"FAIL: fin {i + 1} is drawn on the wrong side or turned the wrong way")
print(f"check_rocket_view: 4 fins, {fails} failures")
sys.exit(1 if fails else 0)
