"""Real TVC (and fin) travel for the GUI. Qt-free mirror of the flight code.

Sources (test/tvc_gui_test.py fails if they drift apart):
  common/guidance.h        dg_tvc_limit()  - collision-free NOZZLE angles
  common/ariadna_linkage.h ARIADNA_LINK_TVC_OUTER / _INNER / _FIN - servo <-> output
Angles are degrees. + nozzle = the direction of a positive flight command.
"""
import math

Y_MIN_DEG, Y_MAX_DEG = -5.25, 4.5

# (servo arm h, link L, output arm a) in mm
LINK_OUTER = (15.1, 34.85, 26.0)    # body servo -> outer gimbal ring
LINK_INNER = (51.0, 14.0, 95.0)     # servo on the ring -> motor
LINK_FIN = (12.1, 31.8, 23.0)       # fin servo -> fin


def x_limits(y_deg: float) -> tuple[float, float]:
    """Nozzle X range at a given nozzle Y."""
    y = max(Y_MIN_DEG, min(Y_MAX_DEG, y_deg))
    lo = (-8.25 if y <= -0.25 else -7.75 if y <= 0.25 else -7.25 if y <= 0.75 else
          -6.75 if y <= 3.25 else -5.75 if y <= 3.75 else -4.75)
    return lo, (7.75 if y <= 4.25 else 7.25)


X_ENVELOPE = (-8.25, 7.75)          # over every Y


def link_of(key: str, outer: int) -> tuple[float, float, float]:
    """outer = srv.tvc_outer: which servo drives the outer ring (0 = TVC X)."""
    is_x = key == "tvc_x"
    return LINK_OUTER if is_x == (outer == 0) else LINK_INNER


def _exact(link, q: float) -> float:
    h, l, a = link
    q = math.radians(q)
    x, y = l + a * math.sin(q), h + a * (1.0 - math.cos(q))
    r2 = x * x + y * y
    c = (r2 + h * h - l * l) / (2.0 * h * math.sqrt(r2))
    return math.degrees(math.atan2(x, y) - math.acos(max(-1.0, min(1.0, c))))


def servo_deg(link, nozzle: float) -> float:
    return 0.5 * (_exact(link, nozzle) - _exact(link, -nozzle))


def nozzle_deg(link, servo: float) -> float:
    lo, hi = -15.0, 15.0            # far beyond the travel, short of the lock-up
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        if servo_deg(link, mid) < servo:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)
