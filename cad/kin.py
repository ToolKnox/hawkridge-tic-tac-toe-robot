"""Planar kinematics of the 2-link arm (pure Python, no CadQuery). Shared by the CAD, the geometry check and the
firmware spec, so the numbers in docs/firmware-spec.md come from the same code.

Frame: shoulder axis at (0, 0), +x to the builder's right, +y towards the player (away from the tower), angles in
degrees counter-clockwise seen from above.
  q1 = direction of link 1 (shoulder -> elbow) from +x
  q2 = angle of link 2 relative to link 1 (0 = straight), positive counter-clockwise
Servo angle s (0..180, 90 = middle of travel): q1 = s1 - 90 + Q1_MID, q2 = s2 - 90 + Q2_MID
(the firmware's calibration replaces this nominal map with a measured one).
"""
import math

from params import L1, L2, ELBOW_SIGN, Q1_MID, Q2_MID, CELL, GRID_CY, MARK_FRAC, PARK_XY, CAL_MARKS, DRAW_MARGIN


def ik(x, y, sign=None):
    """Tip (x, y) -> (q1, q2) in degrees, or None when out of reach. sign: +1 / -1 elbow branch."""
    sign = ELBOW_SIGN if sign is None else sign
    r2 = x * x + y * y
    c2 = (r2 - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    if c2 < -1 or c2 > 1:
        return None
    q2 = sign * math.acos(c2)
    q1 = math.atan2(y, x) - math.atan2(L2 * math.sin(q2), L1 + L2 * math.cos(q2))
    return math.degrees(q1), math.degrees(q2)


def fk(q1, q2):
    a, b = math.radians(q1), math.radians(q1 + q2)
    ex, ey = L1 * math.cos(a), L1 * math.sin(a)
    return (ex, ey), (ex + L2 * math.cos(b), ey + L2 * math.sin(b))


def servo_angles(q1, q2):
    return q1 + 90.0 - Q1_MID, q2 + 90.0 - Q2_MID


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def grid_lines():
    """The four grid lines as ((x0, y0), (x1, y1)); the grid is 3 x 3 cells of CELL mm centred at (0, GRID_CY)."""
    h = 1.5 * CELL
    out = []
    for k in (-0.5, 0.5):
        out.append(((k * CELL, GRID_CY - h), (k * CELL, GRID_CY + h)))   # vertical lines
        out.append(((-h, GRID_CY + k * CELL), (h, GRID_CY + k * CELL)))  # horizontal lines
    return out


def cell_centre(i):
    """Cell 0..8, row-major as the player sees it from the front (+y side, facing -y): 0 = top-left = the far row
    (low y) on the player's left (+x). Keypad key k (1..9) = cell k - 1."""
    r, c = divmod(i, 3)
    return ((1 - c) * CELL, GRID_CY + (r - 1) * CELL)


def x_strokes(i):
    cx, cy = cell_centre(i)
    a = MARK_FRAC * CELL / 2
    return [((cx - a, cy - a), (cx + a, cy + a)), ((cx - a, cy + a), (cx + a, cy - a))]


def o_points(i, n=24):
    cx, cy = cell_centre(i)
    a = MARK_FRAC * CELL / 2
    return [(cx + a * math.cos(2 * math.pi * k / n), cy + a * math.sin(2 * math.pi * k / n)) for k in range(n + 1)]


def draw_region():
    """Rectangle the firmware lets the pen reach (grid + margin): x0, x1, y0, y1."""
    h = 1.5 * CELL + DRAW_MARGIN
    return -h, h, GRID_CY - h, GRID_CY + h


def sample_points(step=3.0):
    """Every point the pen can be sent to: the draw rectangle on a grid, the park point, the calibration marks."""
    x0, x1, y0, y1 = draw_region()
    pts = []
    nx, ny = int(round((x1 - x0) / step)), int(round((y1 - y0) / step))
    for i in range(nx + 1):
        for j in range(ny + 1):
            pts.append((x0 + (x1 - x0) * i / nx, y0 + (y1 - y0) * j / ny))
    pts.append(PARK_XY)
    pts += list(CAL_MARKS)
    # straight pen-up moves from the park point to the four corners of the draw rectangle
    for cx, cy in ((x0, y0), (x1, y0), (x0, y1), (x1, y1)):
        for k in range(1, 20):
            t = k / 20
            pts.append((PARK_XY[0] + (cx - PARK_XY[0]) * t, PARK_XY[1] + (cy - PARK_XY[1]) * t))
    return pts


def ranges(sign=None, step=3.0):
    s1s, s2s, bad = [], [], []
    for p in sample_points(step):
        q = ik(*p, sign=sign)
        if q is None:
            bad.append(p)
            continue
        s1, s2 = servo_angles(*q)
        s1s.append(s1)
        s2s.append(s2)
    return (min(s1s), max(s1s)), (min(s2s), max(s2s)), bad


if __name__ == "__main__":
    for sg in (1, -1):
        print("sign", sg, ranges(sg))
