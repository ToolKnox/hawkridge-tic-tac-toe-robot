"""Base plate: card pocket with engraved calibration crosses, keypad pocket, ESP32 cradle (inside the tower
footprint), counterbored holes for the tower screws, underside cable groove from the keypad tail to the tower.
Printed bottom face down (the groove and counterbores are short bridges on the bed side)."""
import math
import cadquery as cq
from params import *
from geom import box, zcyl, plate_outline


def groove():
    g = None
    pts = GROOVE_PATH
    for (x0, y0), (x1, y1) in zip(pts[:-1], pts[1:]):
        w = GROOVE_W / 2
        seg = box(min(x0, x1) - w, max(x0, x1) + w, min(y0, y1) - w, max(y0, y1) + w, -PLATE_T - 1, -PLATE_T + GROOVE_D)
        g = seg if g is None else g.union(seg)
    return g


def cross(x, y):
    a, w = ENGRAVE_L / 2, ENGRAVE_W / 2
    z0 = -POCKET_D - ENGRAVE_D
    return box(x - a, x + a, y - w, y + w, z0, -POCKET_D + 0.01).union(box(x - w, x + w, y - a, y + a, z0, -POCKET_D + 0.01))


def esp_cradle():
    yc = ESP_YC
    x0, x1 = ESP_X0, ESP_X0 + ESP_L
    rib = box(x0 + 1.0, x1 - 2.0, yc - ESP_RIB[0] / 2, yc + ESP_RIB[0] / 2, -0.01, ESP_RIB[1])
    side = ESP_W / 2 + SLIDE_CLR
    walls = box(x0 + 4.0, x1 - 12.0, yc - side - 2.0, yc - side, -0.01, ESP_SIDE_H)
    walls = walls.union(box(x0 + 4.0, x1 - 12.0, yc + side, yc + side + 2.0, -0.01, ESP_SIDE_H))
    stop = box(x0 - SLIDE_CLR - 2.0, x0 - SLIDE_CLR, yc - 6.0, yc + 6.0, -0.01, ESP_RIB[1] + ESP_PCB_T + 1.5)
    return rib.union(walls).union(stop)


def make():
    s = plate_outline(PLATE_X0, PLATE_X1, PLATE_Y0, PLATE_Y1, PLATE_CHAMFER, -PLATE_T, 0)
    # card pocket + finger notch + calibration crosses
    s = s.cut(box(-POCKET_W / 2, POCKET_W / 2, POCKET_Y0, POCKET_Y0 + POCKET_L, -POCKET_D, 1))
    s = s.cut(zcyl(0, POCKET_Y0 + POCKET_L, -NOTCH_D, 1, 2 * NOTCH_R))
    for x, y in CAL_MARKS:
        s = s.cut(cross(x, y))
    # keypad pocket and the front-edge notch where its tail wraps under the plate
    kx0, kx1, ky0, ky1 = KEYPAD_POCKET
    s = s.cut(box(kx0, kx1, ky0, ky1, -KEYPAD_POCKET_D, 1))
    tx = (kx0 + kx1) / 2
    s = s.cut(box(tx - TAIL_NOTCH_W / 2, tx + TAIL_NOTCH_W / 2, PLATE_Y1 - TAIL_NOTCH_D, PLATE_Y1 + 1, -PLATE_T - 1, 1))
    # underside groove and the wire hole up into the tower
    s = s.cut(groove())
    wx, wy, ws, wt = WIRE_HOLE
    s = s.cut(box(wx - ws / 2, wx + ws / 2, wy - wt / 2, wy + wt / 2, -PLATE_T - 1, 1))
    # tower screws: clearance hole + counterbore from below
    for x, y in TOWER_SCREWS:
        s = s.cut(zcyl(x, y, -PLATE_T - 1, 1, M3_CLEAR))
        s = s.cut(zcyl(x, y, -PLATE_T - 1, -PLATE_T + M3_HEAD_H + 0.4, M3_CBORE_D))
    s = s.union(esp_cradle())
    return s
