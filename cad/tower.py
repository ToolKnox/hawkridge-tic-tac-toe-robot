"""Tower: open-bottom box behind the card. The shoulder servo hangs in a cut-out of the top by its ears; inside sit
the ESP32 (cradle on the base plate), the power wiring, the DC jack and the rocker in the back wall. Four M3 inserts
in the corner bosses take the screws from under the base plate. Printed upside down (top face on the bed)."""
from params import *
from geom import box, zcyl, y_teardrop
import bought as B


def shoulder_ear_holes():
    """Global (x, y) of the shoulder servo's ear holes (servo turned +90 deg: local x -> global +y)."""
    return [(0.0, x) for x in B.EAR_X]


def make():
    s = box(TOWER_X0, TOWER_X1, TOWER_Y0, TOWER_Y1, 0, TOWER_TOP)
    s = s.cut(box(TOWER_X0 + WALL, TOWER_X1 - WALL, TOWER_Y0 + WALL, TOWER_Y1 - WALL, -1, TOWER_TOP - TOP_T))
    h = CORNER_BOSS / 2
    for x, y in TOWER_SCREWS:
        s = s.union(box(x - h, x + h, y - h, y + h, 0, TOWER_TOP - TOP_T + 0.01))
    # bosses under the top for the servo-ear screws, outside the case cut-out
    cy0, cy1 = B.CASE_X0 - SLIDE_CLR, B.CASE_X1 + SLIDE_CLR     # case along global y
    bx = EAR_BOSS[0] / 2
    zb = TOWER_TOP - EAR_BOSS[2]
    s = s.union(box(-bx, bx, cy1, TOWER_Y1 - WALL + 0.01, zb, TOWER_TOP - TOP_T + 0.01))
    s = s.union(box(-bx, bx, B.EAR_X[0] - EAR_BOSS[1] / 2 - 2.0, cy0, zb, TOWER_TOP - TOP_T + 0.01))
    # servo case cut-out and ear pilots
    d = SERVO_D / 2 + SLIDE_CLR
    s = s.cut(box(-d, d, cy0, cy1, zb - 1, TOWER_TOP + 1))
    for x, y in shoulder_ear_holes():
        s = s.cut(zcyl(x, y, zb - 1, TOWER_TOP + 1, M2_PILOT))
    # inserts from below
    for x, y in TOWER_SCREWS:
        s = s.cut(zcyl(x, y, -1, M3_INSERT_DEPTH, M3_INSERT_HOLE))
    # lead hole for the arm servos
    cx, cy, cd = CABLE_HOLE
    s = s.cut(zcyl(cx, cy, TOWER_TOP - TOP_T - 1, TOWER_TOP + 1, cd))
    # back wall: DC jack (teardrop, roof towards the print's top = assembly -z) and rocker
    s = s.cut(y_teardrop(DCJACK["x"], DCJACK["z"], TOWER_Y0 - 1, TOWER_Y0 + WALL + 1, DCJACK["hole"], up=-1))
    s = s.cut(box(ROCKER["x"] - ROCKER["w"] / 2, ROCKER["x"] + ROCKER["w"] / 2, TOWER_Y0 - 1, TOWER_Y0 + WALL + 1,
                  ROCKER["z"] - ROCKER["h"] / 2, ROCKER["z"] + ROCKER["h"] / 2))
    # right wall: USB-C slot at the ESP32's USB end
    uz = ESP_RIB[1] + ESP_PCB_T + 1.6
    s = s.cut(box(TOWER_X1 - WALL - 1, TOWER_X1 + 1, ESP_YC - USB_SLOT[0] / 2, ESP_YC + USB_SLOT[0] / 2,
                  uz - USB_SLOT[1] / 2, uz + USB_SLOT[1] / 2))
    return s
