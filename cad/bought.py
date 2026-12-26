"""Bought parts as simple stand-ins from datasheet dimensions (docs/sources.md). Values marked ASSUMED in params.py.

Servo local frame (MG90S): case bottom at z = 0, output shaft on the z axis, the case runs from the shaft towards -x
(shaft centre SERVO_SHAFT_END from the case's +x end), ears along x at z = SERVO_F .. SERVO_F + SERVO_EAR_T.
Horn local frame: same axis, the single arm points along +x.
"""
import cadquery as cq
from params import *
from geom import box, zcyl, ycyl, hex_y

CASE_X0 = SERVO_SHAFT_END - SERVO_B          # -17.0
CASE_X1 = SERVO_SHAFT_END                    # 5.8
CASE_XC = (CASE_X0 + CASE_X1) / 2            # -5.6
EAR_X = (CASE_XC - SERVO_EAR_HOLES / 2, CASE_XC + SERVO_EAR_HOLES / 2)   # -19.35, 8.15
EAR_OVER = (SERVO_E - SERVO_B) / 2           # 4.65


def servo_body():
    d = SERVO_D / 2
    s = box(CASE_X0, CASE_X1, -d, d, 0, SERVO_CASE_H)
    s = s.union(box(CASE_X0, CASE_X1, -d, d, SERVO_CASE_H - 0.01, SERVO_C))       # gear cover (envelope)
    ears = box(CASE_X0 - EAR_OVER, CASE_X1 + EAR_OVER, -d, d, SERVO_F, SERVO_F + SERVO_EAR_T)
    for x in EAR_X:
        ears = ears.cut(zcyl(x, 0, SERVO_F - 1, SERVO_F + SERVO_EAR_T + 1, SERVO_EAR_HOLE_D))
    s = s.union(ears)
    s = s.union(zcyl(0, 0, SERVO_C - 0.01, SERVO_A, SERVO_SPLINE_D))
    return s


def horn():
    z1 = SERVO_HORN_TOP
    z0 = z1 - HORN_T
    hub = zcyl(0, 0, HORN_HUB_Z0, z1, HORN_HUB_D)
    tip_r = HORN_TIP_W / 2
    arm = (cq.Workplane("XY").polyline([(0, -HORN_HUB_D / 2), (HORN_L - tip_r, -tip_r), (HORN_L - tip_r, tip_r),
                                        (0, HORN_HUB_D / 2)]).close().extrude(HORN_T).translate((0, 0, z0)))
    arm = arm.union(zcyl(HORN_L - tip_r, 0, z0, z1, HORN_TIP_W))
    s = hub.union(arm)
    for r in HORN_SCREW_R:
        s = s.cut(zcyl(r, 0, z0 - 1, z1 + 1, HORN_HOLE_D))
    s = s.cut(zcyl(0, 0, HORN_HUB_Z0 - 1, z1 + 1, SERVO_SPLINE_D))   # the spline sits in the hub
    return s


def m2_self_tapper(length):
    """Pan-head M2 self-tapping screw, axis +z, under-head face at z = 0, shank towards -z."""
    return zcyl(0, 0, 0, M2_HEAD_H, M2_HEAD_D).union(zcyl(0, 0, -length, 0.01, M2_SCREW_D))


def m3_shcs(length):
    """ISO 4762 M3, under-head face at z = 0, head up, shank down."""
    return zcyl(0, 0, 0, M3_HEAD_H, M3_HEAD_D).union(zcyl(0, 0, -length, 0.01, 3.0))


def insert_m3():
    """Heat-set insert stand-in, axis z, top at z = 0, going down."""
    return zcyl(0, 0, -INSERT_L, 0, INSERT_OD).cut(zcyl(0, 0, -INSERT_L - 1, 1, 3.0))


def esp32():
    """ESP32-S3-DevKitC-1 v1.1 stand-in: PCB, module (ASSUMED 18 x 25.5 x 3.1 at the antenna end), headers pins up,
    pin tails below, USB-C receptacles at the +x end (ASSUMED 9 x 7.4 x 3.2). Local: PCB bottom at z = 0, x 0..L."""
    w = ESP_W / 2
    s = box(0, ESP_L, -w, w, 0, ESP_PCB_T)
    s = s.union(box(0.5, 18.5, -12.75, 12.75, ESP_PCB_T, ESP_PCB_T + 3.1))
    for sy in (1, -1):
        yc = sy * (w - ESP_PIN_IN)
        x0 = ESP_L - 8.0 - 21 * 2.54 - 1.27
        s = s.union(box(x0, ESP_L - 8.0 + 1.27, yc - 1.27, yc + 1.27, ESP_PCB_T, ESP_PCB_T + 2.5))
        s = s.union(box(x0, ESP_L - 8.0 + 1.27, yc - 0.32, yc + 0.32, ESP_PCB_T + 2.5, ESP_PCB_T + 8.5))
        s = s.union(box(x0, ESP_L - 8.0 + 1.27, yc - 0.32, yc + 0.32, -ESP_TAIL, 0.01))
    for yc in (-6.0, 6.0):
        s = s.union(box(ESP_L - 7.4, ESP_L + 1.0, yc - 4.5, yc + 4.5, ESP_PCB_T, ESP_PCB_T + 3.2))
    return s


def keypad():
    s = box(0, KEYPAD_W, 0, KEYPAD_L, 0, KEYPAD_T)
    return s


def dc_jack():
    """Panel DC jack (ASSUMED DC-022 style): axis along +y local into the box, flange outside. Local origin = panel
    outer face centre, wall thickness WALL."""
    flange = ycyl(0, 0, -2.0, 0.0, 15.0)
    body = ycyl(0, 0, -0.01, WALL + 16.0, 11.0)
    nut = hex_y(0, 0, WALL, WALL + 2.5, 15.0)
    return flange.union(body).union(nut)


def rocker():
    """KCD11 mini rocker (bezel 15 x 10.5 x 2 ASSUMED, body 13.6 x 8.8 x 14 deep ASSUMED). Local origin = panel outer
    face centre, long side along z, body towards +y."""
    bezel = box(-5.25, 5.25, -2.0, 0, -7.5, 7.5)
    body = box(-4.4, 4.4, 0, 14.0, -6.8, 6.8)
    return bezel.union(body)


def lever_nut():
    """5-port lever wire connector (S31): x across the ports, y = wire direction (entries on the +y face), z up."""
    return box(0, LEVER_W, 0, LEVER_D, 0, LEVER_H)


def capacitor():
    return zcyl(0, 0, 0, 12.5, 8.0)       # 470 uF 16 V radial (ASSUMED 8 x 12.5)


def pen():
    """Marker stand-in: tip at z = 0, cone to the barrel, barrel PEN_D up to PEN_LEN."""
    tip = cq.Workplane("XY").add(cq.Solid.makeCone(0.6, PEN_D / 2, 12.0, cq.Vector(0, 0, 0), cq.Vector(0, 0, 1)))
    return tip.union(zcyl(0, 0, 11.99, PEN_LEN, PEN_D))


def card():
    return box(-CARD_W / 2, CARD_W / 2, 0, CARD_L, 0, CARD_T)
