"""Assembly: printed parts + bought stand-ins + fasteners in the assembly frame, for one arm pose.

parts(q1, q2, theta)   list of dicts: name, kind (printed|bought|fastener), group (static|link1|link2), shape, colour
screws(q1, q2, theta)  every screw / axis with its point, direction and the hole it needs on each part
declared(a, b)         reason when an overlap between parts a and b is intended
carrier_lift(theta)    carrier lift (mm) produced by the lift horn at angle theta (deg, from +u towards +z)
Default pose: pen down in the centre cell.
"""
import math
from params import *
import base, tower, arm, kin
import bought as B

PLA_ORANGE = (0.93, 0.45, 0.12)
PLA_GREY = (0.30, 0.32, 0.35)
PLA_LIGHT = (0.86, 0.87, 0.89)
SERVO_BLUE = (0.16, 0.30, 0.62)
HORN_WHITE = (0.95, 0.95, 0.93)
STEEL = (0.62, 0.62, 0.66)
GOLD = (0.80, 0.65, 0.25)
PCB = (0.10, 0.35, 0.20)
BLACK = (0.10, 0.10, 0.11)
CARD = (0.98, 0.97, 0.92)
PEN = (0.12, 0.38, 0.80)

DEFAULT_XY = kin.cell_centre(4)
PEN_TIP_Z = -POCKET_D + CARD_T


# ---------------------------------------------------------------- transforms
def rz(p, deg):
    a = math.radians(deg)
    return (p[0] * math.cos(a) - p[1] * math.sin(a), p[0] * math.sin(a) + p[1] * math.cos(a), p[2])


def pose_xform(q1, q2):
    """Transforms (point and direction) for the static frame, the link-1 frame and the link-2 frame."""
    (ex, ey), _ = kin.fk(q1, q2)
    T = {
        "static": (lambda p: p, lambda d: d),
        "link1": (lambda p: rz(p, q1), lambda d: rz(d, q1)),
        "link2": (lambda p: tuple(a + b for a, b in zip(rz(p, q1 + q2), (ex, ey, 0.0))), lambda d: rz(d, q1 + q2)),
    }
    return T


def place(shape, group, q1, q2):
    if group == "static":
        return shape
    if group == "link1":
        return shape.rotate((0, 0, 0), (0, 0, 1), q1)
    (ex, ey), _ = kin.fk(q1, q2)
    return shape.rotate((0, 0, 0), (0, 0, 1), q1 + q2).translate((ex, ey, 0))


def lift_frame(shape):
    """Servo-local -> link-2 frame for the lift servo lying on its side (shaft along +v)."""
    return shape.rotate((0, 0, 0), (1, 0, 0), -90).translate((LIFT_HUB_U, arm.lift_case_v0(), LIFT_HUB_Z))


def flip(shape):
    return shape.rotate((0, 0, 0), (1, 0, 0), 180)


# ---------------------------------------------------------------- pen lift
def horn_profile(theta, n=48):
    """Outline points (u, z) of the lift horn in link-2 coordinates (hub circle + tip circle hull)."""
    a = math.radians(theta)
    hub_r, tip_r = HORN_HUB_D / 2, HORN_TIP_W / 2
    tc = HORN_L - tip_r
    pts = []
    for k in range(n):
        t = 2 * math.pi * k / n
        for cx, r in ((0.0, hub_r), (tc, tip_r)):
            x, z = cx + r * math.cos(t), r * math.sin(t)
            pts.append((LIFT_HUB_U + x * math.cos(a) - z * math.sin(a), LIFT_HUB_Z + x * math.sin(a) + z * math.cos(a)))
    return pts


def carrier_lift(theta):
    u0, u1 = L2 + TAB[0], L2 + TAB[1]
    z_down = HEAD_TOP + PEN_GAP
    top = max([z for u, z in horn_profile(theta) if u0 <= u <= u1] + [-1e9])
    return max(0.0, top - z_down)


# ---------------------------------------------------------------- parts
def parts(q1=None, q2=None, theta=LIFT_DOWN_DEG, groups=("static", "link1", "link2")):
    if q1 is None:
        q1, q2 = kin.ik(*DEFAULT_XY)
    dz = carrier_lift(theta)
    raw = []

    def add(name, kind, group, shape, colour):
        if group in groups:
            raw.append(dict(name=name, kind=kind, group=group, shape=place(shape, group, q1, q2), colour=colour))

    # static
    add("base", "printed", "static", base.make(), PLA_GREY)
    add("tower", "printed", "static", tower.make(), PLA_ORANGE)
    add("servo_sh", "bought", "static", B.servo_body().rotate((0, 0, 0), (0, 0, 1), 90).translate((0, 0, SH_CASE_Z0)),
        SERVO_BLUE)
    add("card", "bought", "static", B.card().translate((0, POCKET_Y0 + (POCKET_L - CARD_L) / 2, -POCKET_D)), CARD)
    kx0, kx1, ky0, ky1 = KEYPAD_POCKET
    add("keypad", "bought", "static", B.keypad().translate((kx0 + 0.5, ky0 + 0.5, -KEYPAD_POCKET_D)), BLACK)
    add("esp32", "bought", "static", B.esp32().translate((ESP_X0, ESP_YC, ESP_RIB[1])), PCB)
    add("dcjack", "bought", "static", B.dc_jack().translate((DCJACK["x"], TOWER_Y0, DCJACK["z"])), BLACK)
    add("rocker", "bought", "static", B.rocker().translate((ROCKER["x"], TOWER_Y0, ROCKER["z"])), BLACK)
    add("levernut_gnd", "bought", "static", B.lever_nut().translate((LEVER_GND[0], LEVER_GND[1], 0)), (0.85, 0.85, 0.80))
    add("levernut_5v", "bought", "static", B.lever_nut().translate((LEVER_5V[0], LEVER_5V[1], 0)), (0.85, 0.85, 0.80))
    add("capacitor", "bought", "static", B.capacitor().translate((CAP_XY[0], CAP_XY[1], 0)), (0.15, 0.20, 0.45))
    for i, (x, y) in enumerate(TOWER_SCREWS):
        add(f"insert_T{i}", "fastener", "static", flip(B.insert_m3()).translate((x, y, 0)), GOLD)
        add(f"screw_T{i}", "fastener", "static", flip(B.m3_shcs(8.0)).translate((x, y, -PLATE_T + M3_HEAD_H + 0.4)), STEEL)
    for i, (x, y) in enumerate(tower.shoulder_ear_holes()):
        add(f"screw_shear{i}", "fastener", "static", B.m2_self_tapper(8.0).translate((x, y, TOWER_TOP + SERVO_EAR_T)), STEEL)
    # link 1 group
    add("horn_sh", "bought", "link1", B.horn().translate((0, 0, SH_CASE_Z0)), HORN_WHITE)
    add("link1", "printed", "link1", arm.link1(), PLA_ORANGE)
    add("servo_el", "bought", "link1", B.servo_body().translate((L1, 0, EL_CASE_Z0)), SERVO_BLUE)
    for i, r in enumerate(HORN_SCREW_R):
        add(f"screw_hsh{i}", "fastener", "link1", flip(B.m2_self_tapper(6.0)).translate((r, 0, L1_Z0)), STEEL)
    add("screw_splsh", "fastener", "link1", B.m2_self_tapper(4.0).translate((0, 0, SH_HORN_TOP)), STEEL)
    for i, x in enumerate(B.EAR_X):
        add(f"screw_elear{i}", "fastener", "link1", B.m2_self_tapper(8.0).translate((L1 + x, 0, L1_Z1 + SERVO_EAR_T)), STEEL)
    # link 2 group
    add("horn_el", "bought", "link2", B.horn().translate((0, 0, EL_CASE_Z0)), HORN_WHITE)
    add("link2", "printed", "link2", arm.link2(), PLA_ORANGE)
    for i, r in enumerate(HORN_SCREW_R):
        add(f"screw_hel{i}", "fastener", "link2", flip(B.m2_self_tapper(6.0)).translate((r, 0, L2_Z0)), STEEL)
    add("screw_splel", "fastener", "link2", B.m2_self_tapper(4.0).translate((0, 0, EL_HORN_TOP)), STEEL)
    add("servo_lift", "bought", "link2", lift_frame(B.servo_body()), SERVO_BLUE)
    add("horn_lift", "bought", "link2", lift_frame(B.horn().rotate((0, 0, 0), (0, 0, 1), -theta)), HORN_WHITE)
    ear_v = arm.lift_case_v0() + SERVO_F + SERVO_EAR_T
    for i, (u, z) in enumerate(arm.lift_ear_points()):
        add(f"screw_liftear{i}", "fastener", "link2",
            B.m2_self_tapper(8.0).rotate((0, 0, 0), (1, 0, 0), -90).translate((u, ear_v, z)), STEEL)
    add("screw_spllift", "fastener", "link2",
        lift_frame(B.m2_self_tapper(4.0).translate((0, 0, SERVO_HORN_TOP))), STEEL)
    add("carrier", "printed", "link2", arm.carrier(dz), PLA_LIGHT)
    cb = HEAD_TOP + PEN_GAP + dz
    add("insert_clamp", "fastener", "link2",
        B.insert_m3().rotate((0, 0, 0), (0, 1, 0), 90).translate((L2 + COLLAR_OD / 2, 0, cb + CLAMP_Z)), GOLD)
    add("screw_clamp", "fastener", "link2",
        B.m3_shcs(CLAMP_SCREW_L).rotate((0, 0, 0), (0, 1, 0), 90)
        .translate((L2 + PEN_D / 2 + CLAMP_SCREW_L, 0, cb + CLAMP_Z)), STEEL)
    add("pen", "bought", "link2", B.pen().translate((L2, 0, PEN_TIP_Z + dz)), PEN)
    return raw


# ---------------------------------------------------------------- screws and axes
def screws(q1=None, q2=None, theta=LIFT_DOWN_DEG):
    if q1 is None:
        q1, q2 = kin.ik(*DEFAULT_XY)
    T = pose_xform(q1, q2)
    dz = carrier_lift(theta)
    out = []

    def add(name, group, p, d, holes):
        fp, fd = T[group]
        out.append(dict(name=name, p=fp(p), d=fd(d), holes=holes))

    for i, (x, y) in enumerate(TOWER_SCREWS):
        add(f"tower T{i} M3x8 ISO 4762", "static", (x, y, 0.0), (0, 0, 1),
            {"base": M3_CLEAR, "tower": M3_INSERT_HOLE, f"insert_T{i}": 3.0, f"screw_T{i}": 3.0})
    for i, (x, y) in enumerate(tower.shoulder_ear_holes()):
        add(f"shoulder ear {i} M2x8", "static", (x, y, 0.0), (0, 0, 1),
            {"servo_sh": SERVO_EAR_HOLE_D, "tower": M2_PILOT, f"screw_shear{i}": M2_SCREW_D})
    for i, r in enumerate(HORN_SCREW_R):
        add(f"shoulder horn {i} M2x6", "link1", (r, 0, 0.0), (0, 0, 1),
            {"horn_sh": HORN_HOLE_D, "link1": M2_PILOT, f"screw_hsh{i}": M2_SCREW_D})
        add(f"elbow horn {i} M2x6", "link2", (r, 0, 0.0), (0, 0, 1),
            {"horn_el": HORN_HOLE_D, "link2": M2_PILOT, f"screw_hel{i}": M2_SCREW_D})
    for i, x in enumerate(B.EAR_X):
        add(f"elbow ear {i} M2x8", "link1", (L1 + x, 0, 0.0), (0, 0, 1),
            {"servo_el": SERVO_EAR_HOLE_D, "link1": M2_PILOT, f"screw_elear{i}": M2_SCREW_D})
    for i, (u, z) in enumerate(arm.lift_ear_points()):
        add(f"lift ear {i} M2x8", "link2", (u, 0, z), (0, 1, 0),
            {"servo_lift": SERVO_EAR_HOLE_D, "link2": M2_PILOT, f"screw_liftear{i}": M2_SCREW_D})
    add("shoulder axis (spline screw)", "static", (0, 0, 0), (0, 0, 1),
        {"servo_sh": SERVO_SPLINE_D, "horn_sh": SERVO_SPLINE_D, "link1": ACCESS_D, "screw_splsh": M2_SCREW_D})
    add("elbow axis (spline screw)", "link1", (L1, 0, 0), (0, 0, 1),
        {"servo_el": SERVO_SPLINE_D, "horn_el": SERVO_SPLINE_D, "link2": ACCESS_D, "screw_splel": M2_SCREW_D})
    add("lift axis (spline screw)", "link2", (LIFT_HUB_U, 0, LIFT_HUB_Z), (0, 1, 0),
        {"servo_lift": SERVO_SPLINE_D, "horn_lift": SERVO_SPLINE_D, "screw_spllift": M2_SCREW_D})
    add("pen axis", "link2", (L2, 0, 0), (0, 0, 1),
        {"link2": HEAD_BORE, "carrier": PEN_BORE, "pen": PEN_D})
    add("pen clamp M3x12", "link2", (0, 0, HEAD_TOP + PEN_GAP + dz + CLAMP_Z), (1, 0, 0),
        {"carrier": M3_INSERT_HOLE, "insert_clamp": 3.0, "screw_clamp": 3.0})
    return out


# ---------------------------------------------------------------- declared overlaps
SELF_TAP = {"screw_shear": "tower", "screw_hsh": "link1", "screw_elear": "link1", "screw_hel": "link2",
            "screw_liftear": "link2"}


def declared(a, b):
    pair = {a, b}

    def has(prefix, part):
        return any(n.startswith(prefix) for n in pair) and part in pair

    if any(n.startswith("insert_") for n in pair) and (pair & {"tower", "carrier"}):
        return "heat-set insert (melt-in)"
    for pre, part in SELF_TAP.items():
        if has(pre, part):
            return "self-tapping thread in a 1.7 mm pilot"
    if has("screw_hsh", "horn_sh") or has("screw_hel", "horn_el"):
        return "self-tapper cuts through the 1.0 mm horn hole"
    if has("screw_spl", "servo_sh") or has("screw_spl", "servo_el") or has("screw_spl", "servo_lift"):
        return "spline screw in the servo spline"
    return None
