"""Link 1, link 2 and the pen carrier, each in its own local frame (u along +x, v along +y, z = assembly z).

link 1: shoulder axis at u = 0 (horn in an underside recess), elbow servo hanging in a cut-out at u = L1 (ears on top).
link 2: elbow axis at u = 0 (horn in an underside recess), pen head at u = L2 (bore for the sliding carrier with an
        anti-turn key slot), two posts for the lift servo lying on its side (shaft along +v), horn plane at v = HORN_V.
carrier: tube + collar with a lift tab over the horn plane; pen clamped by an M3 screw in a heat-set insert.
Print orientation: link 1 top face down; link 2 underside down (horn recess = short bridge); carrier collar down.
"""
import cadquery as cq
from params import *
from geom import box, zcyl, xcyl, ycyl
import bought as B


def link_body(length_end, z0, z1):
    w = LINK_W / 2
    s = zcyl(0, 0, z0, z1, LINK_W)
    s = s.union(box(0, length_end - w, -w, w, z0, z1))
    s = s.union(zcyl(length_end - w, 0, z0, z1, LINK_W))
    return s


def horn_recess(z0):
    """Pocket for the single-arm horn (arm along +u), 0.3 per side, 0.2 above the horn."""
    c = HORN_RECESS_CLR
    tip_r = HORN_TIP_W / 2 + c
    hub_r = HORN_HUB_D / 2 + c
    zt = z0 + HORN_T + 0.2
    arm = (cq.Workplane("XY").polyline([(0, -hub_r), (HORN_L - HORN_TIP_W / 2, -tip_r), (HORN_L - HORN_TIP_W / 2, tip_r),
                                        (0, hub_r)]).close().extrude(zt - z0 + 1).translate((0, 0, z0 - 1)))
    return arm.union(zcyl(0, 0, z0 - 1, zt, 2 * hub_r)).union(zcyl(HORN_L - HORN_TIP_W / 2, 0, z0 - 1, zt, 2 * tip_r))


def horn_side(s, z0, z1):
    s = s.cut(horn_recess(z0))
    s = s.cut(zcyl(0, 0, z0 - 1, z1 + 1, ACCESS_D))
    for r in HORN_SCREW_R:
        s = s.cut(zcyl(r, 0, z0 - 1, z1 + 1, M2_PILOT))
    return s


def link1():
    s = link_body(L1_END, L1_Z0, L1_Z1)
    s = horn_side(s, L1_Z0, L1_Z1)
    d = SERVO_D / 2 + SLIDE_CLR
    s = s.cut(box(L1 + B.CASE_X0 - SLIDE_CLR, L1 + B.CASE_X1 + SLIDE_CLR, -d, d, L1_Z0 - 1, L1_Z1 + 1))
    for x in B.EAR_X:
        s = s.cut(zcyl(L1 + x, 0, L1_Z0 - 1, L1_Z1 + 1, M2_PILOT))
    return s


def lift_case_v0():
    """v of the lift servo's case bottom: the horn plane centre sits at HORN_V."""
    return HORN_V - (SERVO_HORN_TOP - HORN_T / 2)


def lift_ear_points():
    """(u, z) of the lift servo's ear holes; the holes run along v."""
    return [(LIFT_HUB_U + x, LIFT_HUB_Z) for x in B.EAR_X]


POST_TOP = L2_Z1 + 11.2


def link2():
    s = link_body(L2 + 0.0, L2_Z0, L2_Z1)
    s = s.union(zcyl(L2, 0, L2_Z0, HEAD_TOP, HEAD_OD))
    s = horn_side(s, L2_Z0, L2_Z1)
    # head bore + key slot (+u side)
    s = s.cut(zcyl(L2, 0, L2_Z0 - 1, HEAD_TOP + 1, HEAD_BORE))
    s = s.cut(box(L2, L2 + HEAD_BORE / 2 + KEY_SLOT_D, -KEY_SLOT_W / 2, KEY_SLOT_W / 2, L2_Z0 - 1, HEAD_TOP + 1))
    # lift servo posts behind its ears (ear underside at v = LIFT_POST_V[1])
    v0, v1 = LIFT_POST_V
    for u, z in lift_ear_points():
        post = box(u - LIFT_POST_HALF, u + LIFT_POST_HALF, v0, v1, L2_Z1 - 0.01, POST_TOP)
        s = s.union(post)
    for u, z in lift_ear_points():
        s = s.cut(ycyl(u, z, v0 - 1, v1 + 1, M2_PILOT))
    return s


def carrier(dz=0.0):
    """Pen carrier at lift dz (0 = pen down). Pen axis at (L2, 0)."""
    cb = HEAD_TOP + PEN_GAP + dz
    s = zcyl(L2, 0, cb - TUBE_L, cb + 0.01, CARRIER_OD)
    r = CARRIER_OD / 2
    s = s.union(box(L2 + r - 0.3, L2 + r + KEY_H, -KEY_W / 2, KEY_W / 2, cb - TUBE_L, cb + 0.01))
    s = s.union(zcyl(L2, 0, cb, cb + COLLAR_H, COLLAR_OD))
    u0, u1, v0, v1 = TAB
    s = s.union(box(L2 + u0, L2 + u1, v0, v1, cb, cb + COLLAR_H))
    s = s.cut(zcyl(L2, 0, cb - TUBE_L - 1, cb + COLLAR_H + 1, PEN_BORE))
    s = s.cut(xcyl(0, cb + CLAMP_Z, L2 + PEN_BORE / 2 - 1, L2 + COLLAR_OD / 2 + 1, M3_INSERT_HOLE))
    return s
