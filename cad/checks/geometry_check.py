"""Geometry acceptance for tic-tac-toe-robot (originals rule 4). Re-runnable by the reviewer:

    cd cad && ../../../.tools/cq-venv/bin/python export.py && ../../../.tools/cq-venv/bin/python checks/geometry_check.py

Checks
 1. every STL in out/stl is manifold (vertices welded by exact position, every edge shared by exactly two triangles,
    consistent orientation, no degenerate triangles) and its bbox equals the CAD part's (tol 0.01 mm); bed fit
 2. assembly interference in two poses (pen down in the centre cell, pen up at the park point): pairwise
    intersection volume of every part; overlaps only where declared (inserts, self-tapping screws, spline screws)
 3. every screw has a hole on each listed part whose axis lies <= 0.05 mm from the screw axis; the three servo axes
    and the pen axis line up with the bores of every part on them (checked in both poses)
 4. arm travel: every point the firmware can send the pen to (draw rectangle on a 6 mm grid, park point,
    calibration marks, straight pen-up moves park -> corners) is reachable on the firmware's elbow branch with both
    servo angles inside SERVO_LIMIT; at each pose the link-1 and link-2 groups keep >= MOVE_CLR from every static
    part and from each other (pen up), and with the pen down only the pen tip touches the card
 5. pen lift: horn angle sampled LIFT_DOWN..LIFT_UP in 2 deg steps: lift 0 with the pen down, >= PEN_LIFT at
    LIFT_UP, horn tip under the lift tab, horn / carrier contact only (<= CONTACT_EPS), horn >= MOVE_CLR from link 2,
    carrier never touches the head bore or the lift-servo posts
 6. layout: card pocket takes 4 x 6 in and A6, draw area inside the card, calibration marks inside the pocket, USB
    slot in front of the ESP32 receptacles, Dupont keep-outs above both header rows free, wire keep-outs in front of
    both lever connectors free and inside the tower, groove reaches the tail
    notch and the wire hole, centre of mass inside the plate in the worst pose, shoulder load, print estimates
Writes checks/results.json (or results-mutation-<m>.json). Exit code 1 on any failure.
MUTATE=hole|overlap|reach|lift|window|thin|lever breaks the design on purpose; the check must then FAIL (self-test).
"""
import itertools
import json
import math
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.path.dirname(HERE)
sys.path.insert(0, CAD)
os.chdir(CAD)

import cadquery as cq  # noqa: E402
from OCP.BRepAdaptor import BRepAdaptor_Surface  # noqa: E402
from OCP.BRepExtrema import BRepExtrema_DistShapeShape  # noqa: E402
import params  # noqa: E402

MUT = os.environ.get("MUTATE", "")
if MUT == "reach":          # short link 2: the far grid corners are out of reach
    params.L2 = 60.0
if MUT == "lift":           # horn stops at 20 deg: the pen is not lifted enough
    params.LIFT_UP_DEG = 20.0
if MUT == "window":         # shoulder horn fitted 60 deg off: servo angles leave the window
    params.Q1_MID = -25.0
if MUT == "thin":           # thin links: the elbow servo hanging under link 1 scrapes over the tower top
    params.LINK_T = 3.5
    params.L1_Z1 = params.L1_Z0 + params.LINK_T
    params.EL_CASE_Z0 = params.L1_Z1 - params.SERVO_F
    params.EL_HORN_TOP = params.EL_CASE_Z0 + params.SERVO_HORN_TOP
    params.L2_Z0 = params.EL_HORN_TOP - params.HORN_T
    params.L2_Z1 = params.L2_Z0 + params.LINK_T
    params.LIFT_HUB_Z = params.L2_Z1 + params.SERVO_D / 2
    params.HEAD_TOP = params.LIFT_HUB_Z + params.HEAD_TOP_ABOVE_HUB
if MUT == "lever":          # capacitor back near the old spot: it sits in the GND connector's wire keep-out
    params.CAP_XY = (-24.0, 5.6)
if MUT == "reach":
    params.L2_END = params.L2 + 12.0
    params.LIFT_HUB_U = params.L2 - 24.0
from params import *  # noqa: E402,F401
import kin  # noqa: E402
import assembly  # noqa: E402
import export  # noqa: E402
import bought as B  # noqa: E402
import arm  # noqa: E402
from geom import box  # noqa: E402

TOL_BBOX = 0.01
TOL_AXIS = 0.05
VOL_EPS = 1e-3
BED = 220.0
TRAVEL_STEP = 6.0
STATIC_ATTACHED = {"link1": {"servo_sh"}, "link2": set()}   # horn/spline screw sit on the shoulder servo spline


def read_stl(path):
    data = open(path, "rb").read()
    tris = []
    if data[:5] == b"solid" and b"facet" in data[:400]:
        verts = [tuple(float(v) for v in line.split()[1:4]) for line in data.decode().splitlines()
                 if line.split()[:1] == ["vertex"]]
        tris = [verts[i:i + 3] for i in range(0, len(verts), 3)]
    else:
        n = struct.unpack("<I", data[80:84])[0]
        for i in range(n):
            v = struct.unpack("<12f", data[84 + 50 * i:84 + 50 * i + 48])
            tris.append([v[3:6], v[6:9], v[9:12]])
    return tris


def stl_check(path):
    tris = read_stl(path)
    idx, faces = {}, []
    for t in tris:
        faces.append([idx.setdefault(v, len(idx)) for v in t])
    degenerate = sum(1 for f in faces if len(set(f)) < 3)
    edges = {}
    for f in faces:
        for a, b in ((f[0], f[1]), (f[1], f[2]), (f[2], f[0])):
            edges.setdefault((min(a, b), max(a, b)), []).append((a, b))
    bad = sum(1 for e in edges.values() if len(e) != 2)
    misoriented = sum(1 for e in edges.values() if len(e) == 2 and e[0] == e[1])
    xs, ys, zs = zip(*idx.keys())
    bb = [min(xs), min(ys), min(zs), max(xs), max(ys), max(zs)]
    return dict(triangles=len(faces), vertices=len(idx), non_manifold_edges=bad, misoriented_edges=misoriented,
                degenerate=degenerate, bbox=[round(v, 4) for v in bb])


def cyl_axes(shape):
    out = []
    for f in shape.Faces():
        if f.geomType() != "CYLINDER":
            continue
        c = BRepAdaptor_Surface(f.wrapped).Cylinder()
        loc, d = c.Location(), c.Axis().Direction()
        out.append(dict(p=(loc.X(), loc.Y(), loc.Z()), d=(d.X(), d.Y(), d.Z()), r=c.Radius()))
    return out


def axis_distance(p0, d0, p1):
    v = [p1[i] - p0[i] for i in range(3)]
    t = sum(v[i] * d0[i] for i in range(3))
    return math.sqrt(sum((v[i] - t * d0[i]) ** 2 for i in range(3)))


def bb_overlap(a, b, m=0.0):
    return not (a.xmax < b.xmin - m or b.xmax < a.xmin - m or a.ymax < b.ymin - m or b.ymax < a.ymin - m or
                a.zmax < b.zmin - m or b.zmax < a.zmin - m)


def inter_vol(a, b):
    try:
        return a.intersect(b).Volume()
    except Exception:  # pragma: no cover
        return float("nan")


def dist(a, b):
    d = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    d.Perform()
    return d.Value()


def best_hole(axes, p, d, dia):
    cands = [c for c in axes if abs(abs(sum(c["d"][i] * d[i] for i in range(3))) - 1) < 1e-6 and abs(2 * c["r"] - dia) < 1e-3]
    return min((axis_distance(p, d, c["p"]) for c in cands), default=None)


def interference(P, fail, tag):
    solids = {p["name"]: p["shape"].val() for p in P}
    boxes = {n: s.BoundingBox() for n, s in solids.items()}
    out = []
    for a, b in itertools.combinations(sorted(solids), 2):
        if not bb_overlap(boxes[a], boxes[b]):
            continue
        v = inter_vol(solids[a], solids[b])
        if v > VOL_EPS or v != v:
            why = assembly.declared(a, b)
            out.append(dict(a=a, b=b, volume_mm3=round(v, 4), declared=why))
            if not why:
                fail.append(f"interference [{tag}] {a}/{b} {v:.4f}")
    return out, solids


def holes(solids, scr, fail, tag):
    cache = {}
    rows = []
    for s in scr:
        row = dict(item=s["name"], parts={})
        for part, dia in s["holes"].items():
            if part not in cache:
                cache[part] = cyl_axes(solids[part])
            o = best_hole(cache[part], s["p"], s["d"], dia)
            ok = o is not None and o <= TOL_AXIS
            row["parts"][part] = dict(hole_d=dia, axis_offset=None if o is None else round(o, 5), ok=ok)
            if not ok:
                fail.append(f"hole [{tag}] {s['name']} on {part}")
        rows.append(row)
    return rows


def estimate(shape):
    vol, area = shape.Volume(), shape.Area()
    skin = min(vol, area * SKIN_MM)
    v = skin + (vol - skin) * INFILL
    return dict(solid_cm3=round(vol / 1000, 1), est_g=round(v / 1000 * PLA_DENSITY, 1),
                est_min=round(v / FLOW_MM3_S / 60, 0))


def main():
    res, fail = dict(ok=True, mutation=MUT), []
    # ------------------------------------------------------------ 1. STL
    shapes = export.printed_shapes()
    st = {}
    for fname, r in shapes.items():
        cad_bb = [round(v, 4) for v in export.tight_bbox(r["shape"])]
        s = stl_check(os.path.join(CAD, "out", "stl", f"{fname}.stl"))
        s["cad_bbox"] = cad_bb
        s["bbox_max_dev"] = round(max(abs(a - b) for a, b in zip(s["bbox"], cad_bb)), 5)
        s["bed_fit"] = (cad_bb[3] - cad_bb[0]) <= BED and (cad_bb[4] - cad_bb[1]) <= BED
        s["ok"] = (s["non_manifold_edges"] == 0 and s["misoriented_edges"] == 0 and s["degenerate"] == 0
                   and s["bbox_max_dev"] <= TOL_BBOX and s["bed_fit"])
        s.update(estimate(r["shape"]))
        if not s["ok"]:
            fail.append(f"stl {fname}")
        st[fname] = s
    res["stl"] = st
    print("STL:", {k: (v["ok"], v["triangles"], v["bbox_max_dev"]) for k, v in st.items()}, flush=True)

    # ------------------------------------------------------------ 2 + 3. two poses
    poses = {"pen down, centre cell": (kin.ik(*kin.cell_centre(4)), LIFT_DOWN_DEG),
             "pen up, park point": (kin.ik(*PARK_XY), LIFT_UP_DEG)}
    res["interference"], res["holes"] = {}, {}
    worst = 0.0
    for tag, (q, th) in poses.items():
        if q is None:
            fail.append(f"pose {tag} unreachable")
            continue
        P = assembly.parts(q[0], q[1], th)
        if MUT == "overlap":
            for p in P:
                if p["name"] == "esp32":
                    p["shape"] = p["shape"].translate((0, 0, -0.5))
        inter, solids = interference(P, fail, tag)
        res["interference"][tag] = inter
        scr = assembly.screws(q[0], q[1], th)
        if MUT == "hole":
            scr[0]["p"] = (scr[0]["p"][0] + 0.1, scr[0]["p"][1], scr[0]["p"][2])
        rows = holes(solids, scr, fail, tag)
        res["holes"][tag] = rows
        w = max((d["axis_offset"] or 0) for r in rows for d in r["parts"].values())
        worst = max(worst, w)
        print(f"[{tag}] bodies {len(P)}, undeclared overlaps",
              [(i["a"], i["b"], i["volume_mm3"]) for i in inter if not i["declared"]],
              "declared", len([i for i in inter if i["declared"]]), "| holes", len(rows), "worst", w, flush=True)
    res["parts_count"] = len(P)
    res["holes_worst_offset"] = worst

    # ------------------------------------------------------------ 4. arm travel
    pts = kin.sample_points(TRAVEL_STEP)
    s1r, s2r, unreach, outwin = [1e9, -1e9], [1e9, -1e9], [], []
    poses_q = []
    for p in pts:
        q = kin.ik(*p)
        if q is None:
            unreach.append(p)
            continue
        s1, s2 = kin.servo_angles(*q)
        s1r = [min(s1r[0], s1), max(s1r[1], s1)]
        s2r = [min(s2r[0], s2), max(s2r[1], s2)]
        if not (SERVO_LIMIT[0] <= s1 <= SERVO_LIMIT[1] and SERVO_LIMIT[0] <= s2 <= SERVO_LIMIT[1]):
            outwin.append(p)
        poses_q.append((p, q))
    trav = dict(points=len(pts), unreachable=len(unreach), outside_window=len(outwin),
                s1_range=[round(v, 1) for v in s1r], s2_range=[round(v, 1) for v in s2r])
    if unreach:
        fail.append(f"{len(unreach)} pen targets out of reach, e.g. {unreach[:3]}")
    if outwin:
        fail.append(f"{len(outwin)} pen targets outside the servo window, e.g. {outwin[:3]}")
    # clearance sampling: static parts once; link groups re-built per pose (pen up: travel; pen down: draw area)
    Sp = assembly.parts(*poses_q[0][1], groups=("static",))
    static = {p["name"]: p["shape"].val() for p in Sp}
    sbox = {n: s.BoundingBox() for n, s in static.items()}
    g1_local = {p["name"]: p["shape"].val() for p in assembly.parts(0.0, 0.0, groups=("link1",))}
    # link-2 group in its own frame (parts(0, 0) places the elbow at (L1, 0): move it back to the origin)
    up_local = {p["name"]: p["shape"].val().translate(cq.Vector(-L1, 0, 0))
                for p in assembly.parts(0.0, 0.0, LIFT_UP_DEG, groups=("link2",))}
    dn_local = {p["name"]: p["shape"].val().translate(cq.Vector(-L1, 0, 0))
                for p in assembly.parts(0.0, 0.0, LIFT_DOWN_DEG, groups=("link2",))}
    x0, x1, y0, y1 = kin.draw_region()
    min_clear = {}

    def note(key, v, where):
        if key not in min_clear or v < min_clear[key][0]:
            min_clear[key] = (round(v, 3), [round(c, 1) for c in where])

    sub = poses_q[::3] + [pq for pq in poses_q if pq[0] in (PARK_XY,) + tuple(CAL_MARKS)]
    corners = [(x0, y0), (x1, y0), (x0, y1), (x1, y1)]
    for c in corners:
        q = kin.ik(*c)
        if q:
            sub.append((c, q))
    for (p, (q1, q2)) in sub:
        (ex, ey), _ = kin.fk(q1, q2)
        g1 = {n: s.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), q1) for n, s in g1_local.items()}
        indraw = x0 - 1e-6 <= p[0] <= x1 + 1e-6 and y0 - 1e-6 <= p[1] <= y1 + 1e-6
        for state, loc in (("up", up_local), ("down", dn_local)):
            if state == "down" and not indraw:
                continue
            g2 = {n: s.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), q1 + q2).translate(cq.Vector(ex, ey, 0))
                  for n, s in loc.items()}
            pairs = []
            for gname, g in (("link1", g1), ("link2", g2)):
                if state == "down" and gname == "link1":
                    continue
                for n, s in g.items():
                    bb = s.BoundingBox()
                    for m, o in static.items():
                        if m in STATIC_ATTACHED.get(gname, ()) and n in ("horn_sh", "screw_splsh"):
                            continue
                        if bb_overlap(bb, sbox[m], 8.0):
                            pairs.append((f"{gname}:{n}", m, s, o))
            if state == "up":
                for n, s in g2.items():
                    for m, o in g1.items():
                        if {n, m} & {"horn_el", "screw_splel"} and m == "servo_el":
                            continue
                        if bb_overlap(s.BoundingBox(), o.BoundingBox(), 8.0):
                            pairs.append((f"link2:{n}", f"link1:{m}", s, o))
            for a, b, s, o in pairs:
                v = dist(s, o)
                if state == "down" and a == "link2:pen" and b == "card":
                    note("pen tip to card (pen down, must touch)", v, p)
                    if v > 0.05:
                        fail.append(f"pen does not reach the card at {p}: {v:.3f}")
                    continue
                if state == "down" and a == "link2:pen" and b == "base":
                    note("pen tip to pocket floor (pen down: the card lies between)", v, p)
                    if v < CARD_T - 0.01:
                        fail.append(f"pen tip below the card at {p}: {v:.3f}")
                    continue
                note(f"{a} / {b}", v, p)
                if v < MOVE_CLR - 1e-6:
                    fail.append(f"travel [{state}] {a} / {b} {v:.3f} < {MOVE_CLR} at {[round(c, 1) for c in p]}")
    trav["clearance_poses"] = len(sub)
    trav["min_clearances"] = dict(sorted(min_clear.items(), key=lambda kv: kv[1][0])[:14])
    res["travel"] = trav
    print("travel:", {k: v for k, v in trav.items() if k != "min_clearances"}, flush=True)
    print("  closest:", list(trav["min_clearances"].items())[:6], flush=True)

    # ------------------------------------------------------------ 5. pen lift
    lift = dict(samples=[])
    loc = {p["name"]: p["shape"].val() for p in assembly.parts(0.0, 0.0, LIFT_DOWN_DEG, groups=("link2",))}
    link2 = loc["link2"]
    th = LIFT_DOWN_DEG
    while th <= LIFT_UP_DEG + 1e-6:
        P2 = {p["name"]: p["shape"].val() for p in assembly.parts(0.0, 0.0, th, groups=("link2",))}
        dz = assembly.carrier_lift(th)
        hv = inter_vol(P2["horn_lift"], P2["carrier"])
        hl = dist(P2["horn_lift"], link2)
        cl = inter_vol(P2["carrier"], link2)
        cd = dist(P2["carrier"], link2)
        ps = dist(P2["carrier"], P2["servo_lift"])
        tipu = LIFT_HUB_U + (HORN_L - HORN_TIP_W / 2) * math.cos(math.radians(th))
        row = dict(theta=round(th, 1), lift=round(dz, 3), horn_carrier_overlap=round(hv, 4),
                   horn_link2=round(hl, 3), carrier_link2_gap=round(cd, 3), carrier_servo=round(ps, 3),
                   tip_centre_u_rel=round(tipu - L2, 2))
        lift["samples"].append(row)
        if hv > CONTACT_EPS:
            fail.append(f"lift: horn digs into the carrier at {th} deg ({hv:.4f} mm3)")
        if hl < MOVE_CLR - 1e-6:
            fail.append(f"lift: horn {hl:.3f} from link 2 at {th} deg")
        if cl > VOL_EPS or cd <= 1e-6:
            fail.append(f"lift: carrier touches the head at {th} deg")
        if ps < MOVE_CLR - 1e-6:
            fail.append(f"lift: carrier {ps:.3f} from the lift servo at {th} deg")
        th += 2.0
    down, up = assembly.carrier_lift(LIFT_DOWN_DEG), assembly.carrier_lift(LIFT_UP_DEG)
    tip_up = LIFT_HUB_U + (HORN_L - HORN_TIP_W / 2) * math.cos(math.radians(LIFT_UP_DEG)) - L2
    lift.update(lift_down=round(down, 3), lift_up=round(up, 3), tip_centre_at_up_rel_u=round(tip_up, 2),
                tab_u=[TAB[0], TAB[1]], pen_gap_down=PEN_GAP)
    if down > 1e-6:
        fail.append(f"lift: pen not down at LIFT_DOWN ({down:.2f})")
    if up < PEN_LIFT - 1e-6:
        fail.append(f"lift: {up:.2f} mm < {PEN_LIFT} at LIFT_UP")
    if not (TAB[0] + 1.0 <= tip_up <= TAB[1]):
        fail.append("lift: horn tip not under the tab at LIFT_UP")
    # the lift starts at:
    first = next((r["theta"] for r in lift["samples"] if r["lift"] > 0), None)
    lift["lift_starts_deg"] = first
    res["lift"] = lift
    print("lift:", {k: v for k, v in lift.items() if k != "samples"}, flush=True)

    # ------------------------------------------------------------ 6. layout
    lay = {}
    lay["pocket_takes_4x6_and_A6"] = POCKET_W >= max(CARD_W, 105.0) + 0.5 and POCKET_L >= max(CARD_L, 148.0) + 0.5
    cy0 = POCKET_Y0 + (POCKET_L - CARD_L) / 2
    lay["draw_area_inside_card"] = (-CARD_W / 2 + 2 <= x0 and x1 <= CARD_W / 2 - 2 and cy0 + 2 <= y0 and y1 <= cy0 + CARD_L - 2)
    lay["cal_marks_in_pocket"] = all(-POCKET_W / 2 + 5 <= x <= POCKET_W / 2 - 5 and POCKET_Y0 + 5 <= y <= POCKET_Y0 + POCKET_L - 5
                                     for x, y in CAL_MARKS)
    lay["park_on_plate"] = PLATE_X0 + 5 <= PARK_XY[0] and not (-POCKET_W / 2 <= PARK_XY[0] <= POCKET_W / 2)
    # USB slot in front of both receptacles
    uz = ESP_RIB[1] + ESP_PCB_T + 1.6
    rec_y = [(ESP_YC + yc - 4.5, ESP_YC + yc + 4.5) for yc in (-6.0, 6.0)]
    rec_z = (ESP_RIB[1] + ESP_PCB_T, ESP_RIB[1] + ESP_PCB_T + 3.2)
    lay["usb_slot_covers_receptacles"] = (all(ESP_YC - USB_SLOT[0] / 2 <= a and b <= ESP_YC + USB_SLOT[0] / 2 for a, b in rec_y)
                                         and uz - USB_SLOT[1] / 2 <= rec_z[0] and rec_z[1] <= uz + USB_SLOT[1] / 2)
    lay["usb_gap_to_wall_mm"] = round((TOWER_X1 - WALL) - (ESP_X0 + ESP_L + 1.0), 2)
    # Dupont keep-outs above both header rows
    ko = []
    for sy in (1, -1):
        yc = ESP_YC + sy * (ESP_W / 2 - ESP_PIN_IN)
        x0k = ESP_X0 + ESP_L - 8.0 - 21 * 2.54 - 1.27
        zk = ESP_RIB[1] + ESP_PCB_T + 8.5
        k = box(x0k, ESP_X0 + ESP_L - 8.0 + 1.27, yc - 1.5, yc + 1.5, zk, DUPONT_TOP).val()
        hits = {n: round(inter_vol(k, s), 3) for n, s in static.items() if n != "esp32" and bb_overlap(k.BoundingBox(), sbox[n])}
        hits = {n: v for n, v in hits.items() if v > VOL_EPS}
        ko.append(dict(row="+y" if sy > 0 else "-y", hits=hits, top_gap=round(TOWER_TOP - TOP_T - DUPONT_TOP, 2)))
        if hits:
            fail.append(f"Dupont keep-out {sy} hit by {hits}")
    lay["dupont_keepouts"] = ko
    # wire keep-outs in front of the lever connectors' wire entries (+y face), connector height
    lk = []
    for nm, (lx, ly) in (("levernut_gnd", LEVER_GND), ("levernut_5v", LEVER_5V)):
        k = box(lx, lx + LEVER_W, ly + LEVER_D, ly + LEVER_D + LEVER_WIRE, 0.01, LEVER_H).val()
        hits = {n: round(inter_vol(k, s), 3) for n, s in static.items() if n != nm and bb_overlap(k.BoundingBox(), sbox[n])}
        hits = {n: v for n, v in hits.items() if v > VOL_EPS}
        inside = (TOWER_X0 + WALL <= lx and lx + LEVER_W <= TOWER_X1 - WALL and TOWER_Y0 + WALL <= ly
                  and ly + LEVER_D + LEVER_WIRE <= TOWER_Y1 - WALL)
        lk.append(dict(lever=nm, hits=hits, inside_tower=inside, size=[LEVER_W, LEVER_D, LEVER_H],
                       gap_to_servo_bottom=round(SH_CASE_Z0 - LEVER_H, 2)))
        if hits or not inside:
            fail.append(f"lever wire keep-out {nm} hit by {hits} / inside {inside}")
    lay["lever_keepouts"] = lk
    # groove reaches the tail notch and the wire hole
    gp = GROOVE_PATH
    tx = (KEYPAD_POCKET[0] + KEYPAD_POCKET[1]) / 2
    lay["groove_to_notch"] = abs(gp[0][0] - tx) < 1e-6 and gp[0][1] >= PLATE_Y1 - TAIL_NOTCH_D
    lay["groove_to_wire_hole"] = abs(gp[-1][0] - WIRE_HOLE[0]) < 1e-6 and abs(gp[-1][1] - WIRE_HOLE[1]) < 1e-6
    lay["wire_hole_inside_tower"] = (TOWER_X0 + WALL < WIRE_HOLE[0] - WIRE_HOLE[2] / 2 and
                                     WIRE_HOLE[1] + WIRE_HOLE[3] / 2 < TOWER_Y1 - WALL)
    for k in ("pocket_takes_4x6_and_A6", "draw_area_inside_card", "cal_marks_in_pocket", "park_on_plate",
              "usb_slot_covers_receptacles", "groove_to_notch", "groove_to_wire_hole", "wire_hole_inside_tower"):
        if not lay[k]:
            fail.append(f"layout {k}")
    # mass, centre of mass in the worst pose (arm reaching the far corner on the keypad side), shoulder load
    masses = {f: st[f]["est_g"] for f in st}
    bought_m = dict(servos=3 * SERVO_MASS, pen=MASS["pen"], keypad=MASS["keypad"], esp32=MASS["esp32"])
    total = sum(masses.values()) + sum(bought_m.values())
    worst_xy = (x0, y1)
    qw = kin.ik(*worst_xy)
    if qw is None:
        fail.append("layout: worst-pose corner unreachable (mass model uses the stretched arm)")
        qw = (math.degrees(math.atan2(worst_xy[1], worst_xy[0])), 0.0)
    q1, q2 = qw
    (ex, ey), (tx_, ty_) = kin.fk(q1, q2)
    m_arm1 = masses["link-1"] + SERVO_MASS
    m_tip = masses["link-2"] + masses["pen-carrier"] + SERVO_MASS + MASS["pen"]
    com_x = ((masses["base-plate"]) * (PLATE_X0 + PLATE_X1) / 2 + masses["tower"] * (TOWER_X0 + TOWER_X1) / 2 +
             SERVO_MASS * 0 + MASS["esp32"] * (ESP_X0 + ESP_L / 2) + MASS["keypad"] * tx +
             m_arm1 * ex / 2 + m_tip * (ex + tx_) / 2) / total
    com_y = ((masses["base-plate"]) * (PLATE_Y0 + PLATE_Y1) / 2 + masses["tower"] * (TOWER_Y0 + TOWER_Y1) / 2 +
             MASS["esp32"] * ESP_YC + MASS["keypad"] * (KEYPAD_POCKET[2] + KEYPAD_POCKET[3]) / 2 +
             m_arm1 * ey / 2 + m_tip * (ey + ty_) / 2) / total
    margin = min(com_x - PLATE_X0, PLATE_X1 - com_x, com_y - PLATE_Y0, PLATE_Y1 - com_y)
    lay["mass_g"] = round(total, 0)
    lay["com_worst_pose"] = [round(com_x, 1), round(com_y, 1)]
    lay["com_margin_mm"] = round(margin, 1)
    if margin < 30:
        fail.append("centre of mass too close to the plate edge")
    # bending moment on the shoulder servo's output (gravity on the cantilevered arm, both links stretched out)
    reach = L1 + L2
    m_link1 = (masses["link-1"] * L1 / 2 + SERVO_MASS * L1) / 1000 * 9.81
    m_link2 = ((masses["link-2"] + masses["pen-carrier"]) * (L1 + L2 / 2) + (SERVO_MASS + MASS["pen"]) * reach) / 1000 * 9.81
    lay["shoulder_bending_Nmm_max"] = round(m_link1 + m_link2, 1)
    lay["elbow_bending_Nmm_max"] = round(((masses["link-2"] + masses["pen-carrier"]) * L2 / 2 +
                                          (SERVO_MASS + MASS["pen"]) * L2) / 1000 * 9.81, 1)
    lay["droop_allowance_mm"] = PEN_GAP
    res["layout"] = lay
    print("layout:", {k: v for k, v in lay.items() if k != "dupont_keepouts"}, flush=True)

    res["fail"] = fail
    res["ok"] = not fail
    name = "results.json" if not MUT else f"results-mutation-{MUT}.json"
    with open(os.path.join(HERE, name), "w") as f:
        json.dump(res, f, indent=1, default=str)
    print("RESULT", "PASS" if not fail else "FAIL", fail[:8], flush=True)
    sys.exit(0 if not fail else 1)


if __name__ == "__main__":
    main()
