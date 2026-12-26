"""Renders (no paid tools): own z-buffer rasteriser on the CadQuery tessellation, flat + Lambert shading.

Run from cad/:  ../../../.tools/cq-venv/bin/python render.py [job ...]
Writes ../renders/cover.png, exploded.png, detail-*.png (no text overlay). Cover pose: pen down in the centre cell
of a card on which the robot has drawn the grid, an X and an O (drawn strokes shown as thin dark bars).
"""
import math
import os
import sys
import numpy as np
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from params import *  # noqa
import assembly  # noqa
import kin  # noqa
from geom import box  # noqa

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "renders")
W, H, SS = 1600, 1200, 2


def tess(shape, tol=0.08):
    vs, ts = shape.tessellate(tol, 0.25)
    V = np.array([(v.x, v.y, v.z) for v in vs], dtype=np.float64)
    T = np.array(ts, dtype=np.int64)
    return V, T


def look_at(eye, target, up=(0, 0, 1)):
    eye, target, up = map(lambda a: np.array(a, float), (eye, target, up))
    f = target - eye; f /= np.linalg.norm(f)
    r = np.cross(f, up); r /= np.linalg.norm(r)
    u = np.cross(r, f)
    return eye, r, u, f


def render(meshes, eye, target, fov=30.0, fname="x.png", bg_top=(0.97, 0.97, 0.98), bg_bot=(0.82, 0.84, 0.87),
           light=(-0.4, -0.6, 1.0), up=(0, 0, 1)):
    w, h = W * SS, H * SS
    eye, r, u, f = look_at(eye, target, up)
    L = np.array(light, float); L /= np.linalg.norm(L)
    zbuf = np.full((h, w), np.inf)
    img = np.zeros((h, w, 3))
    t = np.linspace(0, 1, h)[:, None]
    img[:] = (np.array(bg_top) * (1 - t) + np.array(bg_bot) * t)[:, None, :]
    fl = 0.5 * h / math.tan(math.radians(fov) / 2)
    for V, T, col in meshes:
        rel = V - eye
        xc, yc, zc = rel @ r, rel @ u, rel @ f
        sx = w / 2 + fl * xc / zc
        sy = h / 2 - fl * yc / zc
        P = V[T]
        n = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
        nn = np.linalg.norm(n, axis=1); nn[nn == 0] = 1
        n /= nn[:, None]
        view = P.mean(axis=1) - eye
        facing = np.einsum("ij,ij->i", n, view) < 0
        n[~facing] *= -1
        shade = 0.35 + 0.65 * np.clip(n @ L, 0, 1) + 0.12 * np.clip(n @ np.array([0.5, 0.3, 0.2]), 0, 1)
        cols = np.clip(np.array(col)[None, :] * shade[:, None], 0, 1)
        for k in range(len(T)):
            i0, i1, i2 = T[k]
            xs = np.array([sx[i0], sx[i1], sx[i2]]); ys = np.array([sy[i0], sy[i1], sy[i2]])
            zs = np.array([zc[i0], zc[i1], zc[i2]])
            if (zs <= 1).any():
                continue
            x0, x1 = max(int(xs.min()), 0), min(int(xs.max()) + 1, w - 1)
            y0, y1 = max(int(ys.min()), 0), min(int(ys.max()) + 1, h - 1)
            if x0 > x1 or y0 > y1:
                continue
            den = (ys[1] - ys[2]) * (xs[0] - xs[2]) + (xs[2] - xs[1]) * (ys[0] - ys[2])
            if abs(den) < 1e-9:
                continue
            gx, gy = np.meshgrid(np.arange(x0, x1 + 1) + 0.5, np.arange(y0, y1 + 1) + 0.5)
            a = ((ys[1] - ys[2]) * (gx - xs[2]) + (xs[2] - xs[1]) * (gy - ys[2])) / den
            b = ((ys[2] - ys[0]) * (gx - xs[2]) + (xs[0] - xs[2]) * (gy - ys[2])) / den
            c = 1 - a - b
            m = (a >= -1e-6) & (b >= -1e-6) & (c >= -1e-6)
            if not m.any():
                continue
            zinv = a / zs[0] + b / zs[1] + c / zs[2]
            z = 1.0 / np.where(zinv > 0, zinv, 1e-9)
            sub = zbuf[y0:y1 + 1, x0:x1 + 1]
            upd = m & (z < sub)
            sub[upd] = z[upd]
            img[y0:y1 + 1, x0:x1 + 1][upd] = cols[k]
    zf = np.where(np.isinf(zbuf), 1e6, zbuf)
    edge = np.zeros_like(zf, bool)
    rel = 0.015
    edge[1:, :] |= np.abs(zf[1:, :] - zf[:-1, :]) > rel * np.minimum(zf[1:, :], zf[:-1, :])
    edge[:, 1:] |= np.abs(zf[:, 1:] - zf[:, :-1]) > rel * np.minimum(zf[:, 1:], zf[:, :-1])
    img[edge] *= 0.35
    im = Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8)).resize((W, H), Image.LANCZOS)
    os.makedirs(OUT, exist_ok=True)
    p = os.path.join(OUT, fname)
    im.save(p, optimize=True)
    print("wrote", p, flush=True)



def strokes():
    """Thin dark bars for a drawn grid, an X in cell 4 and an O in cell 0 (render only)."""
    z0 = -POCKET_D + CARD_T
    w = 0.7
    s = None
    segs = list(kin.grid_lines()) + kin.x_strokes(4)
    pts = kin.o_points(0, 24)
    segs += list(zip(pts[:-1], pts[1:]))
    for (x0, y0), (x1, y1) in segs:
        L = math.hypot(x1 - x0, y1 - y0)
        a = math.degrees(math.atan2(y1 - y0, x1 - x0))
        b = box(0, L, -w / 2, w / 2, z0, z0 + 0.05).rotate((0, 0, 0), (0, 0, 1), a).translate((x0, y0, 0))
        s = b if s is None else s.union(b)
    return s


def offset(name, q1, q2):
    o = np.zeros(3)
    if name in ("tower",) or name.startswith(("screw_shear", "servo_sh", "insert_T")):
        o += (0, 0, 60)
    if name.startswith(("servo_sh", "screw_shear")):
        o += (0, 0, 40)
    if name.startswith(("link1", "horn_sh", "servo_el", "screw_hsh", "screw_splsh", "screw_elear")):
        o += (0, 0, 150)
    if name.startswith(("servo_el", "screw_elear")):
        o += (0, 0, -40)
    if name.startswith(("link2", "horn_el", "screw_hel", "screw_splel", "servo_lift", "horn_lift", "screw_lift",
                        "screw_spllift", "carrier", "insert_clamp", "screw_clamp", "pen")):
        o += (0, 0, 190)
    if name.startswith(("servo_lift", "horn_lift", "screw_lift", "screw_spllift")):
        a = math.radians(q1 + q2 + 90)
        o += (40 * math.cos(a), 40 * math.sin(a), 30)
    if name.startswith(("carrier", "insert_clamp", "screw_clamp")):
        o += (0, 0, 60)
    if name == "pen":
        o += (0, 0, 40)
    if name in ("keypad", "card"):
        o += (0, 0, 15)
    return o


def main():
    only = sys.argv[1:]
    xy = kin.cell_centre(4)
    q1, q2 = kin.ik(*xy)
    P = assembly.parts(q1, q2)
    mesh = {p["name"]: (tess(p["shape"].val()), p["colour"]) for p in P}
    mesh["strokes"] = (tess(strokes().val()), (0.08, 0.10, 0.25))
    print("tessellated", len(mesh), flush=True)

    def sel(names=None, skip=(), explode=False, extra=None):
        out = []
        for n, ((V, T), col) in mesh.items():
            if names is not None and not n.startswith(tuple(names)):
                continue
            if n.startswith(tuple(skip)):
                continue
            out.append((V + (offset(n, q1, q2) if explode else 0), T, col))
        return out

    a2 = math.radians(q1 + q2)            # link-2 direction; +v is 90 deg further (the lift horn side)
    pen_eye = (xy[0] + 170 * math.cos(a2 + math.pi / 2) + 40 * math.cos(a2),
               xy[1] + 170 * math.sin(a2 + math.pi / 2) + 40 * math.sin(a2), 150)
    jobs = {
        "cover": lambda: render(sel(), eye=(380, 420, 330), target=(25, 55, 40), fov=33, fname="cover.png"),
        "exploded": lambda: render(sel(skip=("strokes",), explode=True), eye=(560, 640, 470), target=(25, 40, 170),
                                   fov=40, fname="exploded.png"),
        "pen": lambda: render(sel(skip=("strokes",)), eye=pen_eye, target=(xy[0] - 12 * math.cos(a2), xy[1] - 12 * math.sin(a2), 92),
                              fov=34, fname="detail-pen-lift.png", light=(0.5, 0.6, 0.8)),
        "tower": lambda: render(sel(skip=("tower", "strokes", "link", "horn", "servo_el", "servo_lift", "carrier", "pen",
                                          "screw_hsh", "screw_spl", "screw_el", "screw_hel", "screw_lift", "screw_clamp",
                                          "insert_clamp")),
                                eye=(160, -260, 220), target=(25, -15, 10), fov=34, fname="detail-tower-inside.png"),
        "top": lambda: render(sel(), eye=(30, 60, 620), target=(30, 62, 0), fov=34, fname="detail-top.png",
                              up=(0, -1, 0)),
    }
    for k, fn in jobs.items():
        if not only or k in only:
            fn()


if __name__ == "__main__":
    main()
