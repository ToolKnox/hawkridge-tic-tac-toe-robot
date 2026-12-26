"""Small CadQuery helpers shared by the parts (assembly frame, mm)."""
import math
import cadquery as cq


def box(x0, x1, y0, y1, z0, z1):
    x0, x1 = sorted((x0, x1))
    y0, y1 = sorted((y0, y1))
    z0, z1 = sorted((z0, z1))
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def zcyl(x, y, z0, z1, d):
    z0, z1 = sorted((z0, z1))
    return cq.Workplane("XY").circle(d / 2).extrude(z1 - z0).translate((x, y, z0))


def xcyl(y, z, x0, x1, d):
    x0, x1 = sorted((x0, x1))
    return cq.Workplane("YZ").circle(d / 2).extrude(x1 - x0).translate((x0, y, z))


def xcone(y, z, x0, x1, d0, d1):
    """Cone along x from diameter d0 at x0 to d1 at x1."""
    h = x1 - x0
    if h < 0:
        x0, x1, d0, d1, h = x1, x0, d1, d0, -h
    s = cq.Solid.makeCone(d0 / 2, d1 / 2, h, cq.Vector(x0, y, z), cq.Vector(1, 0, 0))
    return cq.Workplane("XY").add(s)


def x_teardrop(y, z, x0, x1, d):
    """Hole along x with a 45 degree roof towards +z (prints in a vertical wall without supports)."""
    x0, x1 = sorted((x0, x1))
    r = d / 2
    k = r / math.sqrt(2)
    c = cq.Workplane("YZ").circle(r).extrude(x1 - x0)
    t = cq.Workplane("YZ").polyline([(k, k), (0, r * math.sqrt(2)), (-k, k), (0, 0)]).close().extrude(x1 - x0)
    return c.union(t).translate((x0, y, z))


def x_stadium(y, z0, z1, x0, x1, d):
    """Slot along x: a circle of diameter d swept from z0 to z1 (vertical travel)."""
    x0, x1 = sorted((x0, x1))
    z0, z1 = sorted((z0, z1))
    s = xcyl(y, z0, x0, x1, d).union(xcyl(y, z1, x0, x1, d))
    if z1 - z0 > 1e-6:
        s = s.union(box(x0, x1, y - d / 2, y + d / 2, z0, z1))
    return s


def x_stadium_teardrop(y, z0, z1, x0, x1, d):
    """Vertical slot whose top end has a 45 degree roof."""
    return x_stadium(y, z0, z1, x0, x1, d).union(x_teardrop(y, max(z0, z1), x0, x1, d))


def x_csk_slot(y, z0, z1, x_face, depth_dir, d_head, d_hole, length):
    """Countersunk slot for a flat-head screw entering from the face at x_face, travel z0..z1.
    depth_dir = -1: the screw goes towards -x. Returns the head cone part + the shank slot (length deep)."""
    h = (d_head - d_hole) / 2.0           # 90 degree countersink depth
    xa, xb = x_face, x_face + depth_dir * h
    cones = xcone(y, z0, xb, xa, d_hole, d_head).union(xcone(y, z1, xb, xa, d_hole, d_head))
    pts = [(xa, y - d_head / 2), (xa, y + d_head / 2), (xb, y + d_hole / 2), (xb, y - d_hole / 2)]
    prism = cq.Workplane("XY").polyline(pts).close().extrude(z1 - z0).translate((0, 0, z0))
    shank = x_stadium(y, z0, z1, x_face, x_face + depth_dir * length, d_hole)
    return cones.union(prism).union(shank)


def hex_x(y, z, x0, x1, af, flat_to=None):
    """Hex prism along x. Default: two vertices on +-z. flat_to=(ty, tz): one flat faces that point (in yz)."""
    x0, x1 = sorted((x0, x1))
    h = cq.Workplane("YZ").polygon(6, af / 0.8660254).extrude(x1 - x0)   # vertex on local +x (= global y)
    if flat_to is None:
        h = h.rotate((0, 0, 0), (1, 0, 0), 90)
    else:
        ang = math.degrees(math.atan2(flat_to[1] - z, flat_to[0] - y))   # direction to the target in yz
        h = h.rotate((0, 0, 0), (1, 0, 0), ang + 30.0)                     # a flat normal is 30 deg from a vertex
    return h.translate((x0, y, z))


def chamfer_rect_x(x0, x1, y0, y1, z0, z1, c):
    """Plate along x (thickness x0..x1) with a yz outline: rectangle with 45 degree corner chamfers."""
    pts = [(y0 + c, z0), (y1 - c, z0), (y1, z0 + c), (y1, z1 - c), (y1 - c, z1), (y0 + c, z1), (y0, z1 - c), (y0, z0 + c)]
    return cq.Workplane("YZ").polyline(pts).close().extrude(x1 - x0).translate((x0, 0, 0))


def plate_outline(x0, x1, y0, y1, chamfer, z0, z1):
    c = chamfer
    pts = [(x0 + c, y0), (x1 - c, y0), (x1, y0 + c), (x1, y1 - c), (x1 - c, y1), (x0 + c, y1), (x0, y1 - c), (x0, y0 + c)]
    return cq.Workplane("XY").polyline(pts).close().extrude(z1 - z0).translate((0, 0, z0))


def turn_left(shape):
    """Right-side shape -> the same part on the left side (180 deg about z)."""
    return shape.rotate((0, 0, 0), (0, 0, 1), 180)


def pt_left(p):
    return (-p[0], -p[1], p[2])


def ycyl(x, z, y0, y1, d):
    y0, y1 = sorted((y0, y1))
    return zcyl(0, 0, y0, y1, d).rotate((0, 0, 0), (1, 0, 0), -90).translate((x, 0, z))


def hex_y(x, z, y0, y1, af):
    y0, y1 = sorted((y0, y1))
    h = cq.Workplane("XY").polygon(6, af / 0.8660254).extrude(y1 - y0).translate((0, 0, y0))
    return h.rotate((0, 0, 0), (1, 0, 0), -90).translate((x, 0, z))


def y_teardrop(x, z, y0, y1, d, up=1):
    """Hole along y with a 45 degree roof towards +z (up=1) or -z (up=-1)."""
    y0, y1 = sorted((y0, y1))
    r = d / 2
    k = r / math.sqrt(2)
    c = zcyl(0, 0, y0, y1, d)
    t = cq.Workplane("XY").polyline([(k, up * k), (0, up * r * math.sqrt(2)), (-k, up * k), (0, 0)]).close() \
        .extrude(y1 - y0).translate((0, 0, y0))
    # in the XY sketch, sketch-y becomes -z after the rotation below, so flip
    t = t.mirror("XZ")
    return c.union(t).rotate((0, 0, 0), (1, 0, 0), -90).translate((x, 0, z))
