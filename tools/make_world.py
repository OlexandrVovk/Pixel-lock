#!/usr/bin/env python3
"""Generate the FPV playground around the launch pad: a race course, a forest, a village, roads
with a power line and a parking lot, a farm with fields and a pond, an abandoned building (bando),
an industrial yard with a hangar and containers, a lattice radio tower, bushes and rocks, CV
markers, distant hills and moving targets.

Everything is procedural, no external assets: low-poly meshes (OBJ + MTL), textures drawn with
OpenCV, SDF models. Output is deterministic (fixed seed), so regenerating changes nothing unless
this file changes. worlds/fpv_field.sdf includes the generated models.

    python tools/make_world.py

Gazebo frame: +x east, +y north, +z up. The quad starts at the origin facing north.
Rendering budget (CPU rendering): each area is one static model with one mesh per material, so
the whole world is a few dozen draw calls; collisions are simple primitives.
"""
import math
import os
import random

import cv2
import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
MODELS = os.path.join(ROOT, "models")
SEED = 7


# ==============================================================================================
# Mesh building
# ==============================================================================================
def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def length(a):
    return math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])


def unit(a):
    n = length(a) or 1.0
    return (a[0] / n, a[1] / n, a[2] / n)


def frame(c, yaw):
    """Local -> world transform: rotate by yaw about z, then translate to c."""
    cy, sy = math.cos(yaw), math.sin(yaw)
    return lambda p: (c[0] + cy * p[0] - sy * p[1], c[1] + sy * p[0] + cy * p[1], c[2] + p[2])


class Mesh:
    """Triangle mesh grouped by material. Polygons are convex, counter-clockwise as seen from
    outside; normals are flat (faceted low-poly look)."""

    def __init__(self):
        self.v, self.vt, self.vn, self.faces = [], [], [], {}
        self.tris = 0

    def poly(self, mat, pts, uvs=None):
        self.vn.append(unit(cross(sub(pts[1], pts[0]), sub(pts[2], pts[0]))))
        ni, idx = len(self.vn), []
        for i, p in enumerate(pts):
            self.v.append(p)
            self.vt.append(uvs[i] if uvs else (0.0, 0.0))
            idx.append((len(self.v), len(self.vt), ni))
        faces = self.faces.setdefault(mat, [])
        for i in range(1, len(idx) - 1):
            faces.append((idx[0], idx[i], idx[i + 1]))
            self.tris += 1

    def poly2(self, mat, pts, uvs=None):
        """Double-sided polygon (flags, thin panels)."""
        self.poly(mat, pts, uvs)
        self.poly(mat, pts[::-1], uvs[::-1] if uvs else None)

    def quad(self, mat, p0, p1, p2, p3, tile=None, uv=None):
        """uv: four explicit uvs; tile: metres per texture repeat along p0->p1 and p1->p2."""
        if uv is None:
            U, V = (length(sub(p1, p0)) / tile[0], length(sub(p2, p1)) / tile[1]) if tile else (1, 1)
            uv = [(0, 0), (U, 0), (U, V), (0, V)]
        self.poly(mat, [p0, p1, p2, p3], uv)

    def box(self, mat, c, size, yaw=0.0, tile=None, top=True, top_mat=None, bottom=False):
        """Box centred at c. Bottom face only on request (slabs you can fly under)."""
        hx, hy, hz = size[0] / 2, size[1] / 2, size[2] / 2
        T = frame(c, yaw)

        def P(a, b, d):
            return T((a * hx, b * hy, d * hz))

        self.quad(mat, P(1, -1, -1), P(1, 1, -1), P(1, 1, 1), P(1, -1, 1), tile)
        self.quad(mat, P(-1, 1, -1), P(-1, -1, -1), P(-1, -1, 1), P(-1, 1, 1), tile)
        self.quad(mat, P(1, 1, -1), P(-1, 1, -1), P(-1, 1, 1), P(1, 1, 1), tile)
        self.quad(mat, P(-1, -1, -1), P(1, -1, -1), P(1, -1, 1), P(-1, -1, 1), tile)
        if top:
            self.quad(top_mat or mat, P(-1, -1, 1), P(1, -1, 1), P(1, 1, 1), P(-1, 1, 1), tile)
        if bottom:
            self.quad(mat, P(-1, 1, -1), P(1, 1, -1), P(1, -1, -1), P(-1, -1, -1), tile)

    def cylinder(self, mat, p, q, r, sides=8, caps=True):
        """Cylinder from point p to point q, any direction."""
        a = unit(sub(q, p))
        u = unit(cross(a, (0, 0, 1) if abs(a[2]) < 0.9 else (1, 0, 0)))
        w = cross(a, u)

        def ring(c, k):
            t = 2 * math.pi * k / sides
            return tuple(c[i] + r * (math.cos(t) * u[i] + math.sin(t) * w[i]) for i in range(3))

        for k in range(sides):
            self.quad(mat, ring(p, k), ring(p, k + 1), ring(q, k + 1), ring(q, k),
                      uv=[(k / sides, 0), ((k + 1) / sides, 0), ((k + 1) / sides, 1), (k / sides, 1)])
        if caps:
            self.poly(mat, [ring(q, k) for k in range(sides)])
            self.poly(mat, [ring(p, k) for k in reversed(range(sides))])

    def cone(self, mat, base, r, h, sides=8):
        apex = (base[0], base[1], base[2] + h)
        pts = [(base[0] + r * math.cos(2 * math.pi * k / sides),
                base[1] + r * math.sin(2 * math.pi * k / sides), base[2]) for k in range(sides)]
        for k in range(sides):
            self.poly(mat, [pts[k], pts[(k + 1) % sides], apex])
        self.poly(mat, pts[::-1])

    def pyramid(self, mat, c, half, h, yaw=0.0):
        """Square pyramid on a base of side 2*half centred at c (z = base)."""
        T = frame(c, yaw)
        base = [T((half, -half, 0)), T((half, half, 0)), T((-half, half, 0)), T((-half, -half, 0))]
        apex = (c[0], c[1], c[2] + h)
        for k in range(4):
            self.poly(mat, [base[k], base[(k + 1) % 4], apex])

    def blob(self, mat, c, r, n=8, m=5):
        """Low-poly ellipsoid with radii r = (rx, ry, rz)."""
        def P(i, j):
            th, ph = math.pi * i / m, 2 * math.pi * j / n
            return (c[0] + r[0] * math.sin(th) * math.cos(ph),
                    c[1] + r[1] * math.sin(th) * math.sin(ph), c[2] + r[2] * math.cos(th))

        for i in range(m):
            for j in range(n):
                a, b, cc, d = P(i, j), P(i + 1, j), P(i + 1, j + 1), P(i, j + 1)
                if i == 0:
                    self.poly(mat, [a, b, cc])
                elif i == m - 1:
                    self.poly(mat, [a, b, d])
                else:
                    self.poly(mat, [a, b, cc, d])

    def gable(self, roof_mat, wall_mat, c, L, W, H, yaw, tile_roof=(2, 2), tile_wall=(3, 3)):
        """Gable roof: eaves at c (z), ridge of length L along local x, span W, rise H."""
        T = frame(c, yaw)
        self.quad(roof_mat, T((L / 2, W / 2, 0)), T((-L / 2, W / 2, 0)), T((-L / 2, 0, H)),
                  T((L / 2, 0, H)), tile_roof)
        self.quad(roof_mat, T((-L / 2, -W / 2, 0)), T((L / 2, -W / 2, 0)), T((L / 2, 0, H)),
                  T((-L / 2, 0, H)), tile_roof)
        uv = [(0, 0), (W / tile_wall[0], 0), (W / 2 / tile_wall[0], H / tile_wall[1])]
        self.poly(wall_mat, [T((L / 2, -W / 2, 0)), T((L / 2, W / 2, 0)), T((L / 2, 0, H))], uv)
        self.poly(wall_mat, [T((-L / 2, W / 2, 0)), T((-L / 2, -W / 2, 0)), T((-L / 2, 0, H))], uv)
        self.quad(roof_mat, T((-L / 2, W / 2, 0)), T((L / 2, W / 2, 0)), T((L / 2, -W / 2, 0)),
                  T((-L / 2, -W / 2, 0)))                      # underside of the overhang


# ==============================================================================================
# Output: OBJ/MTL, SDF models
# ==============================================================================================
def write_mesh(mesh, folder, name, materials):
    """materials: name -> (r, g, b) colour, or (texture file, (r, g, b) tint)."""
    os.makedirs(folder, exist_ok=True)
    with open(os.path.join(folder, name + ".mtl"), "w", newline="\n") as f:
        f.write("# generated by tools/make_world.py\n")
        for m in mesh.faces:
            spec = materials[m]
            tex, rgb = (spec if isinstance(spec[0], str) else (None, spec))
            f.write("newmtl %s\nKa %.3f %.3f %.3f\nKd %.3f %.3f %.3f\nKs 0 0 0\nd 1\nillum 1\n"
                    % (m, *rgb, *rgb))
            if tex:
                f.write("map_Kd %s\n" % tex)
            f.write("\n")
    with open(os.path.join(folder, name + ".obj"), "w", newline="\n") as f:
        f.write("# generated by tools/make_world.py, %d triangles\nmtllib %s.mtl\n"
                % (mesh.tris, name))
        f.write("".join("v %.3f %.3f %.3f\n" % v for v in mesh.v))
        f.write("".join("vt %.4f %.4f\n" % t for t in mesh.vt))
        f.write("".join("vn %.4f %.4f %.4f\n" % n for n in mesh.vn))
        for m, faces in mesh.faces.items():
            f.write("usemtl %s\n" % m)
            for tri in faces:
                f.write("f %s\n" % " ".join("%d/%d/%d" % c for c in tri))


def box_col(c, size, yaw=0.0):
    return ("box", c, yaw, size)


def cyl_col(p, q, r):
    return ("cyl", p, q, r)


def box_col_rpy(c, size, rpy):
    return ("boxr", c, rpy, size)


def collision_xml(i, col):
    if col[0] == "box":
        _, c, yaw, s = col
        pose, geom = (c[0], c[1], c[2], 0.0, 0.0, yaw), "<box><size>%.3f %.3f %.3f</size></box>" % s
    elif col[0] == "boxr":
        _, c, rpy, s = col
        pose, geom = (c[0], c[1], c[2], *rpy), "<box><size>%.3f %.3f %.3f</size></box>" % s
    else:
        _, p, q, r = col
        d = sub(q, p)
        L = length(d)
        pitch = math.acos(max(-1.0, min(1.0, d[2] / L)))
        yaw = math.atan2(d[1], d[0])
        c = ((p[0] + q[0]) / 2, (p[1] + q[1]) / 2, (p[2] + q[2]) / 2)
        pose = (c[0], c[1], c[2], 0.0, pitch, yaw)
        geom = "<cylinder><radius>%.3f</radius><length>%.3f</length></cylinder>" % (r, L)
    return ('      <collision name="c%d"><pose>%.3f %.3f %.3f %.4f %.4f %.4f</pose>'
            "<geometry>%s</geometry></collision>\n" % (i, *pose, geom))


def write_model(name, mesh, materials, desc, collisions=(), static=True, plugin="", pose=None):
    folder = os.path.join(MODELS, name)
    write_mesh(mesh, os.path.join(folder, "meshes"), name, materials)
    with open(os.path.join(folder, "model.config"), "w", newline="\n") as f:
        f.write('<?xml version="1.0"?>\n<model>\n  <name>%s</name>\n  <version>1.0</version>\n'
                '  <sdf version="1.9">model.sdf</sdf>\n  <description>%s Generated by '
                'tools/make_world.py.</description>\n</model>\n' % (name, desc))
    body = "".join(collision_xml(i, c) for i, c in enumerate(collisions))
    link_extra = "" if static else ("      <gravity>false</gravity>\n      <inertial><mass>100"
                                    "</mass></inertial>\n")
    with open(os.path.join(folder, "model.sdf"), "w", newline="\n") as f:
        f.write('<?xml version="1.0"?>\n<!-- Generated by tools/make_world.py: edit the generator,'
                ' not this file. %d triangles. -->\n<sdf version="1.9">\n  <model name="%s">\n'
                % (mesh.tris, name))
        if pose:
            f.write("    <pose>%.3f %.3f %.3f 0 0 %.4f</pose>\n" % pose)
        f.write("    <static>%s</static>\n    <link name=\"link\">\n%s" % (str(static).lower(), link_extra))
        f.write('      <visual name="visual"><cast_shadows>false</cast_shadows><geometry><mesh>'
                "<uri>model://%s/meshes/%s.obj</uri></mesh></geometry></visual>\n" % (name, name))
        f.write(body)
        f.write("    </link>\n%s  </model>\n</sdf>\n" % plugin)
    print("  %-14s %6d triangles, %3d collisions" % (name, mesh.tris, len(collisions)))


def tex_dir(name):
    d = os.path.join(MODELS, name, "materials", "textures")
    os.makedirs(d, exist_ok=True)
    return d


TEX = "../materials/textures/"      # texture path as seen from meshes/*.mtl


# ==============================================================================================
# Textures (OpenCV draws BGR; images are written top row first, i.e. v = 1 at the top)
# ==============================================================================================
def noise_img(h, w, rng, base, amp, blur=3):
    n = rng.normal(0, 1, (h, w)).astype(np.float32)
    n = cv2.GaussianBlur(n, (0, 0), blur) * blur
    img = np.clip(np.array(base, np.float32)[None, None, :] + amp * n[..., None], 0, 255)
    return img.astype(np.uint8)


def tex_numbers(path, count):
    """Gate number panels: one cell per number, black on white with an orange border."""
    cw, ch = 200, 128
    img = np.full((ch, cw * count, 3), 255, np.uint8)
    for k in range(count):
        x0 = k * cw
        cv2.rectangle(img, (x0 + 4, 4), (x0 + cw - 5, ch - 5), (0, 110, 255), 10)
        s = str(k + 1)
        (tw, th), _ = cv2.getTextSize(s, cv2.FONT_HERSHEY_DUPLEX, 3.2, 9)
        cv2.putText(img, s, (x0 + (cw - tw) // 2, (ch + th) // 2), cv2.FONT_HERSHEY_DUPLEX, 3.2,
                    (0, 0, 0), 9, cv2.LINE_AA)
    cv2.imwrite(path, img)


def tex_road(path, rng, lines=True):
    """Asphalt, 7 m across (u) by 7 m along (v); edge lines and a 3 m centre dash."""
    s = 512
    img = noise_img(s, s, rng, (68, 70, 72), 10, 1.5)
    if lines:
        px = s / 7.0
        for xc in (0.25, 6.75):
            cv2.rectangle(img, (int((xc - 0.07) * px), 0), (int((xc + 0.07) * px), s), (225, 225, 225), -1)
        cv2.rectangle(img, (int(3.43 * px), int(2 * px)), (int(3.57 * px), int(5 * px)), (225, 225, 225), -1)
    cv2.imwrite(path, img)


def tex_parking(path, rng, size_m=(36, 18)):
    """Parking lot: bays 2.5 m x 5 m along the north and south edges, aisle in the middle."""
    px = 32
    w, h = int(size_m[0] * px), int(size_m[1] * px)
    img = noise_img(h, w, rng, (78, 80, 82), 9, 1.5)
    for k in range(int(size_m[0] / 2.5) + 1):
        x = int(k * 2.5 * px)
        cv2.line(img, (x, 0), (x, 5 * px), (230, 230, 230), 3)
        cv2.line(img, (x, h - 5 * px), (x, h), (230, 230, 230), 3)
    cv2.line(img, (0, 5 * px), (w, 5 * px), (230, 230, 230), 2)
    cv2.line(img, (0, h - 5 * px), (w, h - 5 * px), (230, 230, 230), 2)
    cv2.imwrite(path, img)


def tex_facade(path, rng, wall, kind="plaster"):
    """One 3 m x 3 m bay of a wall with a window in the middle."""
    s = 256
    if kind == "brick":
        img = noise_img(s, s, rng, wall, 12, 1)
        for row in range(0, s, 12):
            cv2.line(img, (0, row), (s, row), (190, 190, 185), 2)
            off = 0 if (row // 12) % 2 else 16
            for col in range(off, s, 32):
                cv2.line(img, (col, row), (col, row + 12), (190, 190, 185), 2)
    elif kind == "planks":
        img = noise_img(s, s, rng, wall, 14, 1)
        for col in range(0, s, 21):
            cv2.line(img, (col, 0), (col, s), tuple(int(c * 0.6) for c in wall), 2)
        cv2.imwrite(path, img)
        return
    else:
        img = noise_img(s, s, rng, wall, 6, 2)
    big = kind == "block"
    x0, x1 = (40, 216) if big else (78, 178)
    y0, y1 = (60, 190) if big else (64, 180)
    cv2.rectangle(img, (x0 - 6, y0 - 6), (x1 + 6, y1 + 6), (235, 235, 235), -1)
    glass = noise_img(y1 - y0, x1 - x0, rng, (95, 75, 55), 10, 4)
    img[y0:y1, x0:x1] = glass
    cv2.line(img, ((x0 + x1) // 2, y0), ((x0 + x1) // 2, y1), (235, 235, 235), 4)
    cv2.line(img, (x0, (y0 + y1) // 2), (x1, (y0 + y1) // 2), (235, 235, 235), 4)
    cv2.imwrite(path, img)


def tex_roof(path, rng, base, metal=False):
    s = 256
    img = noise_img(s, s, rng, base, 10, 1)
    if metal:
        for col in range(0, s, 16):
            cv2.line(img, (col, 0), (col, s), tuple(int(c * 0.75) for c in base), 3)
    else:
        for row in range(0, s, 32):
            cv2.line(img, (0, row), (s, row), tuple(int(c * 0.55) for c in base), 4)
            off = 0 if (row // 32) % 2 else 21
            for col in range(off, s, 42):
                cv2.line(img, (col, row), (col, row + 32), tuple(int(c * 0.7) for c in base), 2)
    cv2.imwrite(path, img)


def tex_marker(path, dictionary, marker_id, px=600, border=0.12):
    """ArUco / AprilTag with a white quiet zone of `border` (fraction of the side) all round."""
    d = cv2.aruco.getPredefinedDictionary(dictionary)
    inner = int(px * (1 - 2 * border))
    img = np.full((px, px), 255, np.uint8)
    o = (px - inner) // 2
    img[o:o + inner, o:o + inner] = cv2.aruco.generateImageMarker(d, marker_id, inner)
    cv2.imwrite(path, img)


def tex_soil(path, rng, base=(40, 70, 105)):
    """Ploughed field, 8 m tile: furrows every 0.5 m along u."""
    s = 512
    img = noise_img(s, s, rng, base, 12, 1.5)
    for k in range(16):
        y = int(k * s / 16)
        cv2.line(img, (0, y), (s, y), tuple(int(c * 0.6) for c in base), 6)
        cv2.line(img, (0, y + 10), (s, y + 10), tuple(min(255, int(c * 1.25)) for c in base), 3)
    cv2.imwrite(path, img)


def tex_wheat(path, rng):
    """Ripe wheat seen from above and the side, 4 m tile: golden noise with faint rows."""
    s = 256
    img = noise_img(s, s, rng, (70, 175, 215), 16, 1)
    for k in range(0, s, 16):
        cv2.line(img, (0, k), (s, k), (45, 135, 175), 2)
    cv2.imwrite(path, img)


def tex_dirt(path, rng):
    """Dirt track, 4 m across (u) by 4 m along (v), with two wheel ruts."""
    s = 256
    img = noise_img(s, s, rng, (95, 130, 150), 14, 2)
    for xc in (0.28, 0.72):
        x = int(xc * s)
        cv2.rectangle(img, (x - 10, 0), (x + 10, s), (70, 100, 120), -1)
    img = cv2.GaussianBlur(img, (0, 0), 2)
    cv2.imwrite(path, img)


def tex_concrete(path, rng, graffiti=False):
    """Weathered concrete, 3 m tile; optionally sprayed with graffiti."""
    s = 256
    img = noise_img(s, s, rng, (150, 152, 150), 10, 2)
    stains = noise_img(s, s, rng, (0, 0, 0), 1, 18)[..., 0].astype(np.float32)
    img = np.clip(img.astype(np.float32) * (0.85 + 0.15 * np.tanh(stains / 30.0))[..., None],
                  0, 255).astype(np.uint8)
    if graffiti:
        colors = [(40, 40, 220), (220, 120, 30), (40, 200, 240), (180, 60, 200), (60, 180, 60)]
        for _ in range(7):
            col = colors[int(rng.integers(len(colors)))]
            pts = np.cumsum(rng.normal(0, 18, (9, 2)), axis=0) + rng.uniform(40, 216, 2)
            cv2.polylines(img, [pts.astype(np.int32)], False, col, int(rng.integers(4, 10)), cv2.LINE_AA)
        for _ in range(3):
            col = colors[int(rng.integers(len(colors)))]
            cv2.putText(img, "".join(chr(int(c)) for c in rng.integers(65, 91, 3)),
                        (int(rng.uniform(10, 120)), int(rng.uniform(60, 240))),
                        cv2.FONT_HERSHEY_DUPLEX, 1.8, col, 5, cv2.LINE_AA)
    cv2.imwrite(path, img)


def tex_container(path, rng, base):
    """Corrugated steel container side, 2.5 m tile: vertical ribs."""
    s = 128
    img = noise_img(s, s, rng, base, 7, 1)
    for col in range(0, s, 8):
        cv2.line(img, (col, 0), (col, s), tuple(int(c * 0.7) for c in base), 2)
        cv2.line(img, (col + 4, 0), (col + 4, s), tuple(min(255, int(c * 1.15)) for c in base), 1)
    cv2.imwrite(path, img)


def tex_cobble(path, rng):
    """Paving stones, 2 m tile."""
    s = 256
    img = noise_img(s, s, rng, (140, 145, 150), 8, 1)
    for row in range(8):
        y0 = row * 32
        off = 0 if row % 2 else 16
        for col in range(-1, 9):
            x0 = col * 32 + off
            shade = int(rng.integers(-18, 18))
            cv2.rectangle(img, (x0 + 2, y0 + 2), (x0 + 29, y0 + 29),
                          tuple(int(np.clip(c + shade, 0, 255)) for c in (140, 145, 150)), -1)
    cv2.imwrite(path, img)


# ==============================================================================================
# Layout helpers
# ==============================================================================================
COURSE_AREA = (-25, 80, 10, 145)          # x0, x1, y0, y1
VILLAGE_AREA = (70, 180, -195, -30)
PARKING = (22, 58, -54, -36)
ROAD_Y, ROAD_W = -25.0, 7.0
STREET_X, STREET_W, STREET_Y1 = 110.0, 6.0, -170.0
FIGURE8 = (110.0, 60.0, 26.0)             # centre x, y, lobe radius
PLAZA = (150.0, -42.0)
FARM_AREA = (-204, -56, -199, -56)        # fields, tracks and the farmyard
FARMYARD = (-95, -58, -104, -66)
POND = (-55.0, -150.0, 16.0, 10.0)        # centre x, y, radius x, y
BANDO = (0.0, -110.0)                     # centre of the 20 m x 12 m frame
INDUSTRY = (110, 202, 136, 204)           # concrete apron with hangar, tanks, container yard
TOWER = (20.0, 185.0)                     # lattice tower; guy anchors 22 m out
RING = (60.0, 0.0, 4.7, 3.35, 0.27, 0.0)  # fly-through ring: centre x, y, z, inner radius, tube
                                          # radius, yaw of its axis (0: axis along x, fly east/west)


def is_clear(x, y, margin=0.0):
    """Free space for scattered trees."""
    def inside(area, m):
        return area[0] - m <= x <= area[1] + m and area[2] - m <= y <= area[3] + m
    if math.hypot(x, y) < 22 + margin or math.hypot(x, y) > 420:
        return False
    if inside(COURSE_AREA, margin + 5) or inside(VILLAGE_AREA, margin + 5) or inside(PARKING, margin + 6):
        return False
    if abs(y - ROAD_Y) < ROAD_W / 2 + 9 + margin:
        return False
    if math.hypot(x - FIGURE8[0], y - FIGURE8[1]) < 2.3 * FIGURE8[2] + 8 + margin:
        return False
    if math.hypot(x - PLAZA[0], y - PLAZA[1]) < 10 + margin:
        return False
    if inside(FARM_AREA, margin + 4) or inside(INDUSTRY, margin + 5):
        return False
    if ((x - POND[0]) / (POND[2] + 6 + margin)) ** 2 + ((y - POND[1]) / (POND[3] + 6 + margin)) ** 2 < 1:
        return False
    if abs(x - BANDO[0]) < 18 + margin and abs(y - BANDO[1]) < 15 + margin:
        return False
    if math.hypot(x - TOWER[0], y - TOWER[1]) < 26 + margin:
        return False
    if math.hypot(x - RING[0], y - RING[1]) < 25 + margin:
        return False
    for tx in (-150.0, -77.0):                                     # farm tracks from the road
        if abs(x - tx) < 7 + margin and -66 < y < -22:
            return False
    return True


# ==============================================================================================
# Race course
# ==============================================================================================
# (x, y, flight heading deg ENU: 0 east, 90 north), kind
GATES = [
    (0, 32, 90, "gate"),
    (0, 56, 90, "gate"),
    (10, 118, 40, "high"),
    (36, 130, 0, "gate"),
    (60, 106, -90, "gate"),
    (60, 80, -90, "ladder"),
    (46, 52, -130, "hurdle"),
    (22, 33, 180, "gate"),
]
FLAGS = [(-3, 72), (3, 81), (-3, 90), (3, 99)]
GATE_W, GATE_H, BAR = 1.6, 1.6, 0.15


def gen_course():
    tex_numbers(os.path.join(tex_dir("fpv_course"), "numbers.png"), len(GATES))
    m, cols = Mesh(), []
    colors = {"gate": "orange", "high": "blue", "ladder": "purple", "hurdle": "yellow"}

    def bar(T, yaw, mat, c, size):
        wc = T(c)
        m.box(mat, wc, size, yaw)
        cols.append(box_col(wc, size, yaw))

    def frame_at(T, yaw, mat, zb, w=GATE_W, h=GATE_H, top=True):
        side = w / 2 + BAR / 2
        bar(T, yaw, mat, (0, 0, zb - BAR / 2), (BAR, w + 2 * BAR, BAR))
        if top:
            bar(T, yaw, mat, (0, 0, zb + h + BAR / 2), (BAR, w + 2 * BAR, BAR))
            for s in (-1, 1):
                bar(T, yaw, mat, (0, s * side, zb + h / 2), (BAR, BAR, h))
        for s in (-1, 1):                                    # legs and feet
            if zb - BAR > 0.05:
                bar(T, yaw, "post", (0, s * side, (zb - BAR) / 2), (0.1, 0.1, zb - BAR))
            m.box("post", T((0, s * side, 0.03)), (0.9, 0.14, 0.06), yaw)

    def panel(T, k, z0):
        """Number panel above the gate, readable from both sides."""
        w, h, u0, u1 = 0.72, 0.46, k / len(GATES), (k + 1) / len(GATES)
        uv = [(u0, 0), (u1, 0), (u1, 1), (u0, 1)]
        m.poly("numbers", [T((-0.02, w / 2, z0)), T((-0.02, -w / 2, z0)), T((-0.02, -w / 2, z0 + h)),
                           T((-0.02, w / 2, z0 + h))], uv)
        m.poly("numbers", [T((0.02, -w / 2, z0)), T((0.02, w / 2, z0)), T((0.02, w / 2, z0 + h)),
                           T((0.02, -w / 2, z0 + h))], uv)
        cols.append(box_col(T((0, 0, z0 + h / 2)), (0.04, w, h)))

    for k, (x, y, hdg, kind) in enumerate(GATES):
        yaw = math.radians(hdg)
        T = frame((x, y, 0.0), yaw)
        mat = colors[kind]
        if kind == "gate":
            frame_at(T, yaw, mat, 1.0)
            top = 1.0 + GATE_H + BAR
        elif kind == "high":
            frame_at(T, yaw, mat, 5.0)
            top = 5.0 + GATE_H + BAR
        elif kind == "ladder":
            frame_at(T, yaw, mat, 1.0)
            frame_at(T, yaw, mat, 1.0 + GATE_H + BAR)
            top = 1.0 + 2 * (GATE_H + BAR)
        else:                                                # hurdle: one wide bar at 1.5 m
            frame_at(T, yaw, mat, 1.5 + BAR / 2, w=3.2, top=False)
            top = 1.5 + BAR / 2
        panel(T, k, top + 0.05)

    for i, (x, y) in enumerate(FLAGS):
        mat = "flag_red" if i % 2 == 0 else "flag_white"
        m.cylinder("post", (x, y, 0), (x, y, 3.5), 0.05, 6)
        m.poly2(mat, [(x, y, 3.5), (x, y, 2.9), (x + 0.75 * (1 if x < 0 else -1), y, 3.2)])
        cols.append(cyl_col((x, y, 0), (x, y, 3.5), 0.05))

    write_model("fpv_course", m, {
        "orange": (1.0, 0.42, 0.0), "blue": (0.1, 0.35, 0.95), "purple": (0.55, 0.15, 0.85),
        "yellow": (1.0, 0.85, 0.0), "post": (0.25, 0.25, 0.27), "flag_red": (0.9, 0.1, 0.1),
        "flag_white": (0.95, 0.95, 0.95), "numbers": (TEX + "numbers.png", (1, 1, 1)),
    }, "FPV race course: 8 numbered gates (incl. a high gate, a ladder and a hurdle) and a "
       "slalom of flags, north of the launch pad.", cols)


# ==============================================================================================
# Forest
# ==============================================================================================
def gen_forest():
    rnd = random.Random(SEED)
    trees = []

    def place(x, y, min_d):
        return all(math.hypot(x - tx, y - ty) >= min_d for tx, ty, _, _ in trees)

    # Dense wood west of the course, with an irregular eastern edge.
    for _ in range(4000):
        if len(trees) >= 150:
            break
        x, y = rnd.uniform(-170, -50), rnd.uniform(-12, 150)
        if x > -58 - 9 * math.sin(y / 17.0) or not place(x, y, 4.5):
            continue
        trees.append((x, y, "conifer" if rnd.random() < 0.6 else "leafy", rnd.uniform(0.75, 1.3)))
    # Scattered trees and small groups over the rest of the field.
    for _ in range(3000):
        if len(trees) >= 200:
            break
        x, y = rnd.uniform(-400, 400), rnd.uniform(-400, 400)
        if not is_clear(x, y) or not place(x, y, 6):
            continue
        trees.append((x, y, "leafy" if rnd.random() < 0.6 else "conifer", rnd.uniform(0.8, 1.4)))

    m, cols = Mesh(), []
    for x, y, kind, s in trees:
        if kind == "conifer":
            H = 11 * s
            trunk_h, R = 0.22 * H, 0.27 * H
            m.cylinder("trunk", (x, y, 0), (x, y, trunk_h + 0.5), 0.12 + 0.012 * H, 6, caps=False)
            mat = rnd.choice(("conifer_a", "conifer_b"))
            for i in range(3):
                m.cone(mat, (x, y, trunk_h + i * 0.24 * H), R * (1 - 0.27 * i), 0.42 * H - i * 0.05 * H)
            cols.append(cyl_col((x, y, 0), (x, y, H), 0.45 * R))
        else:
            H = 9 * s
            trunk_h = 0.45 * H
            m.cylinder("trunk", (x, y, 0), (x, y, trunk_h + 0.6), 0.16 + 0.015 * H, 6, caps=False)
            mat = rnd.choice(("leaf_a", "leaf_b", "leaf_c"))
            r = 0.3 * H
            m.blob(mat, (x, y, trunk_h + 0.75 * r), (r, r, 0.8 * r))
            ox, oy = rnd.uniform(-0.4, 0.4) * r, rnd.uniform(-0.4, 0.4) * r
            m.blob(mat, (x + ox, y + oy, trunk_h + 1.3 * r), (0.7 * r, 0.7 * r, 0.6 * r), 7, 4)
            cols.append(cyl_col((x, y, 0), (x, y, trunk_h), 0.2))
            cols.append(cyl_col((x, y, trunk_h), (x, y, trunk_h + 1.9 * r), 0.8 * r))
    LAYOUT["trees"] = [(x, y, k) for x, y, k, _ in trees]
    write_model("fpv_forest", m, {
        "trunk": (0.33, 0.22, 0.13), "conifer_a": (0.10, 0.27, 0.13), "conifer_b": (0.14, 0.33, 0.16),
        "leaf_a": (0.24, 0.45, 0.16), "leaf_b": (0.30, 0.50, 0.18), "leaf_c": (0.36, 0.50, 0.16),
    }, "%d trees: a wood west of the race course and trees scattered over the field." % len(trees),
        cols)


# ==============================================================================================
# Buildings (village, farm)
# ==============================================================================================
def building(m, cols, c, depth, width, wall_h, yaw, wall, roof, roof_h, door=True,
             ridge_along_width=None, chimney=None):
    """Walls with a window row per floor, a door on local +x, and a gable or flat (roof_h <= 0)
    roof. chimney: material name for a chimney on the roof, or None."""
    LAYOUT["buildings"].append((c[0], c[1], depth, width, yaw))
    floors = max(1, round(wall_h / 3.1))                      # one row of windows per floor
    m.box(wall, (c[0], c[1], wall_h / 2), (depth, width, wall_h), yaw, tile=(3, wall_h / floors),
          top=False)
    cols.append(box_col((c[0], c[1], wall_h / 2), (depth, width, wall_h), yaw))
    T = frame((c[0], c[1], 0), yaw)
    if door:   # facing local +x (the street)
        m.box("door", T((depth / 2 + 0.03, 0, 1.05)), (0.06, 1.1, 2.1), yaw)
    if roof_h <= 0:                                           # flat roof with a parapet
        m.box("roof_flat", (c[0], c[1], wall_h + 0.3), (depth + 0.2, width + 0.2, 0.6), yaw)
        return
    along_w = ridge_along_width if ridge_along_width is not None else width >= depth
    L, W = (width + 0.6, depth + 0.8) if along_w else (depth + 0.6, width + 0.8)
    ryaw = yaw + (math.pi / 2 if along_w else 0.0)
    m.gable(roof, wall, (c[0], c[1], wall_h), L, W, roof_h, ryaw)
    cols.append(box_col((c[0], c[1], wall_h + roof_h / 3), (L * 0.95, W * 0.6, 2 * roof_h / 3), ryaw))
    if chimney:   # on one slope, a quarter along the ridge, 0.9 m above the ridge
        R = frame((c[0], c[1], wall_h), ryaw)
        ly = W * 0.18
        z_roof = roof_h * (1 - ly / (W / 2))
        top = roof_h + 0.9
        m.box(chimney, R((L * 0.25, ly, (z_roof - 0.3 + top) / 2)), (0.6, 0.6, top - z_roof + 0.3), ryaw)
        cols.append(box_col(R((L * 0.25, ly, (z_roof + top) / 2)), (0.6, 0.6, top - z_roof), ryaw))


def fence(m, cols, p, q, mat="fence", h=1.0, post_every=2.0):
    """Post-and-rail fence from p to q (ground points)."""
    d = (q[0] - p[0], q[1] - p[1])
    L = math.hypot(*d)
    if L < 0.3:
        return
    yaw = math.atan2(d[1], d[0])
    n = max(1, int(round(L / post_every)))
    for k in range(n + 1):
        t = k / n
        m.box(mat, (p[0] + d[0] * t, p[1] + d[1] * t, h / 2), (0.1, 0.1, h), yaw)
    mid = ((p[0] + q[0]) / 2, (p[1] + q[1]) / 2)
    for z in (0.45 * h, 0.85 * h):
        m.box(mat, (mid[0], mid[1], z), (L, 0.05, 0.1), yaw)
    cols.append(box_col((mid[0], mid[1], h / 2), (L, 0.1, h), yaw))


# ==============================================================================================
# Village
# ==============================================================================================
def gen_village():
    rng, rnd = np.random.default_rng(SEED), random.Random(SEED + 1)
    td = tex_dir("fpv_village")
    tex_facade(os.path.join(td, "wall_cream.png"), rng, (170, 215, 230))
    tex_facade(os.path.join(td, "wall_white.png"), rng, (225, 228, 230))
    tex_facade(os.path.join(td, "wall_brick.png"), rng, (60, 75, 150), "brick")
    tex_facade(os.path.join(td, "wall_block.png"), rng, (165, 168, 170), "block")
    tex_facade(os.path.join(td, "wall_barn.png"), rng, (40, 45, 140), "planks")
    tex_roof(os.path.join(td, "roof_tiles.png"), rng, (45, 75, 170))
    tex_roof(os.path.join(td, "roof_dark.png"), rng, (60, 60, 75))
    tex_roof(os.path.join(td, "roof_metal.png"), rng, (140, 140, 135), metal=True)
    m, cols = Mesh(), []

    extra = random.Random(SEED + 11)          # new details; keeps the original layout's sequence
    houses = []
    walls = ("wall_cream", "wall_white", "wall_brick")
    roofs = ("roof_tiles", "roof_tiles", "roof_dark")
    for y in (-45, -66, -87, -108, -129, -150):
        for side in (-1, 1):                                  # west and east of the street
            if side == -1 and y == -108:
                continue                                      # room for the water tower
            depth, width = rnd.uniform(8, 9.5), rnd.uniform(9, 11.5)
            x = STREET_X + side * (STREET_W / 2 + 5 + depth / 2)
            yaw = 0.0 if side == -1 else math.pi              # local +x faces the street
            floors = 2 if rnd.random() < 0.4 else 1
            yc = y + rnd.uniform(-1.5, 1.5)        # same rnd call order as before: same village
            wall, roof, roof_h = rnd.choice(walls), rnd.choice(roofs), rnd.uniform(2.6, 3.6)
            building(m, cols, (x, yc), depth, width, 3.1 * floors + 0.3, yaw, wall, roof, roof_h,
                     chimney="chimney" if extra.random() < 0.7 else None)
            houses.append((x, yc, depth, width, side))

    # Barn, east of the village, door facing west.
    building(m, cols, (148, -80), 14, 24, 5.5, math.pi, "wall_barn", "roof_metal", 4.0, ridge_along_width=True)
    # Three-storey block closing the street.
    building(m, cols, (STREET_X, STREET_Y1 - 12), 14, 26, 9.6, math.pi / 2, "wall_block", None, 0)

    # Water tower: four legs, tank, conical roof.
    cx, cy = 88.0, -108.0
    for sx in (-1, 1):
        for sy in (-1, 1):
            p, q = (cx + sx * 3.2, cy + sy * 3.2, 0), (cx + sx * 2.2, cy + sy * 2.2, 22)
            m.cylinder("steel", p, q, 0.25, 6)
            cols.append(cyl_col(p, q, 0.25))
    LAYOUT["tower"] = (cx, cy, 4.0)
    m.cylinder("tank", (cx, cy, 22), (cx, cy, 28), 4.0, 16)
    m.cone("steel", (cx, cy, 28), 4.3, 2.2, 16)
    cols.append(cyl_col((cx, cy, 22), (cx, cy, 30), 4.2))

    # ---- Details (own random stream: the layout above stays as it was) ----
    tex_cobble(os.path.join(td, "cobble.png"), rng)
    for x, yc, depth, width, side in houses:
        # Yard: fence along the street with a gap at the door, side and back fences, maybe a shed.
        fx, back = STREET_X + side * (STREET_W / 2 + 1.5), x + side * (depth / 2 + 6)
        y0, y1 = yc - width / 2 - 1.5, yc + width / 2 + 1.5
        fence(m, cols, (fx, y0), (fx, yc - 0.9))
        fence(m, cols, (fx, yc + 0.9), (fx, y1))
        for yy in (y0, y1):
            fence(m, cols, (fx, yy), (back, yy))
        fence(m, cols, (back, y0), (back, y1))
        if extra.random() < 0.6:
            sx, sy = x + side * (depth / 2 + 3.2), yc + extra.uniform(-width / 4, width / 4)
            m.box("shed", (sx, sy, 1.1), (2.4, 3.0, 2.2))
            m.box("roof_flat", (sx, sy, 2.28), (2.8, 3.4, 0.16))
            cols.append(box_col((sx, sy, 1.18), (2.8, 3.4, 2.36)))

    # Street lamps, alternating sides, arms over the street.
    for k, y in enumerate(range(-35, -166, -18)):
        side = 1 if k % 2 else -1
        x = STREET_X + side * (STREET_W / 2 + 0.5)
        ax = x - side * 1.4
        m.cylinder("lamp_pole", (x, y, 0), (x, y, 6.0), 0.08, 6)
        m.box("lamp_pole", ((x + ax) / 2, y, 5.95), (1.4, 0.08, 0.08))
        m.box("lamp", (ax, y, 5.85), (0.5, 0.25, 0.12))
        cols.append(cyl_col((x, y, 0), (x, y, 6.0), 0.08))
        cols.append(box_col(((x + ax) / 2, y, 5.92), (1.5, 0.3, 0.2)))

    # Bus stop on the main road at the village junction.
    bx, by = 100.0, ROAD_Y - ROAD_W / 2 - 3.0
    for sx in (-1.6, 1.6):
        m.box("lamp_pole", (bx + sx, by + 0.6, 1.25), (0.08, 0.08, 2.5))
    m.box("glass_panel", (bx, by - 0.7, 1.3), (3.3, 0.04, 1.9))
    m.box("roof_flat", (bx, by - 0.05, 2.55), (3.6, 1.6, 0.1))
    m.box("bench", (bx, by - 0.4, 0.45), (2.6, 0.4, 0.08))
    m.cylinder("lamp_pole", (bx + 2.4, by + 0.6, 0), (bx + 2.4, by + 0.6, 2.7), 0.04, 6)
    m.box("sign", (bx + 2.4, by + 0.6, 2.55), (0.04, 0.5, 0.5))
    cols.append(box_col((bx, by - 0.05, 1.3), (3.6, 1.6, 2.6)))
    cols.append(cyl_col((bx + 2.4, by + 0.6, 0), (bx + 2.4, by + 0.6, 2.8), 0.25))

    # Plaza: paving, benches facing the AprilTag pad, corner lamps.
    px, py = PLAZA
    m.quad("cobble", (px - 10, py - 10, 0.03), (px + 10, py - 10, 0.03), (px + 10, py + 10, 0.03),
           (px - 10, py + 10, 0.03), tile=(2, 2))
    for dx, dy, yaw in ((-7, 0, 0.0), (7, 0, math.pi), (0, -7, math.pi / 2), (0, 7, -math.pi / 2)):
        T = frame((px + dx, py + dy, 0), yaw)
        m.box("bench", T((0, 0, 0.45)), (0.45, 1.8, 0.06), yaw)
        m.box("bench", T((-0.22, 0, 0.7)), (0.05, 1.8, 0.4), yaw)
        for ly in (-0.75, 0.75):
            m.box("lamp_pole", T((0, ly, 0.21)), (0.4, 0.06, 0.42), yaw)
        cols.append(box_col(T((-0.05, 0, 0.45)), (0.55, 1.8, 0.9), yaw))
    for dx in (-8.5, 8.5):
        for dy in (-8.5, 8.5):
            m.cylinder("lamp_pole", (px + dx, py + dy, 0), (px + dx, py + dy, 3.6), 0.07, 6)
            m.box("lamp", (px + dx, py + dy, 3.75), (0.3, 0.3, 0.35))
            cols.append(cyl_col((px + dx, py + dy, 0), (px + dx, py + dy, 3.95), 0.2))

    # Chapel with a bell tower, door facing the plaza.
    building(m, cols, (172, -63), 9, 15, 6.0, math.pi, "wall_white", "roof_dark", 4.5,
             ridge_along_width=True)
    tx, ty = 172.0, -53.5
    m.box("wall_white", (tx, ty, 8.0), (4.0, 4.0, 16.0), tile=(3, 3.1), top=False)
    m.pyramid("roof_dark", (tx, ty, 16.0), 2.3, 5.0)
    m.box("lamp_pole", (tx, ty, 21.8), (0.12, 0.12, 1.6))
    m.box("lamp_pole", (tx, ty, 22.1), (0.12, 0.8, 0.12))
    cols.append(box_col((tx, ty, 8.0), (4.0, 4.0, 16.0)))
    cols.append(box_col((tx, ty, 17.7), (2.6, 2.6, 3.4)))
    LAYOUT["buildings"].append((tx, ty, 4.0, 4.0, 0.0))

    T = lambda f: (TEX + f, (1, 1, 1))
    write_model("fpv_village", m, {
        "wall_cream": T("wall_cream.png"), "wall_white": T("wall_white.png"),
        "wall_brick": T("wall_brick.png"), "wall_block": T("wall_block.png"),
        "wall_barn": T("wall_barn.png"), "roof_tiles": T("roof_tiles.png"),
        "roof_dark": T("roof_dark.png"), "roof_metal": T("roof_metal.png"),
        "roof_flat": (0.45, 0.45, 0.47), "door": (0.30, 0.20, 0.12),
        "steel": (0.45, 0.47, 0.50), "tank": (0.62, 0.70, 0.76),
        "chimney": (0.50, 0.28, 0.22), "fence": (0.55, 0.42, 0.28), "shed": (0.45, 0.33, 0.22),
        "lamp_pole": (0.20, 0.20, 0.22), "lamp": (0.95, 0.92, 0.70), "glass_panel": (0.55, 0.70, 0.75),
        "bench": (0.50, 0.35, 0.20), "sign": (0.10, 0.35, 0.75), "cobble": T("cobble.png"),
    }, "Village south-east of the field: houses with fenced yards and sheds along a lit street, a "
       "barn, a water tower, a three-storey block, a plaza with benches, a chapel with a bell "
       "tower and a bus stop on the main road.", cols)


# ==============================================================================================
# Flat ground cover (roads, fields, aprons) and the ground itself
# ==============================================================================================
def strip(m, mat, p, q, w, z, tile_along, seg=20.0):
    """Flat strip of width w from p to q (ground points), texture u across, v along. Cut into
    pieces of ~seg m: huge triangles lying on the ground z-fight with it on real GPUs (depth
    interpolated over vertices far outside the view)."""
    d = unit((q[0] - p[0], q[1] - p[1], 0))
    n = (-d[1] * w / 2, d[0] * w / 2)
    L = math.hypot(q[0] - p[0], q[1] - p[1])
    k = max(1, int(math.ceil(L / seg)))
    for i in range(k):
        a = (p[0] + (q[0] - p[0]) * i / k, p[1] + (q[1] - p[1]) * i / k)
        b = (p[0] + (q[0] - p[0]) * (i + 1) / k, p[1] + (q[1] - p[1]) * (i + 1) / k)
        v0, v1 = L * i / k / tile_along, L * (i + 1) / k / tile_along
        m.quad(mat, (a[0] + n[0], a[1] + n[1], z), (a[0] - n[0], a[1] - n[1], z),
               (b[0] - n[0], b[1] - n[1], z), (b[0] + n[0], b[1] + n[1], z),
               uv=[(0, v0), (1, v0), (1, v1), (0, v1)])


def flat(m, mat, x0, x1, y0, y1, z, tile, cell=20.0, swap=False):
    """Axis-aligned flat rectangle cut into ~cell m tiles (see strip()), texture repeating every
    tile m; swap: texture u along y instead of x."""
    nx, ny = max(1, int(math.ceil((x1 - x0) / cell))), max(1, int(math.ceil((y1 - y0) / cell)))
    xs = [x0 + (x1 - x0) * i / nx for i in range(nx + 1)]
    ys = [y0 + (y1 - y0) * j / ny for j in range(ny + 1)]
    uv = (lambda x, y: ((y - y0) / tile, (x - x0) / tile)) if swap else (lambda x, y: ((x - x0) / tile, (y - y0) / tile))
    for i in range(nx):
        for j in range(ny):
            pts = [(xs[i], ys[j]), (xs[i + 1], ys[j]), (xs[i + 1], ys[j + 1]), (xs[i], ys[j + 1])]
            m.poly(mat, [(x, y, z) for x, y in pts], [uv(x, y) for x, y in pts])


def gen_ground_mesh(half=2000.0, cell=50.0, tile=25.0):
    """models/fpv_ground/meshes/ground.obj: the grass plane as a grid (see strip() for why not
    one quad); UVs repeat the 25 m texture."""
    n = int(2 * half / cell)
    path = os.path.join(MODELS, "fpv_ground", "meshes", "ground.obj")
    with open(path, "w", newline="\n") as f:
        f.write("# Generated by tools/make_world.py: ground plane for fpv_ground, %d m x %d m centred on\n"
                "# the origin, a grid of %d m cells (%d triangles); the %d m texture repeats.\n"
                % (2 * half, 2 * half, cell, 2 * n * n, tile))
        for j in range(n + 1):
            for i in range(n + 1):
                f.write("v %.1f %.1f 0\n" % (-half + i * cell, -half + j * cell))
        for j in range(n + 1):
            for i in range(n + 1):
                f.write("vt %.4f %.4f\n" % (i * cell / tile, j * cell / tile))
        f.write("vn 0 0 1\n")
        for j in range(n):
            for i in range(n):
                a = j * (n + 1) + i + 1
                b, c, d = a + 1, a + n + 2, a + n + 1
                f.write("f %d/%d/1 %d/%d/1 %d/%d/1\nf %d/%d/1 %d/%d/1 %d/%d/1\n" % (a, a, b, b, c, c, a, a, c, c, d, d))
    print("  %-14s %6d triangles (ground grid)" % ("fpv_ground", 2 * n * n))


# ==============================================================================================
# Roads, parking, power line
# ==============================================================================================
CAR_COLORS = {
    "car_red": (0.75, 0.08, 0.08), "car_blue": (0.10, 0.25, 0.70), "car_white": (0.92, 0.92, 0.92),
    "car_black": (0.06, 0.06, 0.07), "car_silver": (0.62, 0.64, 0.66), "car_yellow": (0.95, 0.75, 0.05),
    "car_green": (0.12, 0.40, 0.20),
}


def car(m, c, yaw, paint, kind="car"):
    """Low-poly road vehicle at ground position c, nose along local +x."""
    T = frame((c[0], c[1], 0.0), yaw)
    if kind == "truck":
        m.box(paint, T((1.9, 0, 1.45)), (1.9, 2.4, 2.3), yaw)          # cab
        m.box("glass", T((2.86, 0, 1.9)), (0.04, 2.0, 0.8), yaw)
        m.box("cargo", T((-1.4, 0, 1.75)), (4.6, 2.5, 2.9), yaw)        # box body
        wheels, r = ((2.1, 1.1), (-2.4, 1.1), (-3.2, 1.1)), 0.48
    elif kind == "van":
        m.box(paint, T((0, 0, 1.25)), (4.9, 2.0, 1.9), yaw)
        m.box("glass", T((1.9, 0, 1.6)), (1.0, 1.9, 0.6), yaw)
        wheels, r = ((1.6, 0.95), (-1.6, 0.95)), 0.36
    else:
        big = kind == "suv"
        L, W = (4.7, 1.9) if big else (4.3, 1.8)
        m.box(paint, T((0, 0, 0.75 if big else 0.65)), (L, W, 0.9 if big else 0.7), yaw)
        m.box("glass", T((-0.2, 0, 1.45 if big else 1.25)), (2.6 if big else 2.2, W - 0.15, 0.55), yaw,
              top_mat=paint)
        wheels, r = ((L / 2 - 0.8, W / 2 - 0.05), (-L / 2 + 0.8, W / 2 - 0.05)), 0.36 if big else 0.32
    for wx, wy in wheels:
        for s in (-1, 1):
            m.cylinder("tyre", T((wx, s * wy, r)), T((wx, s * (wy - 0.22), r)), r, 8)


def gen_roads():
    rng, rnd = np.random.default_rng(SEED), random.Random(SEED + 2)
    td = tex_dir("fpv_roads")
    tex_road(os.path.join(td, "road.png"), rng)
    tex_road(os.path.join(td, "asphalt.png"), rng, lines=False)
    tex_parking(os.path.join(td, "parking.png"), rng)
    m, cols = Mesh(), []

    # Main road east-west, the village street north-south, a driveway, the parking lot. Raised a
    # few cm so they win the depth test against the ground far away.
    y0 = ROAD_Y - ROAD_W / 2
    strip(m, "road", (-420, ROAD_Y), (420, ROAD_Y), ROAD_W, 0.08, 7.0, seg=21.0)
    strip(m, "road", (STREET_X, STREET_Y1), (STREET_X, y0), STREET_W, 0.09, 7.0)
    strip(m, "asphalt", (40, PARKING[3]), (40, y0), 6.0, 0.075, 7.0)
    px0, px1, py0, py1 = PARKING
    m.quad("parking", (px0, py0, 0.07), (px1, py0, 0.07), (px1, py1, 0.07), (px0, py1, 0.07))

    # Parked vehicles: bays are 2.5 m wide, rows along the north and south edges.
    paints = list(CAR_COLORS)
    for row_y, yaw in ((py1 - 2.5, -math.pi / 2), (py0 + 2.5, math.pi / 2)):
        for bay in range(14):
            if rnd.random() < 0.45:
                continue
            bx = px0 + 1.25 + 2.5 * bay
            car(m, (bx, row_y), yaw + rnd.uniform(-0.05, 0.05), rnd.choice(paints))
            LAYOUT["parked"].append((bx, row_y, 1.8, 4.3))
            cols.append(box_col((bx, row_y, 0.8), (1.9, 4.4, 1.6), 0.0))
    car(m, (px0 + 6, (py0 + py1) / 2), 0.0, "car_white", "truck")
    cols.append(box_col((px0 + 6, (py0 + py1) / 2, 1.6), (7.4, 2.5, 3.2), 0.0))
    car(m, (px1 - 5, (py0 + py1) / 2 + 1), math.pi, "car_silver", "van")
    cols.append(box_col((px1 - 5, (py0 + py1) / 2 + 1, 1.1), (4.9, 2.0, 2.2), 0.0))

    # Power line along the north side of the road: poles every 45 m, three sagging wires.
    py, xs = ROAD_Y + 7.0, list(range(-360, 361, 45))
    attach = ((-1.15, 9.45), (1.15, 9.45), (0.0, 10.05))
    LAYOUT["power"] = (xs[0], xs[-1], py, xs)
    for x in xs:
        m.cylinder("wood", (x, py, 0), (x, py, 10.2), 0.14, 8)
        m.box("steel", (x, py, 9.35), (0.12, 2.6, 0.12))
        cols.append(cyl_col((x, py, 0), (x, py, 10.2), 0.14))
        cols.append(box_col((x, py, 9.35), (0.12, 2.6, 0.12)))
    for xa, xb in zip(xs, xs[1:]):
        for dy, z in attach:
            a, b = (xa, py + dy, z), (xb, py + dy, z)
            mid = ((xa + xb) / 2, py + dy, z - 0.8)                       # sag
            for p, q in ((a, mid), (mid, b)):
                m.cylinder("wire", p, q, 0.02, 4, caps=False)
                cols.append(cyl_col(p, q, 0.03))

    T = lambda f: (TEX + f, (1, 1, 1))
    mats = {"road": T("road.png"), "asphalt": T("asphalt.png"), "parking": T("parking.png"),
            "glass": (0.12, 0.16, 0.20), "tyre": (0.05, 0.05, 0.05), "cargo": (0.85, 0.85, 0.82),
            "wood": (0.35, 0.25, 0.16), "steel": (0.45, 0.47, 0.50), "wire": (0.10, 0.10, 0.10)}
    mats.update(CAR_COLORS)
    write_model("fpv_roads", m, mats, "Roads, a parking lot with parked vehicles and a power line "
                "along the main road.", cols)


# ==============================================================================================
# Farm: fields, tracks, farmyard, hay bales, pond
# ==============================================================================================
FIELDS = [  # x0, x1, y0, y1, kind
    (-200, -152, -195, -132, "wheat"),
    (-148, -100, -195, -132, "soil"),
    (-200, -152, -128, -60, "soil_b"),
    (-148, -100, -128, -60, "meadow"),
]
TRACKS = [((-150.0, ROAD_Y - ROAD_W / 2), (-150.0, -197.0)),
          ((-202.0, -130.0), (-98.0, -130.0)),
          ((-77.0, ROAD_Y - ROAD_W / 2), (-77.0, -66.0))]




def hay_bale(m, cols, x, y, z, yaw, r=0.75, w=1.2):
    T = frame((x, y, 0), yaw)
    p, q = T((0, -w / 2, z)), T((0, w / 2, z))
    m.cylinder("hay", p, q, r, 10)
    cols.append(cyl_col(p, q, r))


def gen_farm():
    rng, rnd = np.random.default_rng(SEED + 20), random.Random(SEED + 20)
    td = tex_dir("fpv_farm")
    tex_soil(os.path.join(td, "soil.png"), rng)
    tex_soil(os.path.join(td, "soil_dark.png"), rng, (30, 55, 85))
    tex_wheat(os.path.join(td, "wheat.png"), rng)
    tex_dirt(os.path.join(td, "dirt.png"), rng)
    m, cols = Mesh(), []

    for x0, x1, y0, y1, kind in FIELDS:
        LAYOUT["under"].append(("rect", (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0, 0.0,
                                {"wheat": (70, 190, 225), "soil": (50, 85, 125), "soil_b": (40, 70, 105),
                                 "meadow": (110, 170, 120)}[kind]))
        if kind == "wheat":       # standing crop, 0.9 m: a block without collision (soft)
            m.box("wheat", ((x0 + x1) / 2, (y0 + y1) / 2, 0.45), (x1 - x0, y1 - y0, 0.9), tile=(4, 4))
        elif kind == "soil":      # furrows east-west
            flat(m, "soil", x0, x1, y0, y1, 0.06, 8.0)
        elif kind == "soil_b":    # furrows north-south
            flat(m, "soil_dark", x0, x1, y0, y1, 0.06, 8.0, swap=True)
    for p, q in TRACKS:
        strip(m, "dirt", p, q, 4.0, 0.065, 4.0)
        LAYOUT["under"].append(("line", p[0], p[1], q[0], q[1], (95, 130, 150), 4))

    # Round hay bales on the meadow, and a stack in the farmyard.
    for i in range(5):
        for j in range(6):
            if rnd.random() < 0.3:
                continue
            hay_bale(m, cols, -140 + 9 * i + rnd.uniform(-1.5, 1.5), -120 + 10.5 * j + rnd.uniform(-1.5, 1.5),
                     0.75, rnd.uniform(0, math.pi))
    for k in range(3):
        hay_bale(m, cols, -92.0 + 1.55 * k, -70.0, 0.75, 0.0)
    for k in range(2):
        hay_bale(m, cols, -92.0 + 0.775 + 1.55 * k, -70.0, 0.75 + 1.3, 0.0)

    # Farmyard: gravel, farmhouse, machine shed, silo, a hay trailer, a fence with a gate.
    fx0, fx1, fy0, fy1 = FARMYARD
    flat(m, "gravel", fx0, fx1, fy0, fy1, 0.04, 10.0)
    LAYOUT["under"].append(("rect", (fx0 + fx1) / 2, (fy0 + fy1) / 2, fx1 - fx0, fy1 - fy0, 0.0, (120, 135, 140)))
    building(m, cols, (-66, -76), 9, 11, 3.4, math.pi, "wall_cream", "roof_tiles", 3.0, chimney="chimney")
    building(m, cols, (-86, -90), 8, 16, 4.5, 0.0, "wall_barn", "roof_metal", 1.6)
    sx, sy = -66.0, -96.0
    m.cylinder("silo", (sx, sy, 0), (sx, sy, 14), 3.0, 16)
    m.blob("silo_top", (sx, sy, 14), (3.0, 3.0, 2.0), 16, 6)
    cols.append(cyl_col((sx, sy, 0), (sx, sy, 16), 3.0))
    LAYOUT["over"].append(("circle", sx, sy, 3.0, (200, 200, 200)))
    tx, ty = -76.0, -99.0
    m.box("trailer", (tx, ty, 0.95), (4.2, 2.0, 0.25))
    for wx in (-1.0, 1.0):
        for s in (-1, 1):
            m.cylinder("tyre", (tx + wx, ty + s * 1.0, 0.45), (tx + wx, ty + s * 0.75, 0.45), 0.45, 8)
    for k in range(2):
        hay_bale(m, cols, tx - 1.0 + 2.0 * k, ty, 1.08 + 0.75, math.pi / 2)
    cols.append(box_col((tx, ty, 0.55), (4.2, 2.0, 1.1)))
    fence(m, cols, (fx0, fy0), (fx1, fy0))
    fence(m, cols, (fx1, fy0), (fx1, fy1))
    fence(m, cols, (fx0, fy0), (fx0, fy1))
    fence(m, cols, (fx0, fy1), (-79.5, fy1))
    fence(m, cols, (-74.5, fy1), (fx1, fy1))

    # Pond: water, a sandy bank, reeds, a jetty and a rowing boat.
    cx, cy, rx, ry = POND
    N = 28

    def ring(k, s):
        a = 2 * math.pi * k / N
        return (cx + s * rx * math.cos(a), cy + s * ry * math.sin(a))

    for k in range(N):
        a0, a1, b0, b1 = ring(k, 0.9), ring(k + 1, 0.9), ring(k, 1.3), ring(k + 1, 1.3)
        m.quad("sand", (*a0, 0.035), (*b0, 0.035), (*b1, 0.035), (*a1, 0.035))
    m.poly("water", [(*ring(k, 1.0), 0.045) for k in range(N)])
    LAYOUT["under"].append(("ellipse", cx, cy, 1.3 * rx, 1.3 * ry, (150, 190, 205)))
    LAYOUT["under"].append(("ellipse", cx, cy, rx, ry, (170, 120, 60)))
    for _ in range(16):
        a, s = rnd.uniform(0, 2 * math.pi), rnd.uniform(0.85, 1.05)
        if math.sin(a) > 0.8 and abs(math.cos(a)) < 0.4:
            continue                                          # keep the jetty's shore free
        bx, by = cx + s * rx * math.cos(a), cy + s * ry * math.sin(a)
        for _ in range(6):
            m.cone("reed", (bx + rnd.uniform(-0.6, 0.6), by + rnd.uniform(-0.6, 0.6), 0.0),
                   0.04, rnd.uniform(1.2, 2.0), 3)
    jx = cx + 4.0
    m.box("wood", (jx, cy + 7.5, 0.44), (1.6, 9.0, 0.12), bottom=True)
    for yy in (cy + 3.4, cy + 5.4, cy + 7.4, cy + 9.4, cy + 11.4):
        for s in (-0.7, 0.7):
            m.cylinder("wood", (jx + s, yy, 0), (jx + s, yy, 0.4), 0.08, 6)
    cols.append(box_col((jx, cy + 7.5, 0.25), (1.6, 9.0, 0.5)))
    m.blob("boat", (cx - 5.0, cy - 2.0, 0.12), (2.2, 0.75, 0.35), 10, 4)
    m.box("wood", (cx - 5.0, cy - 2.0, 0.38), (0.25, 1.3, 0.05))
    cols.append(box_col((cx - 5.0, cy - 2.0, 0.2), (4.2, 1.4, 0.45)))

    V = lambda f: ("../../fpv_village/materials/textures/" + f, (1, 1, 1))
    T = lambda f: (TEX + f, (1, 1, 1))
    write_model("fpv_farm", m, {
        "wheat": T("wheat.png"), "soil": T("soil.png"), "soil_dark": T("soil_dark.png"), "dirt": T("dirt.png"),
        "gravel": (0.56, 0.53, 0.48), "hay": (0.85, 0.72, 0.35), "fence": (0.55, 0.42, 0.28),
        "wall_cream": V("wall_cream.png"), "roof_tiles": V("roof_tiles.png"), "wall_barn": V("wall_barn.png"),
        "roof_metal": V("roof_metal.png"), "door": (0.30, 0.20, 0.12), "roof_flat": (0.45, 0.45, 0.47),
        "chimney": (0.50, 0.28, 0.22), "silo": (0.75, 0.77, 0.78), "silo_top": (0.55, 0.57, 0.60),
        "trailer": (0.60, 0.15, 0.10), "tyre": (0.05, 0.05, 0.05), "water": (0.16, 0.32, 0.40),
        "sand": (0.78, 0.70, 0.52), "reed": (0.45, 0.55, 0.25), "wood": (0.45, 0.33, 0.20),
        "boat": (0.55, 0.35, 0.20),
    }, "Farm south-west of the start: wheat, ploughed fields and a meadow with hay bales, dirt "
       "tracks, a farmyard (house, machine shed, silo, hay trailer) and a pond with a jetty.", cols)


# ==============================================================================================
# Bando: an abandoned concrete frame to fly through
# ==============================================================================================
def gen_bando():
    rng, rnd = np.random.default_rng(SEED + 30), random.Random(SEED + 30)
    td = tex_dir("fpv_bando")
    tex_concrete(os.path.join(td, "concrete.png"), rng)
    tex_concrete(os.path.join(td, "graffiti.png"), rng, graffiti=True)
    m, cols = Mesh(), []
    cx, cy = BANDO
    X0, X1, Y0, Y1 = cx - 10.2, cx + 10.2, cy - 6.2, cy + 6.2

    def solid(mat, c, size):
        m.box(mat, c, size, tile=(3, 3), bottom=True)
        cols.append(box_col(c, size))

    def slab(z, x0, x1, y0, y1, hole=None):
        parts = [(x0, x1, y0, y1)] if hole is None else [
            (x0, x1, y0, hole[2]), (x0, x1, hole[3], y1), (x0, hole[0], hole[2], hole[3]), (hole[1], x1, hole[2], hole[3])]
        for a0, a1, b0, b1 in parts:
            if a1 - a0 > 0.05 and b1 - b0 > 0.05:
                solid("concrete", ((a0 + a1) / 2, (b0 + b1) / 2, z - 0.125), (a1 - a0, b1 - b0, 0.25))

    def wall(along, a0, a1, b, z0, z1, mat, openings=()):
        """Wall along x (at y = b) or along y (at x = b); openings: (o0, o1, oz0, oz1)."""
        pieces, cur = [], a0
        for o0, o1, oz0, oz1 in sorted(openings):
            pieces.append((cur, o0, z0, z1))
            if oz0 > z0:
                pieces.append((o0, o1, z0, oz0))
            if oz1 < z1:
                pieces.append((o0, o1, oz1, z1))
            cur = o1
        pieces.append((cur, a1, z0, z1))
        for p0, p1, q0, q1 in pieces:
            if p1 - p0 > 0.05 and q1 - q0 > 0.05:
                mid = (p0 + p1) / 2
                c = (mid, b, (q0 + q1) / 2) if along == "x" else (b, mid, (q0 + q1) / 2)
                solid(mat, c, (p1 - p0, 0.25, q1 - q0) if along == "x" else (0.25, p1 - p0, q1 - q0))

    # Ground slab, floors with holes to fly up through, half a roof.
    m.box("concrete", (cx, cy, 0.075), (X1 - X0, Y1 - Y0, 0.15), tile=(3, 3))
    slab(3.4, X0, X1, Y0, Y1, hole=(cx + 2, cx + 8, cy - 4, cy + 1))
    slab(6.8, X0, X1, Y0, Y1, hole=(cx - 8, cx - 2, cy - 2, cy + 4))
    slab(10.2, X0, cx + 0.2, Y0, Y1)
    # Columns; the eastern ones stick out of the missing roof with rebar.
    for i in range(5):
        for j in range(3):
            x, y = cx - 10 + 5 * i, cy - 6 + 6 * j
            h = 10.2 if x <= cx else 11.2
            solid("concrete", (x, y, h / 2), (0.4, 0.4, h))
            if x > cx:
                for dx in (-0.12, 0.12):
                    for dy in (-0.12, 0.12):
                        m.cylinder("rebar", (x + dx, y + dy, h), (x + dx + 0.05, y + dy, h + 0.8), 0.015, 4, caps=False)
    # Walls (thickness 0.25) with windows and doorways.
    yS, yN, xW, xE = Y0 + 0.12, Y1 - 0.12, X0 + 0.12, X1 - 0.12
    wall("x", X0, X1, yS, 0.15, 3.15, "graffiti",
         [(cx - 7.5, cx - 5.5, 1.0, 2.3), (cx - 1.0, cx + 1.0, 0.15, 2.5), (cx + 5.0, cx + 7.0, 1.0, 2.3)])
    wall("y", Y0, Y1, xW, 0.15, 3.15, "graffiti", [(cy - 1.2, cy + 1.2, 0.15, 2.6)])
    wall("x", cx, X1, yN, 0.15, 3.15, "graffiti", [(cx + 4.0, cx + 6.0, 1.0, 2.3)])
    wall("x", X0, cx, yS, 3.4, 6.55, "concrete", [(cx - 8.0, cx - 6.4, 4.3, 5.6), (cx - 4.0, cx - 2.4, 4.3, 5.6)])
    wall("y", Y0, Y1, xE, 3.4, 6.55, "concrete", [(cy - 4.0, cy - 2.0, 4.3, 5.6), (cy + 1.5, cy + 3.5, 4.3, 5.6)])
    wall("x", X0, cx, yN, 6.8, 9.95, "concrete", [(cx - 7.0, cx - 3.0, 7.6, 9.3)])
    wall("y", Y0, Y1, xW, 6.8, 9.95, "concrete", [(cy - 3.5, cy - 1.5, 7.6, 9.0), (cy + 1.5, cy + 3.5, 7.6, 9.0)])
    # Rubble heaps and a burnt-out car.
    for _ in range(10):
        x, y = cx + rnd.uniform(-14, 14), cy + rnd.uniform(-10, 10)
        m.blob("rubble", (x, y, 0.0), (rnd.uniform(0.6, 1.6), rnd.uniform(0.6, 1.6), rnd.uniform(0.3, 0.7)), 6, 4)
    car(m, (cx + 14.5, cy + 3.0), 0.5, "rust")
    cols.append(box_col((cx + 14.5, cy + 3.0, 0.8), (4.4, 1.9, 1.6), 0.5))
    LAYOUT["over"].append(("rect", cx, cy, X1 - X0, Y1 - Y0, 0.0, (150, 150, 150)))
    LAYOUT["over"].append(("label", cx + 12, cy - 2, "bando"))

    T = lambda f: (TEX + f, (1, 1, 1))
    write_model("fpv_bando", m, {
        "concrete": T("concrete.png"), "graffiti": T("graffiti.png"), "rebar": (0.35, 0.22, 0.15),
        "rubble": (0.55, 0.54, 0.52), "rust": (0.35, 0.18, 0.10), "glass": (0.12, 0.16, 0.20),
        "tyre": (0.05, 0.05, 0.05),
    }, "Abandoned three-storey concrete frame (bando) south of the road: holes in the floors, "
       "windows and doorways to fly through, graffiti, rubble and a burnt-out car.", cols)


# ==============================================================================================
# Industrial yard: hangar, fuel tanks, container yard with a gantry crane
# ==============================================================================================
CONTAINER_BGR = {"cont_red": (40, 45, 170), "cont_blue": (150, 80, 30), "cont_green": (60, 120, 40),
                 "cont_orange": (30, 110, 225), "cont_grey": (140, 140, 135), "cont_white": (215, 215, 210),
                 "cont_brown": (40, 70, 110)}


def gen_industry():
    rng, rnd = np.random.default_rng(SEED + 40), random.Random(SEED + 40)
    td = tex_dir("fpv_industry")
    tex_concrete(os.path.join(td, "apron.png"), rng)
    tex_roof(os.path.join(td, "hangar.png"), rng, (150, 150, 145), metal=True)
    for name, bgr in CONTAINER_BGR.items():
        tex_container(os.path.join(td, name + ".png"), rng, bgr)
    m, cols = Mesh(), []
    x0, x1, y0, y1 = INDUSTRY
    flat(m, "apron", x0, x1, y0, y1, 0.05, 10.0)
    LAYOUT["under"].append(("rect", (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0, 0.0, (140, 140, 140)))

    # Hangar: a corrugated half-cylinder along x, open at both ends.
    hx0, hx1, hy, R, N = 113.0, 147.0, 182.0, 9.0, 14
    L = hx1 - hx0

    def P(x, th):
        return (x, hy + R * math.cos(th), R * math.sin(th))

    for k in range(N):
        ta, tb = math.pi * k / N, math.pi * (k + 1) / N
        va, vb = R * ta / 4.0, R * tb / 4.0
        m.quad("hangar", P(hx0, tb), P(hx1, tb), P(hx1, ta), P(hx0, ta),
               uv=[(0, vb), (L / 4.0, vb), (L / 4.0, va), (0, va)])
        m.quad("hangar_in", P(hx0, ta), P(hx1, ta), P(hx1, tb), P(hx0, tb))
        for x in (hx0, hx1):
            m.cylinder("steel", P(x, ta), P(x, tb), 0.15, 6, caps=False)
        tm = (ta + tb) / 2
        cols.append(box_col_rpy(((hx0 + hx1) / 2, hy + R * math.cos(tm), R * math.sin(tm)),
                                (L, 2 * R * math.sin((tb - ta) / 2) + 0.1, 0.2), (tm + math.pi / 2, 0.0, 0.0)))
    for i in range(6):                                       # crates inside
        c = (hx0 + 8 + 3.2 * (i % 3), hy - 5 + 1.3 * (i // 3), 0.65)
        m.box("crate", c, (1.2, 1.2, 1.2))
        cols.append(box_col(c, (1.2, 1.2, 1.2)))
    LAYOUT["over"].append(("rect", (hx0 + hx1) / 2, hy, L, 2 * R, 0.0, (175, 175, 170)))
    LAYOUT["over"].append(("label", hx0 + 2, hy + 2, "hangar"))

    # Fuel tanks with a pipe between them, and barrels.
    for tx in (118.0, 130.0, 142.0):
        m.cylinder("tank_white", (tx, 148.0, 0), (tx, 148.0, 9.0), 4.2, 16)
        m.cone("tank_roof", (tx, 148.0, 9.0), 4.4, 1.0, 16)
        m.box("steel", (tx, 143.75, 4.5), (0.5, 0.1, 9.0))   # ladder
        cols.append(cyl_col((tx, 148.0, 0), (tx, 148.0, 10.0), 4.3))
        LAYOUT["over"].append(("circle", tx, 148.0, 4.2, (215, 215, 215)))
    for z in (1.0, 1.6):
        m.cylinder("pipe", (114.0, 142.6, z), (146.0, 142.6, z), 0.2, 8)
        cols.append(cyl_col((114.0, 142.6, z), (146.0, 142.6, z), 0.2))
    for xx in range(116, 146, 6):
        m.box("steel", (xx, 142.6, 0.75), (0.15, 0.15, 1.5))
    for i in range(12):
        bx, by = 148.6 + 1.0 * (i % 4) + rnd.uniform(-0.1, 0.1), 140.5 + 1.0 * (i // 4)
        mat = rnd.choice(("barrel_blue", "barrel_red", "barrel_yellow"))
        if rnd.random() < 0.15:                              # knocked over
            m.cylinder(mat, (bx - 0.45, by, 0.3), (bx + 0.45, by, 0.3), 0.3, 8)
        else:
            m.cylinder(mat, (bx, by, 0), (bx, by, 0.9), 0.3, 8)
    cols.append(box_col((150.1, 141.5, 0.45), (4.0, 3.0, 0.9)))

    # Container yard: stacks of 20 ft containers, aisles to fly along, a gantry crane across.
    for y in (142.0, 150.0, 158.0, 176.0, 184.0, 192.0):
        for x in (160.0, 167.0, 174.0, 184.0, 191.0, 198.0):
            r = rnd.random()
            h = 0 if r < 0.15 else 1 if r < 0.5 else 2 if r < 0.8 else 3
            for k in range(h):
                mat = rnd.choice(list(CONTAINER_BGR))
                m.box(mat, (x, y, 1.295 + 2.59 * k), (6.06, 2.44, 2.59), rnd.uniform(-0.03, 0.03), tile=(2.5, 2.6))
                if k == h - 1:
                    LAYOUT["over"].append(("rect", x, y, 6.06, 2.44, 0.0, tuple(int(c) for c in CONTAINER_BGR[mat])))
            if h:
                cols.append(box_col((x, y, 1.295 * h), (6.1, 2.5, 2.59 * h)))
    gx = 179.0
    for gy in (138.0, 196.0):
        for sx in (-1.2, 1.2):
            m.box("crane", (gx + sx, gy, 7.0), (0.6, 0.6, 14.0))
            cols.append(box_col((gx + sx, gy, 7.0), (0.6, 0.6, 14.0)))
        m.box("crane", (gx, gy, 0.4), (3.4, 1.2, 0.8))
    m.box("crane", (gx, 167.0, 14.5), (3.0, 60.0, 1.0), bottom=True)
    cols.append(box_col((gx, 167.0, 14.5), (3.0, 60.0, 1.0)))
    m.box("steel", (gx, 160.0, 13.6), (2.6, 3.0, 0.8), bottom=True)
    m.cylinder("wire", (gx, 160.0, 13.2), (gx, 160.0, 8.2), 0.03, 4, caps=False)
    m.box("crane", (gx, 160.0, 8.0), (0.5, 0.5, 0.4), bottom=True)
    cols.append(box_col((gx, 160.0, 13.6), (2.6, 3.0, 0.8)))
    cols.append(cyl_col((gx, 160.0, 7.8), (gx, 160.0, 13.2), 0.25))
    LAYOUT["over"].append(("line", gx, 138.0, gx, 196.0, (20, 190, 240), 3))

    T = lambda f: (TEX + f, (1, 1, 1))
    mats = {"apron": T("apron.png"), "hangar": T("hangar.png"), "hangar_in": (0.38, 0.38, 0.37),
            "steel": (0.45, 0.47, 0.50), "crate": (0.55, 0.40, 0.22), "tank_white": (0.85, 0.86, 0.86),
            "tank_roof": (0.60, 0.62, 0.64), "pipe": (0.70, 0.60, 0.15), "barrel_blue": (0.10, 0.25, 0.65),
            "barrel_red": (0.70, 0.10, 0.08), "barrel_yellow": (0.90, 0.72, 0.05), "crane": (0.95, 0.75, 0.05),
            "wire": (0.10, 0.10, 0.10)}
    mats.update({name: T(name + ".png") for name in CONTAINER_BGR})
    write_model("fpv_industry", m, mats, "Industrial yard north-east of the field: an open-ended "
                "hangar to fly through, fuel tanks, barrels and a container yard with aisles and a "
                "gantry crane.", cols)


# ==============================================================================================
# Lattice radio tower
# ==============================================================================================
def gen_tower():
    m, cols = Mesh(), []
    tx, ty = TOWER
    H, n, r0, r1 = 45.0, 15, 1.6, 0.6

    def leg(k, z):
        r, a = r0 + (r1 - r0) * z / H, 2 * math.pi * k / 3 + math.pi / 2
        return (tx + r * math.cos(a), ty + r * math.sin(a), z)

    for i in range(n):
        z0, z1 = H * i / n, H * (i + 1) / n
        for k in range(3):
            m.cylinder("tower_red" if i % 2 else "tower_white", leg(k, z0), leg(k, z1), 0.09, 5, caps=False)
            m.cylinder("tower_steel", leg(k, z0), leg((k + 1) % 3, z1), 0.035, 4, caps=False)
            m.cylinder("tower_steel", leg(k, z1), leg((k + 1) % 3, z1), 0.035, 4, caps=False)
    for k in range(3):                                         # panel antennas
        a = 2 * math.pi * k / 3 + math.pi / 2
        p = leg(k, H - 3)
        m.box("antenna", (p[0] + 0.35 * math.cos(a), p[1] + 0.35 * math.sin(a), H - 3), (0.15, 0.45, 1.8), a)
    m.blob("antenna", (tx + 1.3, ty, 32.0), (0.15, 0.9, 0.9), 10, 5)     # dish facing east
    m.cylinder("tower_steel", (tx, ty, H), (tx, ty, H + 5), 0.06, 6)
    m.blob("beacon", (tx, ty, H + 5.1), (0.18, 0.18, 0.18), 6, 4)
    cols += [cyl_col((tx, ty, 0), (tx, ty, 22), 1.3), cyl_col((tx, ty, 22), (tx, ty, H), 0.95),
             cyl_col((tx, ty, H), (tx, ty, H + 5.3), 0.15)]
    # Guy wires to concrete anchors 22 m out, a fence and an equipment hut at the base.
    for k in range(3):
        a = 2 * math.pi * k / 3 + math.pi / 2
        top, anc = leg(k, 30.0), (tx + 22 * math.cos(a), ty + 22 * math.sin(a), 0.5)
        m.cylinder("wire", top, anc, 0.02, 4, caps=False)
        m.box("concrete", (anc[0], anc[1], 0.3), (1.2, 1.2, 0.6))
        cols += [cyl_col(top, anc, 0.04), box_col((anc[0], anc[1], 0.3), (1.2, 1.2, 0.6))]
        LAYOUT["over"].append(("line", tx, ty, anc[0], anc[1], (60, 60, 60), 1))
    for (ax, ay), (bx, by) in (((-5, -5), (5, -5)), ((5, -5), (5, 5)), ((5, 5), (-5, 5)), ((-5, 5), (-5, -5))):
        fence(m, cols, (tx + ax, ty + ay), (tx + bx, ty + by), "tower_steel", 1.8)
    m.box("hut", (tx + 2.6, ty - 2.6, 1.3), (2.4, 2.0, 2.6))
    cols.append(box_col((tx + 2.6, ty - 2.6, 1.3), (2.4, 2.0, 2.6)))
    LAYOUT["over"].append(("tower", tx, ty))
    write_model("fpv_tower", m, {
        "tower_red": (0.85, 0.12, 0.10), "tower_white": (0.93, 0.93, 0.93), "tower_steel": (0.50, 0.52, 0.55),
        "antenna": (0.85, 0.85, 0.82), "beacon": (1.0, 0.15, 0.10), "wire": (0.10, 0.10, 0.10),
        "concrete": (0.62, 0.62, 0.60), "hut": (0.72, 0.74, 0.70), "fence": (0.50, 0.52, 0.55),
    }, "45 m lattice radio tower north of the course, with guy wires, antennas, a fenced base and "
       "an equipment hut.", cols)


# ==============================================================================================
# Fly-through ring (autonomous flight tests)
# ==============================================================================================
def gen_ring():
    cx, cy, cz, ri, r, yaw = RING
    R = ri + r                                   # radius of the tube's centre line
    T = frame((cx, cy, 0.0), yaw)                # local x = the ring's axis, ring in local y-z
    N, M, stripes = 48, 10, 8
    m, cols = Mesh(), []

    def centre(i):
        th = 2 * math.pi * i / N
        return (0.0, R * math.cos(th), cz + R * math.sin(th)), (0.0, math.cos(th), math.sin(th))

    def P(i, j):
        (c, n1), ph = centre(i), 2 * math.pi * j / M
        return T(tuple(c[k] + r * (math.cos(ph) * n1[k] + math.sin(ph) * (1.0, 0.0, 0.0)[k]) for k in range(3)))

    for i in range(N):
        mat = "ring_orange" if (i * stripes // N) % 2 == 0 else "ring_white"
        for j in range(M):
            m.poly(mat, [P(i, j), P(i + 1, j), P(i + 1, j + 1), P(i, j + 1)])
    for i in range(0, N, 2):                     # collisions: 24 cylinders along the tube
        cols.append(cyl_col(T(centre(i)[0]), T(centre(i + 2)[0]), r))
    # Two legs from concrete footings to the lower part of the ring.
    for s in (-1, 1):
        th = math.radians(-90 + s * 30)
        top = T((0.0, R * math.cos(th), cz + R * math.sin(th)))
        foot = T((0.0, s * (R * math.cos(th) + 0.28 * R), 0.0))
        leg, pad = 0.35 * r, 2.0 * r                  # scale with the ring
        m.cylinder("steel", foot, top, leg, 8)
        m.box("concrete", (foot[0], foot[1], pad / 3), (pad, pad, 2 * pad / 3), yaw)
        cols += [cyl_col(foot, top, leg), box_col((foot[0], foot[1], pad / 3), (pad, pad, 2 * pad / 3), yaw)]
    a, b = T((0.0, -R - r, 0.0)), T((0.0, R + r, 0.0))
    LAYOUT["over"].append(("line", a[0], a[1], b[0], b[1], (0, 110, 255), 4))
    LAYOUT["over"].append(("label", cx + 3, cy - 3, "ring"))
    write_model("fpv_ring", m, {
        "ring_orange": (1.0, 0.40, 0.0), "ring_white": (0.95, 0.95, 0.95),
        "steel": (0.45, 0.47, 0.50), "concrete": (0.62, 0.62, 0.60),
    }, "Fly-through ring for autonomous flight tests: centre (%.0f, %.0f, %.1f) m in the world "
       "frame (x east, y north, z up), axis yaw %.0f deg (0: along x), inner diameter %.1f m, tube "
       "%.2f m thick, orange and white stripes, on two legs." % (cx, cy, cz, math.degrees(yaw), 2 * ri, 2 * r),
        cols)


# ==============================================================================================
# Bushes and rocks over the field (parallax at low altitude)
# ==============================================================================================
def gen_scatter():
    rnd = random.Random(SEED + 50)
    m, cols = Mesh(), []
    trunks = [(x, y) for x, y, _ in LAYOUT["trees"]]

    def free(x, y):
        return is_clear(x, y, 1.0) and all(abs(x - a) > 3 or abs(y - b) > 3 for a, b in trunks)

    n = 0
    for _ in range(30000):
        if n >= 380:
            break
        x, y = rnd.uniform(-300, 300), rnd.uniform(-300, 300)
        if not free(x, y):
            continue
        s = rnd.uniform(0.6, 1.5)
        m.blob(rnd.choice(("bush_a", "bush_b", "bush_c")), (x, y, 0.45 * s),
               (s * rnd.uniform(0.9, 1.3), s * rnd.uniform(0.9, 1.3), 0.7 * s), 6, 4)
        if s > 1.1:
            cols.append(cyl_col((x, y, 0), (x, y, 0.9 * s), 0.6 * s))
        n += 1
    k = 0
    for _ in range(30000):
        if k >= 140:
            break
        x, y = rnd.uniform(-300, 300), rnd.uniform(-300, 300)
        if not free(x, y):
            continue
        s = rnd.uniform(0.3, 1.2)
        m.blob(rnd.choice(("rock_a", "rock_b")), (x, y, 0.1 * s), (s, 0.8 * s, 0.55 * s), 5, 3)
        if s > 0.7:
            cols.append(cyl_col((x, y, 0), (x, y, 0.6 * s), 0.7 * s))
        k += 1
    write_model("fpv_scatter", m, {
        "bush_a": (0.20, 0.38, 0.14), "bush_b": (0.26, 0.42, 0.16), "bush_c": (0.32, 0.40, 0.14),
        "rock_a": (0.50, 0.49, 0.46), "rock_b": (0.42, 0.41, 0.40),
    }, "%d bushes and %d rocks scattered over the open field." % (n, k), cols)


# ==============================================================================================
# CV markers
# ==============================================================================================
def gen_markers():
    td = tex_dir("fpv_markers")
    tex_marker(os.path.join(td, "aruco_4x4_50_id7.png"), cv2.aruco.DICT_4X4_50, 7)
    tex_marker(os.path.join(td, "aruco_4x4_50_id3.png"), cv2.aruco.DICT_4X4_50, 3)
    tex_marker(os.path.join(td, "apriltag_36h11_id1.png"), cv2.aruco.DICT_APRILTAG_36h11, 1)
    m, cols = Mesh(), []
    uv = [(0, 0), (1, 0), (1, 1), (0, 1)]

    def pad(mat, cx, cy, s, z=0.05):
        """Horizontal marker, image top towards north."""
        m.quad(mat, (cx - s / 2, cy - s / 2, z), (cx + s / 2, cy - s / 2, z), (cx + s / 2, cy + s / 2, z),
               (cx - s / 2, cy + s / 2, z), uv=uv)
        m.box("frame", (cx, cy, z / 2 - 0.005), (s + 0.1, s + 0.1, z - 0.01))

    pad("aruco7", -6.0, 0.0, 1.2)                   # precision-landing pad next to the start
    pad("april1", PLAZA[0], PLAZA[1], 2.0)          # large pad on the village plaza
    # Upright board facing south (towards the start), for pose estimation from the FPV camera.
    bx, by, s, zb = -8.0, 14.0, 1.0, 1.0
    m.quad("aruco3", (bx - s / 2, by - 0.03, zb), (bx + s / 2, by - 0.03, zb),
           (bx + s / 2, by - 0.03, zb + s), (bx - s / 2, by - 0.03, zb + s), uv=uv)
    m.box("frame", (bx, by, zb + s / 2), (s + 0.08, 0.04, s + 0.08))
    for sx in (-1, 1):
        m.box("frame", (bx + sx * (s / 2 + 0.02), by + 0.05, zb / 2), (0.06, 0.06, zb))
    cols.append(box_col((bx, by, zb / 2 + s / 2), (s + 0.1, 0.1, zb + s)))
    write_model("fpv_markers", m, {
        "aruco7": (TEX + "aruco_4x4_50_id7.png", (1, 1, 1)),
        "aruco3": (TEX + "aruco_4x4_50_id3.png", (1, 1, 1)),
        "april1": (TEX + "apriltag_36h11_id1.png", (1, 1, 1)),
        "frame": (0.2, 0.2, 0.22),
    }, "Fiducials for CV: ArUco 4x4_50 id 7 pad (1.2 m) by the start, AprilTag 36h11 id 1 pad "
       "(2 m) on the village plaza, upright ArUco 4x4_50 id 3 board (1 m) facing the start.", cols)


# ==============================================================================================
# Distant hills
# ==============================================================================================
def gen_hills():
    rnd = random.Random(SEED + 3)
    nr, na = 22, 120
    radii = [450 + (1800 - 450) * (i / (nr - 1)) ** 1.6 for i in range(nr)]
    waves = [(k, rnd.uniform(0, 2 * math.pi), rnd.uniform(0.3, 1.0) / k ** 0.8) for k in range(2, 14)]

    def height(r, a):
        rise = min(1.0, max(0.0, (r - 450) / 350.0))
        rise = rise * rise * (3 - 2 * rise)
        h = sum(amp * math.sin(k * a + ph + r / (90.0 * k)) for k, ph, amp in waves)
        return rise * (45 + 35 * h)

    def P(i, j):
        a = 2 * math.pi * j / na
        r = radii[i]
        return (r * math.cos(a), r * math.sin(a), max(0.0, height(r, a)))

    m = Mesh()
    for i in range(nr - 1):
        for j in range(na):
            pts = [P(i, j), P(i + 1, j), P(i + 1, j + 1), P(i, j + 1)]   # CCW from above
            m.poly("hills", pts, [(p[0] / 25.0, p[1] / 25.0) for p in pts])
    write_model("fpv_hills", m, {
        "hills": ("../../fpv_ground/materials/textures/grass.jpg", (0.72, 0.85, 0.72)),
    }, "Ring of low hills between 450 m and 1.8 km: a horizon instead of the edge of a plane. "
       "Visual only.")


# ==============================================================================================
# Moving targets
# ==============================================================================================
def rounded_loop(points, radius, step=1.0):
    """Closed polyline through `points` with corners rounded to `radius`, sampled every `step`."""
    out, n = [], len(points)
    for i in range(n):
        p0, p1, p2 = points[i - 1], points[i], points[(i + 1) % n]
        d0 = unit((p1[0] - p0[0], p1[1] - p0[1], 0))
        d1 = unit((p2[0] - p1[0], p2[1] - p1[1], 0))
        a = (p1[0] - d0[0] * radius, p1[1] - d0[1] * radius)
        b = (p1[0] + d1[0] * radius, p1[1] + d1[1] * radius)
        for k in range(9):                                       # quadratic Bezier corner
            t = k / 8.0
            out.append(((1 - t) ** 2 * a[0] + 2 * (1 - t) * t * p1[0] + t * t * b[0],
                        (1 - t) ** 2 * a[1] + 2 * (1 - t) * t * p1[1] + t * t * b[1]))
    dense = []
    for i in range(len(out)):
        a, b = out[i], out[(i + 1) % len(out)]
        seg = math.hypot(b[0] - a[0], b[1] - a[1])
        for k in range(max(1, int(seg / step))):
            t = k / max(1, int(seg / step))
            dense.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
    return dense


def walker_mesh(m):
    """Low-poly pedestrian, 1.75 m, facing local +x."""
    for s in (-1, 1):
        m.box("trousers", (0, s * 0.11, 0.43), (0.16, 0.14, 0.86))
        m.box("jacket", (0, s * 0.27, 1.15), (0.12, 0.1, 0.6))
    m.box("jacket", (0, 0, 1.18), (0.26, 0.44, 0.62))
    m.blob("skin", (0, 0, 1.63), (0.11, 0.1, 0.13), 8, 5)


def tractor_mesh(m):
    """Low-poly farm tractor, facing local +x."""
    m.box("tractor", (0.55, 0, 1.0), (2.0, 1.0, 0.8))                 # bonnet
    m.box("tractor", (-0.7, 0, 1.0), (1.2, 1.3, 0.7))                 # body under the cab
    m.box("glass", (-0.75, 0, 2.05), (1.2, 1.25, 1.3), top_mat="tractor")
    m.cylinder("exhaust", (0.9, 0.3, 1.4), (0.9, 0.3, 2.4), 0.05, 6)
    for s in (-1, 1):
        m.cylinder("tyre", (-0.75, s * 0.65, 0.85), (-0.75, s * 1.1, 0.85), 0.85, 10)
        m.cylinder("tyre", (1.1, s * 0.6, 0.5), (1.1, s * 0.9, 0.5), 0.5, 8)


def gen_movers():
    path_xml = lambda pts: " ".join("%.2f %.2f" % p for p in pts)

    def mover(name, mesh, mats, desc, pts, speed, start):
        LAYOUT["paths"].append((name, pts))
        x, y = pts[0]
        plugin = ('    <plugin filename="PathFollower" name="fpvsim::PathFollower">\n'
                  "      <speed>%.2f</speed>\n      <start>%.3f</start>\n      <z>0</z>\n"
                  "      <path>%s</path>\n    </plugin>\n" % (speed, start, path_xml(pts)))
        write_model(name, mesh, mats, desc, static=False, plugin=plugin, pose=(x, y, 0, 0))

    car_mats = dict(CAR_COLORS, glass=(0.12, 0.16, 0.20), tyre=(0.05, 0.05, 0.05))
    # Cars on the main road: east on the south lane, U-turn, west on the north lane.
    s_lane, n_lane = ROAD_Y - 1.75, ROAD_Y + 1.75
    road_loop = rounded_loop([(-380, s_lane), (380, s_lane), (384, ROAD_Y), (380, n_lane),
                              (-380, n_lane), (-384, ROAD_Y)], 1.7, 2.0)
    for name, paint, speed, start in (("fpv_car_red", "car_red", 12.0, 0.0),
                                      ("fpv_car_blue", "car_blue", 9.0, 0.45)):
        m = Mesh()
        car(m, (0, 0), 0.0, paint)
        mover(name, m, car_mats, "Car driving the main road (%.0f km/h)." % (speed * 3.6),
              road_loop, speed, start)

    # SUV doing figure eights in the field east of the course.
    cx, cy, r = FIGURE8
    eight = [(cx + 2 * r * math.sin(t) / (1 + math.cos(t) ** 2),
              cy + 2 * r * math.sin(t) * math.cos(t) / (1 + math.cos(t) ** 2))
             for t in (2 * math.pi * k / 160 for k in range(160))]
    m = Mesh()
    car(m, (0, 0), 0.0, "car_black", "suv")          # dark: stands out against grass
    mover("fpv_suv", m, car_mats, "SUV driving figure eights in the field.", eight, 7.0, 0.0)

    # Pedestrian walking around the parking lot.
    px0, px1, py0, py1 = PARKING
    walk = rounded_loop([(px0 - 2, py0 - 2), (px1 + 2, py0 - 2), (px1 + 2, py1 + 1.5),
                         (px0 - 2, py1 + 1.5)], 1.5, 0.5)
    m = Mesh()
    walker_mesh(m)
    mover("fpv_walker", m, {"trousers": (0.15, 0.18, 0.30), "jacket": (0.85, 0.35, 0.10),
                            "skin": (0.85, 0.65, 0.50)},
          "Pedestrian walking around the parking lot.", walk, 1.4, 0.0)

    # Tractor working round the ploughed field, on the farm tracks.
    m = Mesh()
    tractor_mesh(m)
    mover("fpv_tractor", m, {"tractor": (0.15, 0.45, 0.15), "glass": (0.12, 0.16, 0.20),
                             "tyre": (0.05, 0.05, 0.05), "exhaust": (0.2, 0.2, 0.2)},
          "Tractor driving round the ploughed field (13 km/h).",
          rounded_loop([(-150, -130), (-150, -197), (-98, -197), (-98, -130)], 4.0, 1.0), 3.5, 0.0)

    # Delivery van up and down the village street, keeping right.
    m = Mesh()
    car(m, (0, 0), 0.0, "car_white", "van")
    xw, xe = STREET_X - 1.5, STREET_X + 1.5
    mover("fpv_van", m, car_mats, "Delivery van driving up and down the village street (22 km/h).",
          rounded_loop([(xw, -32), (xw, -163), (xe, -163), (xe, -32)], 1.4, 1.0), 6.0, 0.3)

    # Second pedestrian strolling round the AprilTag pad on the plaza.
    m = Mesh()
    walker_mesh(m)
    px, py = PLAZA
    mover("fpv_walker2", m, {"trousers": (0.25, 0.22, 0.20), "jacket": (0.15, 0.50, 0.25),
                             "skin": (0.80, 0.60, 0.45)},
          "Pedestrian walking round the village plaza.",
          [(px + 4.5 * math.cos(-2 * math.pi * k / 40), py + 4.5 * math.sin(-2 * math.pi * k / 40))
           for k in range(40)], 1.2, 0.0)


# ==============================================================================================
# Top-down map (docs/img/world_map.png)
# ==============================================================================================
LAYOUT = {"trees": [], "buildings": [], "parked": [], "paths": [], "tower": None, "power": None,
          "under": [], "over": []}    # under/over: extra map shapes drawn below/above buildings


def gen_map(path, half=230.0, px_per_m=2.6):
    size = int(2 * half * px_per_m)

    def P(x, y):
        return (int(round((x + half) * px_per_m)), int(round((half - y) * px_per_m)))

    def rect(cx, cy, w, h, yaw, color, thick=-1):
        c, s = math.cos(yaw), math.sin(yaw)
        pts = [(cx + c * dx - s * dy, cy + s * dx + c * dy)
               for dx, dy in ((-w / 2, -h / 2), (w / 2, -h / 2), (w / 2, h / 2), (-w / 2, h / 2))]
        cv2.polylines(img, [np.array([P(*p) for p in pts], np.int32)], True, color, 1, cv2.LINE_AA) \
            if thick > 0 else cv2.fillPoly(img, [np.array([P(*p) for p in pts], np.int32)], color, cv2.LINE_AA)

    def shapes(layer):
        for sh in LAYOUT[layer]:
            kind = sh[0]
            if kind == "rect":
                rect(*sh[1:])
            elif kind == "circle":
                cv2.circle(img, P(sh[1], sh[2]), max(2, int(sh[3] * px_per_m)), sh[4], -1, cv2.LINE_AA)
            elif kind == "ellipse":
                cv2.ellipse(img, P(sh[1], sh[2]), (int(sh[3] * px_per_m), int(sh[4] * px_per_m)), 0, 0, 360,
                            sh[5], -1, cv2.LINE_AA)
            elif kind == "line":
                cv2.line(img, P(sh[1], sh[2]), P(sh[3], sh[4]), sh[5], sh[6], cv2.LINE_AA)
            elif kind == "label":
                cv2.putText(img, sh[3], P(sh[1], sh[2]), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1,
                            cv2.LINE_AA)
            elif kind == "tower":
                c = P(sh[1], sh[2])
                cv2.drawMarker(img, c, (40, 40, 230), cv2.MARKER_TRIANGLE_UP, 12, 2)
                cv2.putText(img, "radio tower", (c[0] + 10, c[1] + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                            (255, 255, 255), 1, cv2.LINE_AA)

    img = np.full((size, size, 3), (95, 150, 105), np.uint8)
    shapes("under")
    road = (90, 90, 90)
    rect(0, ROAD_Y, 2 * half + 20, ROAD_W, 0, road)
    rect(STREET_X, (ROAD_Y + STREET_Y1) / 2, STREET_W, ROAD_Y - STREET_Y1, 0, road)
    rect(40, (PARKING[3] + ROAD_Y) / 2, 6, ROAD_Y - PARKING[3], 0, road)
    rect((PARKING[0] + PARKING[1]) / 2, (PARKING[2] + PARKING[3]) / 2,
         PARKING[1] - PARKING[0], PARKING[3] - PARKING[2], 0, (110, 110, 110))
    for x, y, w, h in LAYOUT["parked"]:
        rect(x, y, w, h, 0, (200, 200, 230))
    if LAYOUT["power"]:
        x0, x1, py, xs = LAYOUT["power"]
        cv2.line(img, P(x0, py), P(x1, py), (30, 30, 30), 1, cv2.LINE_AA)
        for x in xs:
            cv2.circle(img, P(x, py), 2, (30, 30, 30), -1)
    for x, y, d, w, yaw in LAYOUT["buildings"]:
        rect(x, y, d, w, yaw, (70, 90, 170))
    shapes("over")
    if LAYOUT["tower"]:
        x, y, r = LAYOUT["tower"]
        cv2.circle(img, P(x, y), int(r * px_per_m), (200, 180, 150), -1, cv2.LINE_AA)
    for x, y, kind in LAYOUT["trees"]:
        cv2.circle(img, P(x, y), 4 if kind == "leafy" else 3,
                   (40, 110, 50) if kind == "leafy" else (40, 80, 30), -1, cv2.LINE_AA)
    colors = {"fpv_car_red": (40, 40, 220), "fpv_car_blue": (220, 90, 40), "fpv_suv": (20, 20, 20),
              "fpv_walker": (0, 140, 255), "fpv_walker2": (0, 140, 255), "fpv_tractor": (30, 120, 30),
              "fpv_van": (240, 240, 240)}
    for name, pts in LAYOUT["paths"]:
        if name == "fpv_car_blue":
            continue                                     # same road loop as the red car
        cv2.polylines(img, [np.array([P(*p) for p in pts], np.int32)], True, colors[name], 1, cv2.LINE_AA)
    for k, (x, y, hdg, kind) in enumerate(GATES):
        a = math.radians(hdg + 90)
        w = 3.2 if kind == "hurdle" else GATE_W + 2 * BAR
        p0 = P(x + math.cos(a) * w, y + math.sin(a) * w)
        p1 = P(x - math.cos(a) * w, y - math.sin(a) * w)
        cv2.line(img, p0, p1, (0, 110, 255), 3, cv2.LINE_AA)
        cv2.putText(img, str(k + 1), (P(x, y)[0] + 6, P(x, y)[1] - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (255, 255, 255), 1, cv2.LINE_AA)
    for x, y in FLAGS:
        cv2.circle(img, P(x, y), 2, (0, 0, 230), -1)
    for x, y, label, dx in ((-6, 0, "ArUco 7", -62), (-8, 14, "ArUco 3", 6),
                            (PLAZA[0], PLAZA[1], "AprilTag 1", 6)):   # dx: label offset, px
        cv2.rectangle(img, (P(x, y)[0] - 3, P(x, y)[1] - 3), (P(x, y)[0] + 3, P(x, y)[1] + 3), (255, 255, 255), -1)
        cv2.putText(img, label, (P(x, y)[0] + dx, P(x, y)[1] + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                    (255, 255, 255), 1, cv2.LINE_AA)
    cv2.drawMarker(img, P(0, 0), (255, 255, 255), cv2.MARKER_TRIANGLE_UP, 14, 2)
    cv2.putText(img, "start", (P(0, 0)[0] - 18, P(0, 0)[1] + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                (255, 255, 255), 1, cv2.LINE_AA)
    # North arrow (bottom right: the industrial yard fills the top right), scale bar, legend.
    cv2.arrowedLine(img, (size - 40, size - 30), (size - 40, size - 80), (255, 255, 255), 2, cv2.LINE_AA,
                    tipLength=0.3)
    cv2.putText(img, "N", (size - 47, size - 90), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
    sb = int(100 * px_per_m)
    cv2.line(img, (20, size - 25), (20 + sb, size - 25), (255, 255, 255), 3)
    cv2.putText(img, "100 m", (20, size - 35), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
    legend = [((0, 110, 255), "race gates 1-8, flags"), ((40, 80, 30), "trees"),
              ((70, 90, 170), "buildings"), ((90, 90, 90), "roads, parking"),
              ((30, 30, 30), "power line"), ((40, 40, 220), "cars' road loop"),
              ((20, 20, 20), "SUV figure eight"), ((0, 140, 255), "pedestrians"),
              ((70, 190, 225), "farm fields, tracks"), ((30, 120, 30), "tractor"),
              ((240, 240, 240), "delivery van"), ((170, 120, 60), "pond"),
              ((150, 150, 150), "bando, industrial yard"), ((30, 110, 225), "containers, crane")]
    box = img[0:20 * len(legend) + 14, 0:240]
    box[:] = (box * 0.45).astype(np.uint8)                   # darken behind the legend
    for i, (col, label) in enumerate(legend):
        y = 20 + 20 * i
        cv2.rectangle(img, (12, y - 9), (26, y + 3), col, -1)
        cv2.putText(img, label, (34, y + 2), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    cv2.imwrite(path, img)
    print("  map: %s" % path)


# ==============================================================================================
def main():
    print("generating models in", MODELS)
    gen_ground_mesh()
    gen_course()
    gen_forest()
    gen_village()
    gen_roads()
    gen_markers()
    gen_hills()
    gen_farm()
    gen_bando()
    gen_industry()
    gen_tower()
    gen_ring()
    gen_scatter()
    gen_movers()
    gen_map(os.path.join(ROOT, "docs", "img", "world_map.png"))


if __name__ == "__main__":
    main()
