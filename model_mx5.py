#!/usr/bin/env python3
"""Mazda MX-5 RF - modele 3D parametrique par loft de sections, export STL (mm)."""
import math
import struct
import numpy as np

L = 150.0                      # longueur hors tout (mm)
S = L / 3915.0                 # echelle reelle (MX-5 = 3915 mm) ~ 1/26
WHEELBASE = 2310.0 * S         # 88.5
FRONT_AXLE = 765.0 * S         # 29.3
REAR_AXLE = FRONT_AXLE + WHEELBASE
WHEEL_R = 12.0
TIRE_HALF = 1.7
RIM_R = 8.8
RIM_HALF = 1.95
ARCH_R = 15.5
BODY_W = 33.25                 # demi-largeur max
FLOOR_Y = BODY_W - 10.0        # plancher plat jusqu'ici

def interp(pts, x):
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    return float(np.interp(x, xs, ys))

HALF_W = [(0,27.0),(8,30.0),(20,32.5),(35,33.2),(60,33.25),(100,33.25),(125,32.5),(140,31.0),(150,28.5)]
Z_SH   = [(0,15.0),(10,19.0),(25,24.0),(45,27.5),(60,29.0),(75,29.5),(100,29.5),(120,30.5),(140,30.5),(150,28.0)]
Z_TOP  = [(0,16.0),(10,20.5),(25,25.5),(45,29.0),(55,31.5),(62,38.5),(70,45.5),(76,46.5),(84,46.2),
          (94,43.0),(102,39.5),(112,36.5),(122,35.0),(134,34.8),(146,33.5),(150,31.0)]
Z_FLR  = [(0,9.0),(25,7.0),(40,6.0),(110,6.0),(135,7.5),(150,10.0)]
K_TOP  = [(0,0.08),(45,0.08),(55,0.12),(60,0.50),(88,0.50),(96,0.22),(105,0.08),(150,0.08)]

def arch_z(x, axle):
    dx = x - axle
    if abs(dx) >= ARCH_R:
        return None
    return WHEEL_R + math.sqrt(ARCH_R**2 - dx*dx)

def section(x, n_top=12):
    """Retourne la boucle fermee de la section (y,z) a la station x, orientee CCW vue de -x."""
    W = interp(HALF_W, x)
    zsh = interp(Z_SH, x)
    ztop = interp(Z_TOP, x)
    zflr = interp(Z_FLR, x)
    k = interp(K_TOP, x)
    za = None
    for axle in (FRONT_AXLE, REAR_AXLE):
        a = arch_z(x, axle)
        if a is not None:
            za = a if za is None else max(za, a)
    zside_bot = zflr if za is None else max(zflr, za)

    right = [(0.0, zflr), (FLOOR_Y, zflr)]
    if zside_bot > zflr + 1e-6:
        right.append((W, zside_bot))
    right.append((W, zsh))
    for i in range(1, n_top + 1):
        s = i / n_top
        y = W * (1.0 - k * s ** 3)
        z = zsh + (ztop - zsh) * (s ** 1.15)
        right.append((y, z))
    loop = right + [(-y, z) for (y, z) in reversed(right[1:-1])]
    return loop

NX = 160
xs = [L * i / (NX - 1) for i in range(NX)]
rings = [section(x) for x in xs]
NP = len(rings[0])

tris = []
for i in range(NX - 1):
    r0, r1 = rings[i], rings[i + 1]
    x0, x1 = xs[i], xs[i + 1]
    for j in range(NP):
        j2 = (j + 1) % NP
        a, b = r0[j], r0[j2]
        c, d = r1[j], r1[j2]
        tris.append(((x0, *a), (x0, *b), (x1, *d)))
        tris.append(((x0, *a), (x1, *d), (x1, *c)))

def ring_centroid(r):
    return (sum(p[0] for p in r) / len(r), sum(p[1] for p in r) / len(r))

def add_fan(ring, x, center_sign):
    cx, cy = ring_centroid(ring)
    n = len(ring)
    for j in range(n):
        j2 = (j + 1) % n
        if center_sign > 0:
            tris.append(((x, cx, cy), (x, *ring[j]), (x, *ring[j2])))
        else:
            tris.append(((x, cx, cy), (x, *ring[j2]), (x, *ring[j])))

add_fan(rings[0], xs[0], -1)           # capot avant (normale -x)
add_fan(rings[-1], xs[-1], +1)         # arriere

def add_cylinder(cx, cy, cz, r, half, axis='y', nseg=48):
    base = len(tris)
    ang = [2 * math.pi * i / nseg for i in range(nseg)]
    if axis == 'y':
        r0 = [(cx + r * math.cos(a), cz + r * math.sin(a)) for a in ang]
        y0, y1 = cy - half, cy + half
        for i in range(nseg):
            i2 = (i + 1) % nseg
            x_a, z_a = r0[i]
            x_b, z_b = r0[i2]
            tris.append(((x_a, y0, z_a), (x_b, y0, z_b), (x_b, y1, z_b)))
            tris.append(((x_a, y0, z_a), (x_b, y1, z_b), (x_a, y1, z_a)))
        for y, sgn in ((y0, -1), (y1, +1)):
            for i in range(nseg):
                i2 = (i + 1) % nseg
                x_a, z_a = r0[i]
                x_b, z_b = r0[i2]
                if sgn < 0:
                    tris.append(((cx, y, cz), (x_b, y, z_b), (x_a, y, z_a)))
                else:
                    tris.append(((cx, y, cz), (x_a, y, z_a), (x_b, y, z_b)))

for axle in (FRONT_AXLE, REAR_AXLE):
    for side in (+1, -1):
        cy = side * (BODY_W - 2.0)
        add_cylinder(axle, cy, WHEEL_R, WHEEL_R, TIRE_HALF)
        add_cylinder(axle, cy, WHEEL_R, RIM_R, RIM_HALF)

def add_box(x0, x1, y0, y1, z0, z1):
    v = [(x, y, z) for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)]
    v = [v[0], v[1], v[3], v[2], v[4], v[5], v[7], v[6]]  # ordre: -y face puis +y
    quads = [(0,1,3,2),(7,6,4,5),(0,2,6,4),(1,5,7,3),(0,4,5,1),(2,3,7,6)]
    for q in quads:
        a, b, c, d = (v[i] for i in q)
        tris.append((a, b, c))
        tris.append((a, c, d))

for side in (+1, -1):
    add_box(51.0, 57.0, side * 32.8, side * 35.3, 28.5, 31.8)

V = np.array([p for t in tris for p in t], dtype=np.float64).reshape(-1, 3)
print("triangles:", len(tris))
print("bbox min:", V.min(axis=0).round(2), "max:", V.max(axis=0).round(2))

def normal(a, b, c):
    u = np.array(b) - np.array(a)
    w = np.array(c) - np.array(a)
    n = np.cross(u, w)
    ln = np.linalg.norm(n)
    return n / ln if ln > 1e-12 else np.array([0.0, 0.0, 0.0])

# verif etancheite : chaque arete doit etre partagee par exactement 2 triangles
from collections import Counter
edges = Counter()
for a, b, c in tris:
    pts = [a, b, c]
    for i in range(3):
        e = tuple(sorted([pts[i], pts[(i + 1) % 3]]))
        edges[e] += 1
bad = {e: n for e, n in edges.items() if n != 2}
print("aretes non-manifold:", len(bad))

vol = 0.0
for a, b, c in tris:
    a, b, c = np.array(a), np.array(b), np.array(c)
    vol += np.dot(a, np.cross(b, c)) / 6.0
print("volume cm3:", abs(vol) / 1000.0)

out = "/workspace/mazda_mx5_rf_150mm.stl"
with open(out, "wb") as f:
    f.write(b"\0" * 80)
    f.write(struct.pack("<I", len(tris)))
    for a, b, c in tris:
        n = normal(a, b, c)
        f.write(struct.pack("<3f", *n))
        for p in (a, b, c):
            f.write(struct.pack("<3f", *p))
        f.write(struct.pack("<H", 0))
print("STL ecrit:", out)
