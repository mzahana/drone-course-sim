#!/usr/bin/env python3
"""Generate the desert scenery: sand, a two-lane road, dunes and roadside props.

This is the scenery for worlds/desert_world.sdf, the demonstration world: a
pickup on a desert road, which is what the capstone looks like at speed. The
course labs do not need it; course_world is still the world they are scored in.

Everything here is generated, nothing is downloaded, so every asset is ours to
ship. Run it once after changing a number below:

    python3 make_desert.py

Geometry, all in the world frame (x east, y north, z up, metres):

  * The road is a stadium: two straights along y joined by two half circles.
    The car drives it clockwise in the inner (right-hand) lane. The driving
    line's west straight is x = 15, which is where course_world parks the car,
    so the car spawns on the road exactly where it always has.
  * The ground the vehicles touch is still the flat plane at z = 0 (the
    collision in model.sdf). The dunes are visual only, and they are flat
    everywhere near the road and the take-off pad, so nothing ever flies into
    or drives over a dune it cannot see. The target locator assumes flat
    ground at z = 0, and near the road that is exactly true.

road_route_node.py drives this road: its default parameters are the LANE_*
numbers below. Change one, change both.
"""
import math
import os

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
TEX = os.path.join(HERE, "materials", "textures")
MESH = os.path.join(HERE, "meshes")

# The driving line (centre of the inner lane). road_route_node.py uses these.
LANE_X0 = 15.0         # west straight, m
LANE_R = 150.0         # turn radius, m: 60 km/h is 1.9 m/s^2 of lateral accel
LANE_L = 500.0         # straight length, m; straights run y = -L/2 .. +L/2
LANE_W = 3.6           # lane width, m

ROAD_HALF = LANE_W     # two lanes: the road is 2 x LANE_W wide
SHOULDER = 1.2         # gravel either side, m
ROAD_R = LANE_R + LANE_W / 2.0     # road centreline radius (outer lane is oncoming)
CX = LANE_X0 + LANE_R              # x of both turn centres
DASH_PERIOD = 12.0     # centre line: 4 m dash, 8 m gap; also the road texture tile

SAND_TILE = 16.0       # metres of sand per texture tile
FIELD = 4000.0         # ground mesh extent, m
CELL = 25.0           # ground mesh cell, m
SEED = 11


# ------------------------------------------------------------------ textures
def seamless_noise(shape, sigma, rng):
    """Gaussian-filtered white noise that wraps at the edges (see course_ground)."""
    n = rng.standard_normal(shape)
    fy = np.fft.fftfreq(shape[0])[:, None]
    fx = np.fft.fftfreq(shape[1])[None, :]
    k = np.exp(-2.0 * (np.pi * sigma) ** 2 * (fx ** 2 + fy ** 2))
    out = np.real(np.fft.ifft2(np.fft.fft2(n) * k))
    return (out - out.mean()) / (out.std() + 1e-9)


def save_srgb(rgb, path, quality=90):
    img = np.clip(rgb, 0.0, 1.0)
    img = np.where(img <= 0.0031308, img * 12.92, 1.055 * np.power(img, 1 / 2.4) - 0.055)
    Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8)).save(path, quality=quality)


def sand_texture(rng, px=2048):
    fine = seamless_noise((px, px), 1.0, rng)       # grains
    mid = seamless_noise((px, px), 18.0, rng)       # patches
    coarse = seamless_noise((px, px), 90.0, rng)    # broad colour drift
    # Wind ripples: about 12 cm apart, wavy, with a sharp crest and a long
    # slope. The phase is warped by noise so they do not read as stripes.
    # 128 ripples per tile keeps the pattern exactly periodic, so it tiles.
    y = np.arange(px)[:, None] / px * np.ones((1, px))
    warp = seamless_noise((px, px), 60.0, rng)
    ph = (128 * y + 1.5 * warp) % 1.0
    ripple = np.where(ph < 0.75, ph / 0.75, (1.0 - ph) / 0.25) - 0.5
    light = np.array([0.62, 0.45, 0.27])
    dark = np.array([0.47, 0.32, 0.18])
    t = np.clip(0.5 + 0.18 * coarse + 0.10 * mid, 0, 1)[..., None]
    rgb = dark * (1 - t) + light * t
    rgb = rgb * (1.0 + 0.10 * fine[..., None] + 0.10 * ripple[..., None])
    save_srgb(rgb, os.path.join(TEX, "sand.jpg"))


def road_texture(rng):
    """One DASH_PERIOD of road, across the full width including shoulders.

    u runs across the road (0 = outer shoulder edge, 1 = inner), v along it.
    """
    width = 2 * ROAD_HALF + 2 * SHOULDER
    nu, nv = 512, int(512 * DASH_PERIOD / width) // 4 * 4
    mpp_u, mpp_v = width / nu, DASH_PERIOD / nv
    fine = seamless_noise((nv, nu), 0.8, rng)
    blot = seamless_noise((nv, nu), 25.0, rng)
    across = (np.arange(nu) + 0.5) * mpp_u - width / 2.0     # m from centreline
    along = (np.arange(nv) + 0.5) * mpp_v
    A = np.abs(across)[None, :] * np.ones((nv, 1))
    V = along[:, None] * np.ones((1, nu))

    asphalt = np.array([0.075, 0.075, 0.08]) * (1 + 0.25 * fine[..., None] + 0.12 * blot[..., None])
    # Worn wheel tracks: slightly lighter, polished, where the tyres run.
    for c in (0.95, LANE_W - 0.95):
        asphalt = asphalt * (1 + 0.18 * np.exp(-((A - c) / 0.35) ** 2))[..., None]
    gravel = np.array([0.40, 0.31, 0.21]) * (1 + 0.30 * fine[..., None] + 0.15 * blot[..., None])
    rgb = np.where((A > ROAD_HALF)[..., None], gravel, asphalt)

    white = np.array([0.80, 0.80, 0.78]) * (1 + 0.05 * fine[..., None])
    yellow = np.array([0.80, 0.55, 0.06]) * (1 + 0.05 * fine[..., None])
    edge = (A > ROAD_HALF - 0.35) & (A < ROAD_HALF - 0.20)      # 15 cm solid edge lines
    centre = (A < 0.075) & (V < 4.0)                             # 15 cm dashed centre
    rgb = np.where(edge[..., None], white, rgb)
    rgb = np.where(centre[..., None], yellow, rgb)
    save_srgb(rgb, os.path.join(TEX, "road.jpg"))
    return width


# ------------------------------------------------------------------ geometry
def stadium(radius, step):
    """Points, unit tangents and arc length round a stadium of the given
    radius about the turn centres, clockwise from the west straight's south end."""
    pts, tan = [], []
    h = LANE_L / 2.0
    x_w, x_e = CX - radius, CX + radius
    n = int(LANE_L / step)
    for i in range(n):                               # west straight, going north
        pts.append((x_w, -h + i * LANE_L / n)); tan.append((0.0, 1.0))
    n = int(math.pi * radius / step)
    for i in range(n):                               # north turn, clockwise
        a = math.pi - i * math.pi / n
        pts.append((CX + radius * math.cos(a), h + radius * math.sin(a)))
        tan.append((math.sin(a), -math.cos(a)))
    n = int(LANE_L / step)
    for i in range(n):                               # east straight, going south
        pts.append((x_e, h - i * LANE_L / n)); tan.append((0.0, -1.0))
    n = int(math.pi * radius / step)
    for i in range(n):                               # south turn
        a = -i * math.pi / n
        pts.append((CX + radius * math.cos(a), -h + radius * math.sin(a)))
        tan.append((math.sin(a), -math.cos(a)))
    pts, tan = np.array(pts), np.array(tan)
    seg = np.linalg.norm(np.diff(np.vstack([pts, pts[:1]]), axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    return pts, tan, s


def dist_to_road(x, y):
    """Distance from (x, y) to the road centreline (vectorised)."""
    yc = np.clip(y, -LANE_L / 2.0, LANE_L / 2.0)
    return np.abs(np.hypot(x - CX, y - yc) - ROAD_R)


def write_road(width):
    pts, tan, s = stadium(ROAD_R, 2.0)
    s_total = s[-1]
    # Stretch v so a whole number of dash periods fits exactly round the lap:
    # otherwise the dashes jump where the loop closes.
    period = s_total / round(s_total / DASH_PERIOD)
    hw = width / 2.0
    with open(os.path.join(MESH, "road.obj"), "w") as f:
        f.write("# generated by make_desert.py -- do not edit by hand\n")
        f.write("mtllib road.mtl\no road\n")
        for (x, y), (tx, ty) in zip(pts, tan):
            nx, ny = ty, -tx          # right of travel = towards the infield
            # left (outer) edge first, so u = 0 is the outer shoulder
            f.write(f"v {x - hw * nx:.3f} {y - hw * ny:.3f} 0.03\n")
            f.write(f"v {x + hw * nx:.3f} {y + hw * ny:.3f} 0.03\n")
        for v in list(s[:-1]) + [s_total]:
            f.write(f"vt 0 {v / period:.4f}\nvt 1 {v / period:.4f}\n")
        f.write("vn 0 0 1\nusemtl road\n")
        n = len(pts)
        for i in range(n):
            j = (i + 1) % n
            a, b = 2 * i + 1, 2 * i + 2                # vertices of section i
            c, d = 2 * j + 1, 2 * j + 2
            ta, tb = 2 * i + 1, 2 * i + 2                # uv of section i
            tc, td = 2 * (i + 1) + 1, 2 * (i + 1) + 2   # uv of the next (last one: s_total)
            f.write(f"f {a}/{ta}/1 {b}/{tb}/1 {d}/{td}/1 {c}/{tc}/1\n")
    with open(os.path.join(MESH, "road.mtl"), "w") as f:
        f.write("newmtl road\nKd 1 1 1\nmap_Kd ../materials/textures/road.jpg\n")
    return s_total


def dune_height(x, y, rng_field):
    """Visual dunes: zero within FLAT of the road or the pad, rising beyond."""
    d = np.minimum(dist_to_road(x, y), np.hypot(x, y))
    inside = (np.abs(y) < LANE_L / 2.0) & (np.abs(x - CX) < ROAD_R)
    ramp = np.clip((d - 60.0) / 140.0, 0.0, 1.0)
    ramp = ramp * ramp * (3 - 2 * ramp)               # smoothstep, so no kink
    # Crescent ridges: a sawtooth across the wind (long windward slope, steep
    # lee face), wandering with low-frequency noise so no two are alike.
    n1, n2 = rng_field
    proj = (0.8 * x + 0.6 * y) / 160.0 + 0.8 * n1
    ph = proj % 1.0
    ridge = np.where(ph < 0.8, ph / 0.8, (1.0 - ph) / 0.2)
    h = (14.0 * ridge ** 1.5 + 8.0 * (n2 + 1.0)) * ramp
    h = np.where(inside, 0.15 * h, h)                 # low hummocks in the infield
    return h


def write_ground():
    n = int(FIELD / CELL) + 1
    g = np.linspace(-FIELD / 2.0, FIELD / 2.0, n) + CX
    X, Y = np.meshgrid(g, g)
    rng = np.random.default_rng(SEED + 1)
    # Smooth noise on the grid itself (one sample per cell is plenty at 20 m).
    n1 = seamless_noise((n, n), 4.0, rng)
    n2 = seamless_noise((n, n), 2.5, rng)
    Z = dune_height(X, Y, (n1, n2))
    # Vertex normals by central differences.
    gy, gx = np.gradient(Z, CELL)
    N = np.dstack([-gx, -gy, np.ones_like(Z)])
    N /= np.linalg.norm(N, axis=2, keepdims=True)
    with open(os.path.join(MESH, "ground.obj"), "w") as f:
        f.write("# generated by make_desert.py -- do not edit by hand\n")
        f.write("mtllib ground.mtl\no ground\n")
        for x, y, z in zip(X.ravel(), Y.ravel(), Z.ravel()):
            f.write(f"v {x:.1f} {y:.1f} {z:.2f}\n")
        for x, y in zip(X.ravel(), Y.ravel()):
            f.write(f"vt {x / SAND_TILE:.3f} {y / SAND_TILE:.3f}\n")
        for nx, ny, nz in N.reshape(-1, 3):
            f.write(f"vn {nx:.3f} {ny:.3f} {nz:.3f}\n")
        f.write("usemtl sand\n")
        for r in range(n - 1):
            for c in range(n - 1):
                a = r * n + c + 1
                b, cc, d = a + 1, a + n + 1, a + n
                f.write(f"f {a}/{a}/{a} {b}/{b}/{b} {cc}/{cc}/{cc} {d}/{d}/{d}\n")
    with open(os.path.join(MESH, "ground.mtl"), "w") as f:
        f.write("newmtl sand\nKd 1 1 1\nmap_Kd ../materials/textures/sand.jpg\n")
    return float(Z.max())


def boulder(rng, centre, size):
    """A low-poly boulder: an icosahedron, subdivided once, with its
    vertices pushed in and out, squashed and sunk a little into the sand."""
    t = (1 + 5 ** 0.5) / 2
    v = [(-1, t, 0), (1, t, 0), (-1, -t, 0), (1, -t, 0), (0, -1, t), (0, 1, t),
         (0, -1, -t), (0, 1, -t), (t, 0, -1), (t, 0, 1), (-t, 0, -1), (-t, 0, 1)]
    f = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9),
         (5, 11, 4), (11, 10, 2), (10, 7, 6), (7, 1, 8), (3, 9, 4), (3, 4, 2),
         (3, 2, 6), (3, 6, 8), (3, 8, 9), (4, 9, 5), (2, 4, 11), (6, 2, 10),
         (8, 6, 7), (9, 8, 1)]
    v = [np.array(p, float) / np.linalg.norm(p) for p in v]
    mid = {}
    faces = []
    for a, b, c in f:
        m = []
        for i, j in ((a, b), (b, c), (c, a)):
            key = (min(i, j), max(i, j))
            if key not in mid:
                p = v[i] + v[j]
                v.append(p / np.linalg.norm(p))
                mid[key] = len(v) - 1
            m.append(mid[key])
        faces += [(a, m[0], m[2]), (b, m[1], m[0]), (c, m[2], m[1]), (m[0], m[1], m[2])]
    P = np.array(v) * (1 + 0.22 * rng.standard_normal((len(v), 1)))
    P *= np.array([1.0, rng.uniform(0.6, 1.0), rng.uniform(0.45, 0.75)]) * size
    yaw = rng.uniform(0, 2 * np.pi)
    R = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
    P = P @ R.T + np.array([centre[0], centre[1], -0.25 * size])
    return P, faces


def post(x, y, h=1.0, w=0.1):
    """A roadside marker post: a thin box, base at ground level."""
    P = np.array([(x + dx, y + dy, z) for z in (0.0, h) for dx, dy in
                  ((-w / 2, -w / 2), (w / 2, -w / 2), (w / 2, w / 2), (-w / 2, w / 2))])
    faces = [(0, 1, 5), (0, 5, 4), (1, 2, 6), (1, 6, 5), (2, 3, 7), (2, 7, 6),
             (3, 0, 4), (3, 4, 7), (4, 5, 6), (4, 6, 7)]
    return P, faces


def write_props(rng):
    """Boulders and shrubs scattered off the road, and marker posts beside it.

    The posts are not decoration: one every 50 m on both sides is a known
    spacing, so ground speed can be read off a video frame, the same job the
    mowing stripes do in course_world.
    """
    groups = {"rock": [], "shrub": [], "post": []}
    n = 0
    while n < 260:
        x = CX + rng.uniform(-700, 700)
        y = rng.uniform(-900, 900)
        d = float(dist_to_road(np.array(x), np.array(y)))
        if d < ROAD_HALF + SHOULDER + 6.0 or math.hypot(x, y) < 25.0 or d > 300:
            continue
        if rng.uniform() < 0.55:
            groups["rock"].append(boulder(rng, (x, y), rng.uniform(0.4, 2.8)))
        else:          # a shrub: a small, flat, rounded clump
            groups["shrub"].append(boulder(rng, (x, y), rng.uniform(0.4, 1.0)))
        n += 1
    pts, tan, s = stadium(ROAD_R, 1.0)
    off = ROAD_HALF + SHOULDER + 0.6
    for k in range(0, len(pts), 50):
        (x, y), (tx, ty) = pts[k], tan[k]
        for side in (-1, 1):
            groups["post"].append(post(x + side * off * ty, y - side * off * tx))

    # One mesh per kind: Gazebo ignores OBJ material colours, so each gets
    # its own visual and its colour in model.sdf.
    for kind, items in groups.items():
        with open(os.path.join(MESH, f"{kind}s.obj"), "w") as f:
            f.write("# generated by make_desert.py -- do not edit by hand\n")
            f.write(f"o {kind}s\n")
            # Flat shading: one normal per face. Without normals the
            # renderer lights nothing and every prop comes out white.
            base, nbase = 1, 1
            for P, faces in items:
                for p in P:
                    f.write(f"v {p[0]:.3f} {p[1]:.3f} {p[2]:.3f}\n")
                for a, b, c in faces:
                    n = np.cross(P[b] - P[a], P[c] - P[a])
                    n = n / (np.linalg.norm(n) + 1e-12)
                    f.write(f"vn {n[0]:.3f} {n[1]:.3f} {n[2]:.3f}\n")
                for k, (a, b, c) in enumerate(faces):
                    m = nbase + k
                    f.write(f"f {a + base}//{m} {b + base}//{m} {c + base}//{m}\n")
                base += len(P)
                nbase += len(faces)
    return {k: len(v) for k, v in groups.items()}


def main():
    os.makedirs(TEX, exist_ok=True)
    os.makedirs(MESH, exist_ok=True)
    rng = np.random.default_rng(SEED)
    sand_texture(rng)
    width = road_texture(rng)
    lap = write_road(width)
    zmax = write_ground()
    counts = write_props(rng)
    lane_lap = 2 * LANE_L + 2 * math.pi * LANE_R
    print(f"road {width:.1f} m wide, centreline lap {lap:.0f} m; driving line lap "
          f"{lane_lap:.0f} m ({lane_lap / 16.67:.0f} s at 60 km/h); dunes up to "
          f"{zmax:.0f} m; props {counts}")


if __name__ == "__main__":
    main()
