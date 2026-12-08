#!/usr/bin/env python3
"""Generate the desert scenery: sand, two roads, dunes and roadside props.

This is the scenery of the course world (worlds/course_world.sdf). Everything
here is generated, nothing is downloaded, so every asset is ours to ship. Run it
after changing a number below:

    python3 make_desert.py

It writes the meshes and textures of this model, and the two lane paths the
route driver follows (ros2_ws/src/drone_course_sim/config/road_*.csv), so the
road on screen and the road the car drives cannot disagree.

Geometry, all in the world frame (x east, y north, z up, metres). Both roads
are two-lane, and the car drives clockwise in the inner (right-hand) lane. Each
lane is a rounded rectangle whose west side is x = 15, which is where the car
has always been parked, 15 m ahead of the take-off pad.

  * The CIRCUIT is the course road: 50 m by 110 m, 15 m corners, about 300 m a
    lap. The scored tiers drive it. It stays within 80 m of the pad, inside
    the follower's 100 m geofence, with a stop line on each short side.
  * The HIGHWAY is the demonstration road: 500 m straights and 150 m turns, a
    1.9 km lap, for road speeds (60 km/h is 1.9 m/s^2 in its turns). It shares
    its west straight with the circuit: the circuit leaves it by a right turn
    at each end.

The ground the vehicles touch is the flat plane at z = 0 (the collision in
model.sdf). The dunes are visual only, and flat everywhere near the roads and
the pad, so nothing flies into or drives over a dune it cannot see. The target
locator assumes flat ground at z = 0, and near the roads that is exactly true.
"""
import math
import os

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
TEX = os.path.join(HERE, "materials", "textures")
MESH = os.path.join(HERE, "meshes")
PATHS = os.path.join(HERE, "..", "..", "ros2_ws", "src", "drone_course_sim", "config")

# Driving lanes (the centre of the inner lane), as rounded rectangles:
# x0 west side, x1 east side, y0 south, y1 north, r corner radius.
CIRCUIT = dict(x0=15.0, x1=65.0, y0=-55.0, y1=55.0, r=15.0)
HIGHWAY = dict(x0=15.0, x1=315.0, y0=-400.0, y1=400.0, r=150.0)
STOPS = [(40.0, 55.0), (40.0, -55.0)]   # circuit stop points (car centre), north and south sides
CAR_FRONT = 2.8        # m from the car's origin to its front bumper

LANE_W = 3.6           # lane width, m
ROAD_HALF = LANE_W     # two lanes: the road is 2 x LANE_W wide
SHOULDER = 1.2         # gravel either side, m
DASH_PERIOD = 12.0     # centre line: 4 m dash, 8 m gap; also the road texture tile
CX = HIGHWAY["x0"] + HIGHWAY["r"]                    # x of the highway turn centres
H_HALF = HIGHWAY["y1"] - HIGHWAY["r"]                # half length of its straights
H_ROAD_R = HIGHWAY["r"] + LANE_W / 2.0               # its centreline turn radius

SAND_TILE = 16.0       # metres of sand per texture tile
FIELD = 4000.0         # ground mesh extent, m
CELL = 25.0            # ground mesh cell, m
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
def lane_path(rr, step):
    """Sample a driving lane, clockwise from (x0, 0) heading north.

    Returns points (N, 2), unit tangents (N, 2), curvature magnitude (N,) and
    a segment label per sample ('W' for the west straight, else 'other')."""
    x0, x1, y0, y1, r = rr["x0"], rr["x1"], rr["y0"], rr["y1"], rr["r"]
    pts, tan, kap, lab = [], [], [], []

    def straight(p, q, label):
        p, q = np.array(p, float), np.array(q, float)
        L = np.linalg.norm(q - p)
        if L < 1e-9:
            return
        t = (q - p) / L
        for i in range(int(round(L / step))):
            pts.append(p + t * i * step); tan.append(t); kap.append(0.0); lab.append(label)

    def arc(c, a0):                    # a clockwise quarter turn from angle a0
        n = int(round(0.5 * math.pi * r / step))
        for i in range(n):
            a = a0 - i * 0.5 * math.pi / n
            pts.append((c[0] + r * math.cos(a), c[1] + r * math.sin(a)))
            tan.append((math.sin(a), -math.cos(a))); kap.append(1.0 / r); lab.append("other")

    straight((x0, 0.0), (x0, y1 - r), "W")
    arc((x0 + r, y1 - r), math.pi)
    straight((x0 + r, y1), (x1 - r, y1), "other")
    arc((x1 - r, y1 - r), 0.5 * math.pi)
    straight((x1, y1 - r), (x1, y0 + r), "other")
    arc((x1 - r, y0 + r), 0.0)
    straight((x1 - r, y0), (x0 + r, y0), "other")
    arc((x0 + r, y0 + r), -0.5 * math.pi)
    straight((x0, y0 + r), (x0, 0.0), "W")
    return np.array(pts), np.array(tan), np.array(kap), np.array(lab)


def centreline(pts, tan):
    """Road centreline: the lane moved half a lane to the left (outwards)."""
    left = np.stack([-tan[:, 1], tan[:, 0]], axis=1)
    return pts + 0.5 * LANE_W * left


def dist_to_highway(x, y):
    """Distance from (x, y) to the highway centreline (vectorised)."""
    yc = np.clip(y, -H_HALF, H_HALF)
    return np.abs(np.hypot(x - CX, y - yc) - H_ROAD_R)


def dist_to_points(x, y, P):
    """Distance from each (x, y) to the nearest of the points P (N, 2)."""
    x, y = np.atleast_1d(x), np.atleast_1d(y)
    d = np.full(x.shape, np.inf)
    for k in range(0, len(P), 500):
        Q = P[k:k + 500]
        d = np.minimum(d, np.min(np.hypot(x[:, None] - Q[None, :, 0],
                                          y[:, None] - Q[None, :, 1]), axis=1))
    return d


def road_strip(f, C, tan, z, closed, vbase, tbase, width):
    """Write one road strip: two vertices per centreline sample, u across, v along."""
    hw = width / 2.0
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(C, axis=0), axis=1))])
    if closed:
        s_total = s[-1] + np.linalg.norm(C[0] - C[-1])
        period = s_total / round(s_total / DASH_PERIOD)   # dashes meet where it closes
        s = np.append(s, s_total)
    else:
        period = DASH_PERIOD
    right = np.stack([tan[:, 1], -tan[:, 0]], axis=1)
    for (x, y), (nx, ny) in zip(C, right):    # outer (left) edge first: u = 0 outer
        f.write(f"v {x - hw * nx:.3f} {y - hw * ny:.3f} {z}\n")
        f.write(f"v {x + hw * nx:.3f} {y + hw * ny:.3f} {z}\n")
    for v in s:
        f.write(f"vt 0 {v / period:.4f}\nvt 1 {v / period:.4f}\n")
    n = len(C)
    for i in range(n if closed else n - 1):
        j = (i + 1) % n
        a, b, c, d = vbase + 2 * i + 1, vbase + 2 * i + 2, vbase + 2 * j + 1, vbase + 2 * j + 2
        ta, tb = tbase + 2 * i + 1, tbase + 2 * i + 2
        tc, td = tbase + 2 * (i + 1) + 1, tbase + 2 * (i + 1) + 2
        f.write(f"f {a}/{ta}/1 {b}/{tb}/1 {d}/{td}/1 {c}/{tc}/1\n")
    return 2 * n, len(s) * 2


def write_roads(width):
    """Both roads in one mesh. The highway is drawn 2 cm above the circuit, so
    where they meet its markings run unbroken across the junction, as a main
    road's do, and the circuit leaves from under its edge line. The circuit's
    own west side IS the highway, so it is not drawn twice."""
    hp, ht, _, _ = lane_path(HIGHWAY, 2.0)
    cp, ct, _, cl = lane_path(CIRCUIT, 1.0)
    keep = cl != "W"
    with open(os.path.join(MESH, "road.obj"), "w") as f:
        f.write("# generated by make_desert.py -- do not edit by hand\n")
        f.write("mtllib road.mtl\no road\nvn 0 0 1\nusemtl road\n")
        nv, nt = road_strip(f, centreline(hp, ht), ht, 0.05, True, 0, 0, width)
        road_strip(f, centreline(cp[keep], ct[keep]), ct[keep], 0.03, False, nv, nt, width)
    with open(os.path.join(MESH, "road.mtl"), "w") as f:
        f.write("newmtl road\nKd 1 1 1\nmap_Kd ../materials/textures/road.jpg\n")


def write_paths():
    """The lanes as the route driver reads them: x, y, |curvature|, stop."""
    os.makedirs(PATHS, exist_ok=True)
    for name, rr in (("circuit", CIRCUIT), ("highway", HIGHWAY)):
        P, _, K, _ = lane_path(rr, 0.5)
        stop = np.zeros(len(P), int)
        if name == "circuit":
            for sx, sy in STOPS:
                stop[np.argmin(np.hypot(P[:, 0] - sx, P[:, 1] - sy))] = 1
        with open(os.path.join(PATHS, f"road_{name}.csv"), "w") as f:
            f.write(f"# {name} lane, generated by models/course_desert/make_desert.py\n")
            f.write("x,y,curvature,stop\n")
            for (x, y), k, st in zip(P, K, stop):
                f.write(f"{x:.3f},{y:.3f},{k:.5f},{st}\n")
        print(f"road_{name}.csv: {len(P)} points, lap {len(P) * 0.5:.0f} m")


def dune_height(x, y, rng_field):
    """Visual dunes: zero within FLAT of the road or the pad, rising beyond."""
    d = np.minimum(dist_to_highway(x, y), np.hypot(x, y))
    inside = (np.abs(y) < H_HALF) & (np.abs(x - CX) < H_ROAD_R)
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


def post(x, y, h=1.0, w=0.1, d=None):
    """A box with its base at ground level: a marker post by default."""
    d = w if d is None else d
    P = np.array([(x + dx, y + dy, z) for z in (0.0, h) for dx, dy in
                  ((-w / 2, -d / 2), (w / 2, -d / 2), (w / 2, d / 2), (-w / 2, d / 2))])
    faces = [(0, 1, 5), (0, 5, 4), (1, 2, 6), (1, 6, 5), (2, 3, 7), (2, 7, 6),
             (3, 0, 4), (3, 4, 7), (4, 5, 6), (4, 6, 7)]
    return P, faces


def write_props(rng):
    """Boulders and shrubs scattered off the road, and marker posts beside it.

    The posts are not decoration: one every 50 m on both sides is a known
    spacing, so ground speed can be read off a video frame, the same job the
    mowing stripes do in field_world.
    """
    groups = {"rock": [], "shrub": [], "post": []}
    hp, ht, _, _ = lane_path(HIGHWAY, 1.0)
    cp, ct, _, _ = lane_path(CIRCUIT, 1.0)
    hc, cc = centreline(hp, ht), centreline(cp, ct)
    clear = ROAD_HALF + SHOULDER

    def off_road(x, y, margin):
        return (dist_to_points(x, y, hc)[0] > clear + margin
                and dist_to_points(x, y, cc)[0] > clear + margin)

    n = 0
    while n < 260:
        x = CX + rng.uniform(-700, 700)
        y = rng.uniform(-900, 900)
        d = float(dist_to_highway(np.array(x), np.array(y)))
        if d > 300 or math.hypot(x, y) < 25.0 or not off_road(x, y, 6.0):
            continue
        if rng.uniform() < 0.55:
            groups["rock"].append(boulder(rng, (x, y), rng.uniform(0.4, 2.8)))
        else:          # a shrub: a small, flat, rounded clump
            groups["shrub"].append(boulder(rng, (x, y), rng.uniform(0.4, 1.0)))
        n += 1
    # Posts: every 50 m along the highway, every 25 m round the circuit, both
    # sides, except where a post would stand on the other road.
    off = clear + 0.6
    for C, T, every in ((hc, ht, 50), (cc, ct, 25)):
        for k in range(0, len(C), every):
            (x, y), (tx, ty) = C[k], T[k]
            for side in (-1, 1):
                px, py = x + side * off * ty, y - side * off * tx
                if off_road(px, py, 0.2):
                    groups["post"].append(post(px, py))
    # The stop lines: a white bar across the driving lane, just ahead of where
    # the car's front stops.
    P, T, _, _ = lane_path(CIRCUIT, 0.5)
    for sx, sy in STOPS:
        k = np.argmin(np.hypot(P[:, 0] - sx, P[:, 1] - sy))
        (x, y), (tx, ty) = P[k], T[k]
        bx, by = x + (CAR_FRONT + 0.4) * tx, y + (CAR_FRONT + 0.4) * ty
        along, across = 0.4, LANE_W - 0.2
        w, d = (along, across) if abs(tx) > abs(ty) else (across, along)
        groups["post"].append(post(bx, by, h=0.045, w=w, d=d))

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
    write_roads(width)
    write_paths()
    zmax = write_ground()
    counts = write_props(rng)
    print(f"road {width:.1f} m wide; dunes up to {zmax:.0f} m; props {counts}")


if __name__ == "__main__":
    main()
