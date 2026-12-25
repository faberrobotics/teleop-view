"""The synthetic scene as exact geometry (numpy only): the scorer's truth, and what the pictures were rendered from.

Frame: x right, y down, z forward, metres; origin = the point where the axes of the robot's neck meet.
Only the scorer may use this file. Code that runs on the headset must not know the scene.
"""
import math
import numpy as np

# rig: two fisheye cameras on the robot's head (see FORMAT.md)
EYE_PX, FOV_DEG = 1280, 170.0
F_PX = (EYE_PX / 2) / math.radians(FOV_DEG / 2)
LENS = np.array([[-0.032, -0.200, 0.130], [0.032, -0.200, 0.130]])
EXPOSURE_S = 0.008


def rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def head_R(yaw, pitch):
    """base <- camera rig. yaw + = to the right, pitch + = down. The pitch joint sits OUTSIDE the yaw joint."""
    return rx(-pitch) @ ry(yaw)


def q2R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def R2q(R):
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    q = np.array([w, x, y, z])
    return q / np.linalg.norm(q)


I3 = np.eye(3)
# (name, kind, centre, rotation, size, material, group). kind box: half sizes; cyl / cap: radius, half length along
# local z; sph: radius. group: 0 room, 1 goods and furniture, 2 the robot's own arms, 3 held in the hand, 4 a person
AXY = rx(math.pi / 2)  # local z -> the vertical


def static_prims(layout=0):
    """layout 0: the room of the sessions you have. We score in other rooms."""
    p = []
    a = lambda n, k, c, s, m, g=1, R=I3: p.append((n, k, np.array(c, float), R, np.array(s, float), m, g))
    a("floor", "box", (0, 1.27, 0.8), (3.0, .02, 3.2), "tile", 0)
    a("ceil", "box", (0, -1.37, 0.8), (3.0, .02, 3.2), "plain", 0)
    a("far", "box", (0, -.05, 3.62), (3.0, 1.4, .02), "brick", 0)
    a("left", "box", (-2.42, -.05, .8), (.02, 1.4, 3.2), "wall", 0)
    a("right", "box", (2.42, -.05, .8), (.02, 1.4, 3.2), "wall", 0)
    a("back", "box", (0, -.05, -2.0), (3.0, 1.4, .02), "wall", 0)
    a("poster", "box", (.55, -.35, 3.59), (.55, .55, .008), "chart", 0)
    a("table", "box", (0, .455, .74), (.62, .015, .32), "wood")
    a("leg1", "box", (-.56, .86, .98), (.02, .39, .02), "metal")
    a("leg2", "box", (.56, .86, .98), (.02, .39, .02), "metal")
    a("milk", "box", (-.30, .335, .80), (.045, .105, .045), "milk")
    a("cola", "cyl", (.02, .38, .84), (.033, .060), "cola", 1, AXY)
    a("snack", "box", (.33, .355, .88), (.075, .085, .025), "snack", 1, ry(-.35))
    a("noodle", "cyl", (-.13, .385, .93), (.048, .055), "noodle", 1, AXY)
    a("soap", "box", (.17, .40, .70), (.035, .04, .022), "soap", 1, ry(.5))
    a("pole", "cyl", (.62, 0, .82), (.011, 1.25), "metal", 1, AXY)
    for k, y in enumerate((-.55, -.05, .45, .95)):
        a(f"shelf{k}", "box", (-.75, y, 1.80), (.72, .012, .20), "metal")
        for j in range(5):
            mat = ("milk", "snack", "soap", "noodle", "cola")[(j + 2 * k) % 5]
            h = (.13, .16, .10, .15, .12)[(j * 3 + k) % 5]
            a(f"g{k}{j}", "box", (-1.29 + j * .27, y - .012 - h, 1.74), (.10, h, .08), mat)
    a("rack", "box", (1.45, .45, 2.55), (.45, .8, .25), "snack")
    a("crate", "box", (.45, 1.0, 1.7), (.25, .25, .2), "soap")
    if layout:
        r = np.random.default_rng(layout)
        side, back, high, turn = r.uniform(-.5, .4), r.uniform(-.7, .5), r.uniform(-.05, .04), r.choice([-1, 1])
        q = []
        for n, k, c, R, s, m, g in p:
            c = c.copy()
            if n in ("left", "right"): c[0] += math.copysign(side, c[0])
            elif n in ("far", "poster"): c[2] += back
            elif n[0] == "g" or n.startswith("shelf"): c[0] *= turn; c[2] += min(back, 0) + r.uniform(-.01, .01); c[1] += .08 * turn
            elif n in ("rack", "crate", "poster"): c[0] *= turn
            elif n in ("milk", "cola", "snack", "noodle", "soap"): c += [r.uniform(-.1, .1), high, r.uniform(-.06, .08)]
            elif n in ("table", "leg1", "leg2"): c[1] += high
            elif n == "pole": c[0] *= -turn
            q.append((n, k, c, R, s, m, g))
        p = q
    return p


# parts that are rigid with a wrist (local frame: z out along the fingers, x to the right, y down)
def hand_parts(opening):
    g = .012 + opening / 2
    return [("palm", "box", (0, 0, -.045), (.050, .028, .045), "robot"),
            ("fingA", "box", (-g, 0, .045), (.010, .013, .050), "robot2"),
            ("fingB", "box", (g, 0, .045), (.010, .013, .050), "robot2"),
            ("fore", "cyl", (0, 0, -.235), (.042, .150), "robot")]


def dynamic_prims(st):
    """st: dict with lp, lR, lo (left wrist position, rotation, opening), rp, rR, ro, held (0/1), person x."""
    p = []
    for s, sh in (("l", -.21), ("r", .21)):
        P, R = st[s + "p"], st[s + "R"]
        for n, k, c, size, m in hand_parts(st[s + "o"]):
            p.append((s + n, k, P + R @ np.array(c), R, np.array(size, float), m, 2))
        elbow, should = P + R @ np.array([0, 0, -.39]), np.array([sh, .16, .02])
        v = should - elbow
        L = np.linalg.norm(v)
        z = v / L
        x = np.cross([0, 1., 0], z)
        x /= max(1e-6, np.linalg.norm(x))
        p.append((s + "upper", "cyl", (elbow + should) / 2, np.stack([x, np.cross(z, x), z], 1),
                  np.array([.045, L / 2]), "robot", 2))
    if st["held"] >= 0:
        a = st["held"]          # the can in the right hand
        p.append(("can", "cyl", st["rp"] + st["rR"] @ np.array([0, 0, .060]), st["rR"] @ rx(math.pi / 2),
                  np.array([.030, .055]), "cola", 3))
    p.append(("person", "cyl", np.array([st["px"], .38, 2.75]), AXY, np.array([.19, .85]), "shirt", 4))
    p.append(("phead", "sph", np.array([st["px"], -.62, 2.75]), I3, np.array([.13]), "skin", 4))
    return p


def trace(prims, o, d):
    """o (3,) or (N,3), d (N,3) unit -> distance (N,), index of the primitive (N,)"""
    n = len(d)
    best = np.full(n, np.inf)
    idx = np.full(n, -1)
    with np.errstate(divide="ignore", invalid="ignore"):
        for i, (_, kind, c, R, s, _, _) in enumerate(prims):
            lo = (o - c) @ R
            ld = d @ R
            lo = np.broadcast_to(lo, ld.shape)
            if kind == "box":
                inv = 1 / np.where(np.abs(ld) < 1e-12, 1e-12, ld)
                a, b = (-s - lo) * inv, (s - lo) * inv
                tn, tf = np.minimum(a, b).max(1), np.maximum(a, b).min(1)
                t = np.where((tn < tf) & (tn > 1e-4), tn, np.inf)
            elif kind == "sph":
                b = (lo * ld).sum(1)
                q = b * b - (lo * lo).sum(1) + s[0] ** 2
                t = np.where(q > 0, -b - np.sqrt(np.maximum(q, 0)), np.inf)
                t = np.where(t > 1e-4, t, np.inf)
            else:  # cylinder with flat ends
                r, h = s
                A = ld[:, 0] ** 2 + ld[:, 1] ** 2
                B = lo[:, 0] * ld[:, 0] + lo[:, 1] * ld[:, 1]
                C = lo[:, 0] ** 2 + lo[:, 1] ** 2 - r * r
                q = B * B - A * C
                t1 = (-B - np.sqrt(np.maximum(q, 0))) / np.maximum(A, 1e-12)
                ok = (q > 0) & (t1 > 1e-4) & (np.abs(lo[:, 2] + t1 * ld[:, 2]) <= h)
                t = np.where(ok, t1, np.inf)
                e = np.where(ld[:, 2] > 0, -h, h)
                t2 = (e - lo[:, 2]) / np.where(np.abs(ld[:, 2]) < 1e-12, 1e-12, ld[:, 2])
                hit = (t2 > 1e-4) & ((lo[:, 0] + t2 * ld[:, 0]) ** 2 + (lo[:, 1] + t2 * ld[:, 1]) ** 2 <= r * r)
                t = np.where(hit & (t2 < t), t2, t)
            m = t < best
            best[m] = t[m]
            idx[m] = i
    return best, idx


# ---- the true motion of a session, 1 kHz table (truth/motion.npz) ----
class Motion:
    KEYS = ("yaw", "pitch", "lp", "lq", "lo", "rp", "rq", "ro", "held", "px")

    def __init__(self, z):
        self.t = z["t"]
        self.z = {k: z[k] for k in self.KEYS}
        self.layout = int(z["layout"]) if "layout" in z else 0

    def at(self, t):
        i = int(np.clip(round(t * 1000), 0, len(self.t) - 1))
        z = self.z
        return dict(yaw=float(z["yaw"][i]), pitch=float(z["pitch"][i]), lp=z["lp"][i], lR=q2R(z["lq"][i]),
                    lo=float(z["lo"][i]), rp=z["rp"][i], rR=q2R(z["rq"][i]), ro=float(z["ro"][i]),
                    held=int(z["held"][i]), px=float(z["px"][i]))
