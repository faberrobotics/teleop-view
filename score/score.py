#!/usr/bin/env python3
"""What the operator would have seen, measured against the exact scene.

For every sampled pixel of the display we know which camera pixel it shows (EyeImage::src). The scene is known
exactly, so the point that camera pixel saw is known too, and so is the direction the operator should see it in.
The difference is the error, in degrees. Pictures are compared with the camera's originals at the same pixel.

    python3 score/score.py <session> <run dir> [--json]
"""
import json, math, os, sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import cv2, numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
import scene as S

SRC = np.dtype([("u", "<f4"), ("v", "<f4"), ("seq", "<i4"), ("cam", "i1"), ("_", "V3")])
PROBE, PIC, IPD = 40, 640, .063
SLOW_MS, STOP_MS = 350, 700      # a picture older than this: drive slowly / stop
CAMR = [np.eye(3), S.rx(math.radians(.15)) @ S.ry(math.radians(-.20))]


def load_csv(p): return np.atleast_2d(np.genfromtxt(p, delimiter=",", skip_header=1))


class Truth:
    def __init__(self, ses):
        self.m = S.Motion(np.load(ses / "truth/motion.npz")); self.trig = {int(a): b for a, b in load_csv(ses / "frames.csv")}
        self.static = S.static_prims(self.m.layout); self.cache = {}
    def frame(self, seq):
        if seq not in self.cache:
            st = self.m.at(self.trig[seq] / 1e6 + S.EXPOSURE_S / 2); R = S.head_R(st["yaw"], st["pitch"])
            pr = self.static + S.dynamic_prims(st)
            self.cache = {k: v for k, v in self.cache.items() if k > seq - 8}
            self.cache[seq] = (pr, np.array([p[6] for p in pr]), [(R @ S.LENS[c], R @ CAMR[c]) for c in (0, 1)])
        return self.cache[seq]
    def points(self, src):
        """camera pixels -> points in the room, group of the thing they belong to (-1: nothing), its index"""
        X = np.full((len(src), 3), np.nan); g = np.full(len(src), -1); ix = np.full(len(src), -1)
        for seq in np.unique(src["seq"][src["cam"] >= 0]):
            if seq not in self.trig: continue
            pr, grp, cams = self.frame(int(seq))
            for c in (0, 1):
                m = np.nonzero((src["seq"] == seq) & (src["cam"] == c))[0]
                if not len(m): continue
                a, b = (src["u"][m] - 640) / S.F_PX, (src["v"][m] - 640) / S.F_PX; th = np.hypot(a, b); q = np.where(th > 1e-9, np.sin(th) / np.maximum(th, 1e-9), 1)
                d = np.stack([a * q, b * q, np.cos(th)], 1) @ cams[c][1].T; t, i = S.trace(pr, cams[c][0], d); ok = np.isfinite(t)
                X[m[ok]] = cams[c][0] + d[ok] * t[ok, None]; g[m[ok]] = grp[i[ok]]; ix[m[ok]] = i[ok]
        return X, g, ix


def grid(n):
    a = (np.arange(n) + .5) / n * 2 - 1; x, y = np.meshgrid(a, a); return np.stack([x, y, np.ones_like(x)], -1).reshape(-1, 3)


def eye(h, e):
    R = S.q2R(h[4:8]); return R, h[1:4] + R @ np.array([IPD * (e - .5), 0, 0])


def error(X, h, e, n):
    """where a point is shown minus where it should be, degrees right / down in the view; its distance"""
    R, E = eye(h, e); v = (X - E) @ R; z = np.maximum(v[:, 2], .02); s = grid(n)
    return np.degrees(np.stack([np.arctan(s[:, 0]) - np.arctan(v[:, 0] / z), np.arctan(s[:, 1]) - np.arctan(v[:, 1] / z)], 1)), np.linalg.norm(X - E, axis=1)


def _part(a):
    ses, run, lo, hi, head = a; T = Truth(Path(ses)); f = np.memmap(Path(run) / "probe.bin", SRC, "r").reshape(-1, 2, PROBE * PROBE); r = []
    for k in range(lo, hi):
        o = []
        for e in (0, 1):
            s = np.asarray(f[k, e]); X, g, ix = T.points(s); er, d = error(X, head[k], e, PROBE); o.append((er.astype("f4"), g.astype("i1"), ix.astype("i2"), d.astype("f4"), s["seq"].max()))
        r.append([np.stack([o[0][j], o[1][j]]) for j in range(4)] + [max(o[0][4], o[1][4])])
    return r


def probes(ses, run, head):
    n = os.path.getsize(run / "probe.bin") // (SRC.itemsize * 2 * PROBE * PROBE); w = max(1, (os.cpu_count() or 4) - 2); c = np.linspace(0, n, w * 2 + 1).astype(int)
    with ProcessPoolExecutor(w) as ex: r = sum(ex.map(_part, [(str(ses), str(run), a, b, head) for a, b in zip(c, c[1:])]), [])
    return [np.stack([x[j] for x in r]) for j in range(4)] + [np.array([x[4] for x in r])]


REC = np.dtype([("k", "<i4"), ("y", "u1", PIC * PIC), ("s", SRC, PIC * PIC)])


def _pics(a):
    """per picture: share of near pixels that are a second, wrong copy; share left blank; squared error near and all; gradients near, shown and original"""
    ses, run, idx, head = a; T = Truth(Path(ses)); pics = np.memmap(Path(run) / "pictures.bin", REC, "r"); need = sorted({int(q) for i in idx for q in np.unique(pics["s"][i]["seq"])} - {-1}); orig = {}; out = []
    cap = cv2.VideoCapture(str(Path(ses) / "camera.mp4")); half = (np.arange(PIC)[::2, None] * PIC + np.arange(PIC)[None, ::2]).reshape(-1)
    for n in range(max(need, default=-1) + 1):
        if not cap.grab(): break
        if n in need: orig[n] = cv2.cvtColor(cap.retrieve()[1], cv2.COLOR_BGR2GRAY).astype("f4")
    for i in idx:
        k, s, y = int(pics["k"][i]), np.array(pics["s"][i]), np.array(pics["y"][i]).astype("f4"); lit = s["cam"] >= 0
        if lit.mean() < .3: out.append([0, 1 - lit.mean(), np.nan, 255.**2 / 4, np.nan, np.nan]); continue      # no picture at all
        U, V = (s["u"] + 1280. * s["cam"].astype("f4") - .5).astype("f4").reshape(PIC, PIC), (s["v"] - .5).astype("f4").reshape(PIC, PIC); o = np.zeros(PIC * PIC, "f4")
        for q in np.unique(s["seq"][lit]):
            if int(q) in orig: w = (s["seq"] == q) & lit; o[w] = cv2.remap(orig[int(q)], U, V, cv2.INTER_LINEAR).reshape(-1)[w]
        R, E = eye(head[k], 0); X, g, _ = T.points(s[half]); v = (X - E) @ R; z = np.maximum(v[:, 2], .02); sx, sy = (half % PIC + .5) / PIC * 2 - 1, (half // PIC + .5) / PIC * 2 - 1
        near = (g > 0) & (g < 4) & (np.linalg.norm(X - E, axis=1) < 1.2); N = cv2.resize(near.reshape(PIC // 2, -1).astype("u1"), (PIC, PIC), interpolation=cv2.INTER_NEAREST).astype(bool); full = (y - 16) * 255 / 219; e2 = (full - o) ** 2
        G = lambda z: np.abs(z[1:-1, 2:] - z[1:-1, :-2]) + np.abs(z[2:, 1:-1] - z[:-2, 1:-1]); keep = (N & lit.reshape(PIC, PIC))[1:-1, 1:-1]; A, B = G(full.reshape(PIC, PIC))[keep], G(o.reshape(PIC, PIC))[keep]
        ax, ay = np.degrees(np.arctan(sx)), np.degrees(np.arctan(sy)); off = np.hypot(ax - np.degrees(np.arctan(v[:, 0] / z)), ay - np.degrees(np.arctan(v[:, 1] / z))); w = np.nonzero(near)[0]; dbl = 0.
        if len(w) > 200:   # the same camera spot (4 px) shown in places more than 1.6 deg apart, and here in the wrong one
            sw = s[half][w]; key = sw["cam"].astype(np.int64) * 10**10 + sw["seq"].astype(np.int64) * 10**6 + (sw["u"] // 4).astype(int) * 1000 + (sw["v"] // 4).astype(int); u, inv = np.unique(key, return_inverse=True); wd = []
            for q in (ax[w], ay[w]): hi, lo = np.full(len(u), -1e9), np.full(len(u), 1e9); np.maximum.at(hi, inv, q); np.minimum.at(lo, inv, q); wd.append(hi - lo)
            dbl = float(((np.hypot(*wd) > 1.6)[inv] & (off[w] > 1)).mean())
        out.append([dbl, 1 - lit.mean(), e2[N.reshape(-1) & lit].mean() if keep.sum() > 500 else np.nan, e2[lit].mean(), A.sum(), B.sum()])
    return out


def pct(x, q): x = x[np.isfinite(x)]; return float(np.percentile(x, q)) if len(x) else float("nan")


def score(ses, run):
    ses, run = Path(ses), Path(run); head = load_csv(ses / "head.csv"); log = load_csv(run / "ticks.csv")
    er, g, ix, dist, seq = probes(ses, run, head); n = len(seq); mag = np.hypot(er[..., 0], er[..., 1]); go = np.arange(n) >= 90   # the first second is start-up
    hands = (g == 2) | (g == 3); goods = (g == 1) & (dist < 1.2); far = ((g == 0) | (g == 1)) & (dist > 1.6); m = {}
    for k, w in (("hands", hands), ("goods", goods), ("room", far)):
        v = mag[go][w[go]]; m[k + "_deg_p50"], m[k + "_deg_p95"] = pct(v, 50), pct(v, 95)
    # 1 jumps: the same thing, one display tick later
    same = (ix[1:] == ix[:-1]) & (ix[1:] >= 0) & (g[1:] < 4); d = np.hypot(*(er[1:] - er[:-1]).transpose(3, 0, 1, 2)); d[~same] = np.nan; d = d.reshape(n - 1, -1)[89:]
    p = np.array([np.nanpercentile(x, 80) if np.isfinite(x).sum() > 50 else np.nan for x in d])
    m["jump_deg_p99"] = pct(p, 99); m["jumps_per_min"] = float((np.nan_to_num(p) > .3).sum() / (len(p) / 90) * 60)
    # 3 swim: how far the resting room moves within half a second
    c = np.full((n, 2), np.nan); w2 = far & np.isfinite(mag)
    for k in range(n):
        if w2[k].sum() > 50: c[k] = np.median(er[k][w2[k]], axis=0)
    m["swim_deg_p95"] = pct(np.hypot(*(c[45:] - c[:-45]).T)[60:], 95)
    # 4 depth: the difference between the eyes is what the operator judges distance by
    for k, w in (("near", hands | goods), ("far", far)):
        q = []
        for t in range(90, n, 5):
            a, b = w[t, 0], w[t, 1]
            if a.sum() > 30 and b.sum() > 30: q.append((np.median(er[t, 1, b, 0]) - np.median(er[t, 0, a, 0])) / math.degrees(IPD / np.median(np.r_[dist[t, 0, a], dist[t, 1, b]])))
        m[k + "_depth_pct"] = 100 * abs(float(np.median(q))) if q else float("nan"); m[k + "_depth_pct_p90"] = 100 * pct(np.abs(np.array(q)), 90)
    # 2 double pictures and sharpness, on the full pictures of the left eye
    pics = np.memmap(run / "pictures.bin", REC, "r"); use = [i for i in range(len(pics)) if pics["k"][i] >= 90]; w = max(1, (os.cpu_count() or 4) // 2)
    with ProcessPoolExecutor(w) as ex: P = np.array(sum(ex.map(_pics, [(str(ses), str(run), list(c), head) for c in np.array_split(use, w) if len(c)]), []))
    psnr = lambda v: 10 * math.log10(255**2 / max(np.nanmean(v), 1e-3)); m["double_pct"] = 100 * float(P[:, 0].mean()); m["unknown_pct"] = 100 * float(P[:, 1].mean()); m["psnr_near"], m["psnr_all"] = psnr(P[:, 2]), psnr(P[:, 3])
    m["sharp_near"] = float(np.nansum(P[:, 4]) / max(np.nansum(P[:, 5]), 1e-6)); m["broken_pct"] = 100 * float((P[:, 3] > 255**2 / 10**2.2).mean())
    # 5 the link: how old the picture is, and whether the headset knows
    trig = Truth(ses).trig; cap_t = np.array([trig.get(int(s), -1e12) for s in seq]) + 4000; age = (log[:n, 1] - cap_t) / 1000; a = age[90:]
    m["age_ms_p50"], m["age_ms_p95"] = pct(a, 50), pct(a, 95); m["too_old_pct"] = 100 * float((a > SLOW_MS).mean())
    new = np.nonzero(np.diff(seq) > 0)[0]; gaps = np.diff(new[new >= 89]) / 90 * 1000 if len(new) else np.array([2e4]); m["freezes_per_min"] = float((gaps > 200).sum() / (n / 90 - 1) * 60); m["longest_freeze_ms"] = float(gaps.max()) if len(gaps) else 2e4; m["fps"] = float((np.diff(seq)[89:] > 0).sum() / ((n - 90) / 90))
    lvl = lambda x: (x > SLOW_MS).astype(int) + (x > STOP_MS); st = log[90:n, 2]; ok = (st >= lvl(a - 60)) & (st <= lvl(a + 60)); m["health_wrong_pct"] = 100 * float((~ok).mean()); m["blind_pct"] = 100 * float((st < lvl(a - 60)).mean())
    m["latency_wrong_ms"] = pct(np.abs(log[90:n, 3] - a), 50); m["mbps"] = float(log[n - 1, 5] * 8 / log[n - 1, 1]); m["render_ms"] = float(np.median(log[log[:, 6] > np.percentile(log[:, 6], 97.5), 6])) / 1000
    return m


if __name__ == "__main__":
    r = score(sys.argv[1], sys.argv[2])
    print(json.dumps(r) if "--json" in sys.argv else "\n".join(f"{k:20s} {v:9.2f}" for k, v in r.items()))
