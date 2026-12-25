#!/usr/bin/env python3
"""Build, run every session over every link, score, print one table.

    python3 tools/run.py                      # everything, about a minute
    python3 tools/run.py --only s1:ocean      # one run
    python3 tools/run.py --out runs/try1      # keep it next to others
"""
import argparse, json, subprocess, sys, time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
R = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(R / "score"))
from marks import marks, SHOW
a = argparse.ArgumentParser(); a.add_argument("--only"); a.add_argument("--out", default="runs/last"); a.add_argument("--seed", type=int, default=1); a.add_argument("--jobs", type=int, default=4)
a.add_argument("--sessions", default=str(R / "data")); a.add_argument("--nets", default=str(R / "net")); a.add_argument("--every", type=int, default=45); a.add_argument("--root", default=str(R)); a = a.parse_args()
root = Path(a.root); B = root / "build"
subprocess.run(["cmake", "-S", str(root), "-B", str(B)], check=True, stdout=subprocess.DEVNULL); subprocess.run(["cmake", "--build", str(B), "-j"], check=True, stdout=subprocess.DEVNULL)
jobs = [(s, n) for s in sorted(Path(a.sessions).glob("*/frames.csv")) for n in sorted(Path(a.nets).glob("*.txt"))]; jobs = [(s.parent, n) for s, n in jobs if not a.only or a.only == f"{s.parent.name}:{n.stem}"]
def one(j):
    s, n = j; o = Path(a.out) / f"{s.name}-{n.stem}"
    r = subprocess.run([str(B / "teleop_sim"), str(s), str(R / "data/calib.txt"), str(n), str(o), str(a.seed), str(a.every)], capture_output=True, text=True)
    if r.returncode: return j, None, r.stderr[-400:]
    q = subprocess.run([sys.executable, str(R / "score/score.py"), str(s), str(o), "--json"], capture_output=True, text=True)
    if q.returncode: return j, None, q.stderr[-600:]
    m = json.loads(q.stdout.splitlines()[-1]); (o / "score.json").write_text(json.dumps(m, indent=1)); return j, m, r.stdout.strip()
t = time.time()
with ThreadPoolExecutor(a.jobs) as ex: res = list(ex.map(one, jobs))
good = [(f"{j[0].name}:{j[1].stem}", m) for j, m, _ in res if m]
for j, m, e in res:
    if not m: print("FAILED", j[0].name, j[1].stem, e)
if good:
    print(f"{'':26s}" + "".join(f"{n:>11s}" for n, _ in good))
    for k, name in SHOW: print(f"{name:26s}" + "".join(f"{m[k]:11.2f}" for _, m in good))
    M = [marks(m) for _, m in good]; print()
    for k in M[0]: print(f"{k:26s}" + "".join(f"{x[k]:11.0f}" for x in M) + f"   mean {sum(x[k] for x in M) / len(M):4.0f}")
print(f"{time.time() - t:.0f} s; pictures and numbers in {a.out}")
