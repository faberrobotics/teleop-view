#!/usr/bin/env python3
"""What the operator saw, next to where it went wrong: one image per run.
    python3 tools/view.py runs/last/s1-ocean [how many pictures]      -> <run>/view.png"""
import sys
from pathlib import Path
import cv2, numpy as np
R = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(R / "score"))
import score as Q
run = Path(sys.argv[1]); n = int(sys.argv[2]) if len(sys.argv) > 2 else 4; ses = next((p for p in (R / "data" / run.name.split("-")[0], *(Path(a) for a in sys.argv[3:4])) if p.exists()))
pics = np.memmap(run / "pictures.bin", Q.REC, "r"); head = Q.load_csv(ses / "head.csv"); T = Q.Truth(ses); N = Q.PIC; rows = []
for i in np.linspace(len(pics) // 6, len(pics) - 1, n).astype(int):
    s, y = np.array(pics["s"][i]), np.array(pics["y"][i]).reshape(N, N); h = head[int(pics["k"][i])]; half = (np.arange(0, N, 2)[:, None] * N + np.arange(0, N, 2)).reshape(-1); X, g, _ = T.points(s[half])
    e, d = Q.error(X, h, 0, N // 2); m = np.nan_to_num(np.hypot(*e.T), nan=0).reshape(N // 2, -1); c = cv2.applyColorMap((np.clip(m / 8, 0, 1) * 255).astype("u1"), cv2.COLORMAP_INFERNO); c = cv2.resize(c, (N, N), interpolation=cv2.INTER_NEAREST)
    a = cv2.cvtColor(np.clip((y.astype("f4") - 16) * 1.35, 0, 255).astype("u1"), cv2.COLOR_GRAY2BGR); cv2.putText(a, f"t = {pics['k'][i] / 90:.1f} s", (12, 30), 0, .8, (0, 255, 255), 2); cv2.putText(c, "error, black 0 .. yellow 8 deg", (12, 30), 0, .7, (255, 255, 255), 2); rows.append(np.vstack([a, c]))
cv2.imwrite(str(run / "view.png"), np.hstack(rows)); print(run / "view.png")
