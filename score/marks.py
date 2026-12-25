"""The five complaints as marks, 0 to 100, each a mean over sessions and links."""
import math
SHOW = [("jump_deg_p99", "1 jump p99, deg/tick"), ("jumps_per_min", "1 jumps per minute"), ("double_pct", "2 drawn twice, % of near"), ("sharp_near", "2 sharpness, near"), ("psnr_near", "2 PSNR near, dB"), ("psnr_all", "2 PSNR all, dB"), ("unknown_pct", "2 left blank, %"),
        ("swim_deg_p95", "3 room swims p95, deg"), ("room_deg_p50", "3 room off p50, deg"), ("hands_deg_p50", "4 hands off p50, deg"), ("hands_deg_p95", "4 hands off p95, deg"), ("goods_deg_p50", "4 goods off p50, deg"), ("near_depth_pct", "4 depth wrong near, %"), ("far_depth_pct", "4 depth wrong far, %"),
        ("fps", "5 new pictures per s"), ("age_ms_p50", "5 age p50, ms"), ("age_ms_p95", "5 age p95, ms"), ("too_old_pct", "5 too old, % of time"), ("freezes_per_min", "5 freezes per minute"), ("longest_freeze_ms", "5 longest freeze, ms"), ("blind_pct", "5 says fine, is not, %"), ("health_wrong_pct", "5 health wrong, %"), ("latency_wrong_ms", "5 latency shown wrong, ms"), ("broken_pct", "5 broken pictures, %"), ("mbps", "  Mbps sent"), ("render_ms", "  render, ms (640x640x2)")]
# number: worth 0 at, worth 100 at, weight. Straight in the logarithm; PSNR and sharpness straight.
RULES = {
    "1 jumps and spikes": [("jumps_per_min", 700, 5, 1), ("jump_deg_p99", 3, .12, 1)],
    "2 layers, unsharp": [("double_pct", 26, 2.5, 2), ("sharp_near", .76, .92, 1), ("psnr_near", 28, 39, 1), ("unknown_pct", 20, 1.5, 1)],
    "3 the room moves": [("swim_deg_p95", 6, .08, 1), ("room_deg_p50", 2.5, .04, 1)],
    "4 near and far wrong": [("hands_deg_p50", 10, .05, 1), ("hands_deg_p95", 25, .15, 1), ("goods_deg_p50", 6, .06, 1), ("far_depth_pct", 12, .2, 1)],
    "5 the remote link": [("too_old_pct", 60, 1, 2), ("freezes_per_min", 100, 1.5, 1), ("longest_freeze_ms", 3000, 120, 1), ("blind_pct", 50, .5, 1), ("health_wrong_pct", 50, 1, 1), ("latency_wrong_ms", 45, 3, 1)],
}
def one(k, x, bad, good):
    if x != x: return 0.
    if k not in ("sharp_near", "psnr_near"): x, bad, good = (math.log(max(v, 1e-3)) for v in (x, bad, good))
    return 100 * min(1., max(0., (x - bad) / (good - bad)))
def marks(m):
    r = {n: sum(w * one(k, m[k], b, g) for k, b, g, w in q) / sum(w for *_, w in q) for n, q in RULES.items()}
    r["all"] = sum(r.values()) / len(r); return r
