"""table.py [all] [OUT.csv]   Table of the planners from runs.jsonl. The first try inside the speed range counts."""
import csv, json, os, sys
from math import sqrt
P = ["DWA-default", "DWA", "TEB", "EBand", "FastDWA", "e2e", "LfH", "APPLR"]; R = [json.loads(l) for l in open(os.path.join(os.environ["BARN_HOME"], "runs", "runs.jsonl"))]
M = set(range(300)); L = {}
for r in R:                                                        # the first try counts when it has an outcome and a mean speed of 0.70 to 0.80
    if r["map"] in M and r["outcome"] != "none" and .70 <= (r.get("speed") or 0) <= .80: L.setdefault((r["planner"], r["map"]), r)
print("pairs with tries but none that counts:", sorted({(r["planner"], r["map"]) for r in R if r["map"] in M} - set(L)))
def w(k, n, z=1.96): p = k / n; d = 1 + z * z / n; c = (p + z * z / 2 / n) / d; h = z * sqrt(p * (1 - p) / n + z * z / 4 / n / n) / d; return "[%.3f, %.3f]" % (c - h, c + h)
print("pairs %d of %d" % (len(L), 8 * len(M)))
for p in P:
    f = [r for (q, m), r in L.items() if q == p]; n = len(f); c = lambda o: sum(r["outcome"] == o for r in f); s = [r["time"] for r in f if r["outcome"] == "succeeded"]; v = [r["speed"] for r in f if r.get("speed")]; h = [r["heading"] for r in f if r.get("heading")]
    a = [r for r in R if r["planner"] == p and r["map"] in M]
    print("%-12s n %3d  ok %3d %.3f %s  collided %.3f timeout %.3f none %d  metric %.4f  time ok %.1f s  speed %.3f (%.3f to %.3f) lowest 5 s %.3f  repeats %d  yaw max %.1f last %.2f over15 %d of %d pos last %.2f" % (p, n, c("succeeded"), c("succeeded") / n, w(c("succeeded"), n), c("collided") / n, c("timeout") / n, c("none"),
        sum(r["metric"] or 0 for r in f) / n, sum(s) / max(1, len(s)), sum(v) / len(v), min(v), max(v), min(r.get("speed_min5", 9) for r in f), len(a) - n, max([x["yaw_max"] for x in h] or [0]), max([x.get("yaw_last", 0) for x in h] or [0]), sum(x["yaw_max"] > 15 for x in h), len(h), max([x.get("pos_last", 0) for x in h] or [0])))
c = {}
for r in R:
    if r["planner"] == "LfH" and r["map"] in M:
        for k, x in (r.get("cmd") or {}).items(): c[k] = c.get(k, 0) + x
print("LfH commands on /cmd_vel by node:", c, {k: round(x / sum(c.values()), 3) for k, x in c.items()})
if len(sys.argv) > 2:
    with open(sys.argv[2], "w", newline="") as f:
        W = csv.writer(f); W.writerow("planner map attempt counted outcome time metric speed speed_min5 parallel cylinders yaw_max yaw_last yaw_over15_s pos_last cmd wall at".split())
        for r in R: h = r.get("heading") or {}; W.writerow([r["planner"], r["map"], r["attempt"], L.get((r["planner"], r["map"])) is r, r["outcome"], r["time"], r["metric"], r.get("speed"), r.get("speed_min5"), r.get("parallel"), r.get("cylinders"), h.get("yaw_max"), h.get("yaw_last"), h.get("yaw_over15_s"), h.get("pos_last"), json.dumps(r.get("cmd")) if r.get("cmd") else "", r["wall"], r["at"]])
