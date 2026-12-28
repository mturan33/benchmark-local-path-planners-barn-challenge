"""Map by map through all eight planners, N at a time, resumable.  all8.py OUTDIR N [MAPS]   A file STOP in OUTDIR ends it after the running ones.
A run without an outcome is repeated once; a run outside 0.70 to 0.80 of real time is repeated whatever its outcome was, at most three times. Every log stays."""
import json, os, sys, threading, time
from one import run
P = ["DWA-default", "DWA", "TEB", "EBand", "FastDWA", "e2e", "LfH", "APPLR"]; D = sys.argv[1]; N = int(sys.argv[2]); os.makedirs(D, exist_ok=True)
first = list(range(0, 300, 6)); maps = [int(x) for x in sys.argv[3].split(",")] if len(sys.argv) > 3 else first + [m for m in range(300) if m not in first]
R = D + "/runs.jsonl"; done = {}
for l in open(R) if os.path.exists(R) else []: r = json.loads(l); done.setdefault((r["planner"], r["map"]), []).append(r)
def slow(r): return r.get("speed") is not None and not .70 <= r["speed"] <= .80      # the first try inside this range counts
def needs_run(rs): return not rs or (sum(r["outcome"] == "none" for r in rs) == len(rs) < 2) or (slow(rs[-1]) and len(rs) < 4)
# HOW MANY AT ONCE depends on the map: the physics grows with the number of obstacles (362 to 730 cylinders). LIMITS = "cylinders:runs,..." from the
# speed test; a map runs only while the number of running containers is below the limit of every map that is running and of its own.
W = os.path.join(os.environ["BARN_HOME"], "main", "jackal_helper", "worlds", "BARN", "world_%d.world"); cyl = {m: open(W % m).read().count("<model name='unit_cylinder") for m in range(300)}
LIM = [tuple(int(y) for y in x.split(":")) for x in os.environ.get("LIMITS", "10000:%d" % N).split(",")]
def lim(m): return next(n for c, n in LIM if cyl[m] <= c)
jobs = [(p, m) for m in maps for p in P]; L = threading.Condition(); running = {}
def work(slot):
    os.sched_setaffinity(0, range(slot * 8, slot * 8 + 4))      # each container has its own four logical cpus (two cores)
    while True:
        with L:
            while True:
                if os.path.exists(D + "/STOP") or not jobs: return
                while jobs and not needs_run(done.get(jobs[0], [])): jobs.pop(0)
                if not jobs: return
                p, m = jobs[0]
                if len(running) < min([lim(m)] + [lim(x) for x in running.values()]): jobs.pop(0); running[slot] = m; break
                L.wait(5)
        while needs_run(done.get((p, m), [])) and not os.path.exists(D + "/STOP"):
            r = run(p, m, D + "/logs", len(done.get((p, m), [])) + 1); r["at"] = time.strftime("%FT%TZ", time.gmtime()); r["parallel"] = lim(m); r["cylinders"] = cyl[m]
            with L: done.setdefault((p, m), []).append(r); open(R, "a").write(json.dumps(r) + "\n")
        with L: running.pop(slot); L.notify_all()
if os.path.exists(D + "/STOP"): raise SystemExit("STOP file present")
ts = [threading.Thread(target=work, args=(i,)) for i in range(N)]
for t in ts: t.start(); time.sleep(6)
for t in ts: t.join()
print("END", time.strftime("%FT%TZ", time.gmtime()), len(done), "pairs")
