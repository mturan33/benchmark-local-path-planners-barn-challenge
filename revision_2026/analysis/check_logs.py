"""Compares every log in the zip files with its row: outcome, time to the last digit, BARN score.
usage, from any folder: python3 check_logs.py      ends with 1 when a log does not agree or is missing"""
import csv, os, re, sys, zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
LOGS, RESULTS = os.path.join(HERE, "..", "logs"), os.path.join(HERE, "..", "results")
OUTCOME = re.compile(r"Navigation (succeeded|collided|timeout) with time ([\d.]+)")
SCORE = re.compile(r"Navigation metric: ([\d.]+)")
NAME = {"counted": "logs/%s/map_%03d.txt", "repeat": "%s/map_%03d_try%s.txt", "heading check": "%s/map_%03d_check%s.txt"}


def read(name):
    with zipfile.ZipFile(os.path.join(LOGS, name + ".zip")) as z:
        return {n: z.read(n).decode(errors="replace") for n in z.namelist() if n.endswith(".txt") and not n.endswith("_speed.txt")}


rows = list(csv.DictReader(open(os.path.join(RESULTS, "runs_all.csv"))))
logs = {p: read(p) for p in sorted({r["planner"] for r in rows})}
logs["repeats"] = read("repeats")
wrong, used, none = [], set(), 0
for r in rows:
    kind, try_ = r["kind"], r["attempt"]
    if kind == "counted":
        where, name = r["planner"], NAME[kind] % (r["planner"], int(r["map"]))
    else:
        tail = try_ if kind == "repeat" else "" if try_ == "1" else try_
        where, name = "repeats", NAME[kind] % (r["planner"], int(r["map"]), tail)
    text = logs[where].get(name)
    used.add((where, name))
    if text is None:
        wrong.append((where, name, "no such file"))
        continue
    end, score = OUTCOME.findall(text), SCORE.findall(text)
    if not end:                                  # a try without an outcome
        none += 1
        if r["outcome"] in ("succeeded", "collided", "timeout"):
            wrong.append((where, name, "no outcome in the log, the row says " + r["outcome"]))
        continue
    have = (end[-1][0], float(end[-1][1]), float(score[-1]) if score else None)
    want = (r["outcome"], float(r["time"]), float(r["metric"]))
    if have[0] != want[0] or abs(have[1] - want[1]) > 0.0006 or (have[2] is not None and abs(have[2] - want[2]) > 0.00006):
        wrong.append((where, name, "log %s, row %s" % (have, want)))
extra = [(w, n) for w in logs for n in logs[w] if (w, n) not in used]
print("rows %d, logs that agree %d, tries without an outcome %d, wrong or missing %d, logs without a row %d"
      % (len(rows), len(rows) - len(wrong) - none, none, len(wrong), len(extra)))
for x in (wrong + extra)[:20]:
    print("  ", *x)
sys.exit(1 if wrong or extra else 0)
