"""Compares every log in the zip files with its row: outcome, time, BARN score.
usage, from any folder: python3 check_logs.py      ends with 1 when a log does not agree or is missing"""
import csv
import os
import re
import sys
import zipfile

TOP = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
END = re.compile(r"Navigation (succeeded|collided|timeout) with time ([\d.]+)")
POINTS = re.compile(r"Navigation metric: ([\d.]+)")
texts = {}
for zip_name in sorted(os.listdir(os.path.join(TOP, "logs"))):
    with zipfile.ZipFile(os.path.join(TOP, "logs", zip_name)) as archive:
        for member in archive.namelist():
            if member.endswith(".txt") and not member.endswith("_speed.txt"):
                texts[member] = archive.read(member).decode(errors="replace")
table = [n for n in os.listdir(os.path.join(TOP, "results")) if n.startswith("runs_all")][0]
rows = list(csv.DictReader(open(os.path.join(TOP, "results", table))))
agree, without_end, problems = 0, 0, []
for row in rows:
    folder = "logs/" + row["planner"] if row["kind"] == "counted" else row["planner"]
    tail = "" if row["kind"] == "counted" else "_try" + row["attempt"]
    member = "%s/map_%03d%s.txt" % (folder, int(row["map"]), tail)
    text = texts.pop(member, None)
    if text is None:
        problems.append(member + ": missing")
        continue
    end, points = END.findall(text), POINTS.findall(text)
    if not end:
        without_end += 1
        if row["outcome"] != "none":
            problems.append(member + ": no outcome in the log")
        continue
    same = end[-1][0] == row["outcome"] and abs(float(end[-1][1]) - float(row["time"])) < 0.0006
    if points and row["metric"]:
        same = same and abs(float(points[-1]) - float(row["metric"])) < 0.00006
    if same:
        agree += 1
    else:
        problems.append(member + ": log and row differ")
problems += [member + ": no row" for member in texts]
print("rows %d, logs that agree %d, tries without an outcome %d, wrong or missing %d" % (len(rows), agree, without_end, len(problems)))
print("\n".join(problems[:20]))
sys.exit(1 if problems else 0)
