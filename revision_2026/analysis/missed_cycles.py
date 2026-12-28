"""Counts how often a planner missed its 20 Hz control cycle, in the first runs (2025) and in the runs of 2026.
usage, from the root of the repository: python3 revision_2026/analysis/missed_cycles.py"""
import re, glob, zipfile, statistics as st

FIRST = "experiments/old/%s/%s_out_world_%d_trial_1.txt"
FOLDERS = ["results_0-100_1", "results_101-300_Teb265-300_Eklenecek", "results_ai"]
NAMES = {"teb": "TEB", "eband": "EBand", "dwa": "DWA", "sac": "DWA-default"}   # "sac" was the default DWA
MISSED = re.compile(r"Control loop missed its desired rate of [\d.]+Hz\.\.\. the loop actually took ([\d.]+) seconds")


def row(name, texts):
    n = [len(MISSED.findall(t)) for t in texts]
    s = [float(x) for t in texts for x in MISSED.findall(t)]
    took = "%.3f s" % st.median(s) if s else "no missed cycle"
    print("%-22s runs %3d | runs with a missed cycle %3d | median per run %5.1f | median length %s"
          % (name, len(n), sum(x > 0 for x in n), st.median(n), took))


for short, name in NAMES.items():
    first = {}
    for folder in FOLDERS:
        for w in range(300):
            for f in glob.glob(FIRST % (folder, short, w)):
                first[w] = open(f, errors="replace").read()
    row(name + ", first runs", list(first.values()))
    with zipfile.ZipFile("revision_2026/logs/%s.zip" % name) as z:
        new = [z.read(f).decode(errors="replace") for f in z.namelist() if re.search(r"map_\d{3}\.txt$", f)]
    row(name + ", runs of 2026", new)
