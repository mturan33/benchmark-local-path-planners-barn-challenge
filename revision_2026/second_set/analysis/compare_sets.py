"""Numbers of the paper that come from the second set and from the two checks.
usage, from any folder: python3 compare_sets.py

1. each planner in both sets
2. exact McNemar tests of all pairs in both sets, Holm correction
3. two planners together against the better one with its own second run
4. a planner chosen per map with one set and tested with the other set
5. LfLH without move_base, and TEB with the simulation at 0.40 times real time
Intervals: 10,000 resamples of the 300 maps; Wilson intervals for success rates."""
import csv
import itertools
import os

import numpy as np
from scipy.stats import binomtest
from statsmodels.stats.multitest import multipletests

TOP = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..")
PLANNERS = ["TEB", "LfH", "DWA-default", "APPLR", "FastDWA", "EBand", "DWA", "e2e"]
PAIRS = list(itertools.combinations(PLANNERS, 2))


def solved(*path):
    """planner -> {map: goal reached}, counted runs only; and the number of rows"""
    result, rows = {}, 0
    with open(os.path.join(TOP, *path), encoding="utf-8") as table:
        for row in csv.DictReader(table):
            rows += 1
            if row["kind"] == "counted":
                result.setdefault(row["planner"], {})[int(row["map"])] = row["outcome"] == "succeeded"
    return result, rows


def vector(runs, maps=range(300)):
    return np.array([runs[m] for m in maps])


def mcnemar(a, b):
    only_a, only_b = int((a & ~b).sum()), int((~a & b).sum())
    p = binomtest(only_a, only_a + only_b).pvalue if only_a + only_b else 1.0
    return only_a, only_b, p


sets = [solved("results", "runs_all.csv")[0], solved("second_set", "results", "runs_all_set2.csv")[0]]
one, two = [{p: vector(s[p]) for p in PLANNERS} for s in sets]
draws = np.random.default_rng(1966781).integers(0, 300, (10000, 300))

print("1. maps solved; share of maps solved in only one of the two sets")
for p in PLANNERS:
    print("%-12s first %d  second %d  at least one %d  only one %.1f %%"
          % (p, one[p].sum(), two[p].sum(), (one[p] | two[p]).sum(), 100 * (one[p] != two[p]).mean()))

print("\n2. exact McNemar test, Holm correction over 28 pairs: p in the first and the second set")
holm = [multipletests([mcnemar(s[a], s[b])[2] for a, b in PAIRS], method="holm")[1] for s in (one, two)]
for (a, b), p1, p2 in zip(PAIRS, *holm):
    note = {(1, 1): "both", (1, 0): "first set only", (0, 1): "second set only"}.get((int(p1 < 0.05), int(p2 < 0.05)), "")
    print("%-12s %-12s %.3f  %.3f  %s" % (a, b, p1, p2, note))
print("significant: first set %d, second set %d, both %d"
      % ((holm[0] < 0.05).sum(), (holm[1] < 0.05).sum(), ((holm[0] < 0.05) & (holm[1] < 0.05)).sum()))

print("\n3. one planner or the other (mean of the four combinations of runs), better planner run twice, difference")
above = 0
for a, b in PAIRS:
    pair = np.mean([x | y for x in (one[a], two[a]) for y in (one[b], two[b])], axis=0)
    twice = np.array([one[a] | two[a], one[b] | two[b]], dtype=float)
    gap = pair.mean() - twice.mean(axis=1).max()
    # the better planner is chosen again in every resample
    resampled = pair[draws].mean(axis=1) - np.maximum(twice[0][draws].mean(axis=1), twice[1][draws].mean(axis=1))
    low, high = 100 * np.percentile(resampled, (2.5, 97.5))
    above += low > 1e-9
    print("%-12s %-12s %5.1f  %5.1f  %+5.1f [%.1f, %.1f]"
          % (a, b, 100 * pair.mean(), 100 * twice.mean(axis=1).max(), 100 * gap, low, high))
print("intervals above zero: %d of 28" % above)

print("\n4. planner chosen per map with one set, tested with the other, against the better planner alone")
above = 0
for a, b in PAIRS:
    gains = []
    for choose, test in ((one, two), (two, one)):
        best, other = (a, b) if choose[a].sum() >= choose[b].sum() else (b, a)
        chosen = np.where(choose[other] & ~choose[best], test[other], test[best]).astype(float)
        gains.append(chosen - test[best])
    gain = np.mean(gains, axis=0)
    low, high = 100 * np.percentile(gain[draws].mean(axis=1), (2.5, 97.5))
    above += low > 1e-9
    print("%-12s %-12s %+5.1f [%.1f, %.1f]" % (a, b, 100 * gain.mean(), low, high))
print("intervals above zero: %d of 28; with other seeds APPLR with DWA can be above zero too" % above)

print("\n5. the two checks")
for folder, table, name, against in (("check_lflh_alone", "runs_all_alone.csv", "LfH-alone", ("LfH", "TEB")),
                                     ("check_teb_040", "runs_all_040.csv", "TEB", ("TEB",))):
    runs, tries = solved(folder, "results", table)
    maps = sorted(runs[name])
    check = vector(runs[name], maps)
    interval = binomtest(int(check.sum()), len(maps)).proportion_ci(method="wilson")
    print("%s: %d tries, solved %d of %d = %.1f %% [%.1f, %.1f]"
          % (folder, tries, check.sum(), len(maps), 100 * check.mean(), 100 * interval.low, 100 * interval.high))
    for p in against:
        for label, runs_of in zip(("first set", "second set"), sets):
            other = vector(runs_of[p], maps)
            print("   against %s, %s, %d solved: only the check %d, only the set %d, p = %.3f"
                  % ((p, label, other.sum()) + mcnemar(check, other)))
