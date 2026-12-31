# Records of the 2,400 runs

Eight local planner configurations on all 300 maps of the BARN dataset, one counted run per planner and map. These are the data of the revised paper "Benchmarking Local Path Planners in ROS using the BARN Dataset".

| Planner | Goal reached | Collision | Timeout | BARN score |
|---|---|---|---|---|
| TEB | 272 | 15 | 13 | 0.422 |
| LfLH | 269 | 31 | 0 | 0.426 |
| DWA-default | 264 | 15 | 21 | 0.173 |
| APPLR | 250 | 34 | 16 | 0.296 |
| FastDWA | 242 | 40 | 18 | 0.213 |
| EBand | 241 | 43 | 16 | 0.224 |
| DWA | 240 | 49 | 11 | 0.206 |
| E2E | 224 | 74 | 2 | 0.373 |

## Files

| Path | Content |
|---|---|
| `logs/<planner>.zip` | terminal output of every counted run with a clock time on each line, and the simulation speed during the run |
| `logs/repeats.zip` | the 57 runs that are not counted: 32 repeats (`_try`) and 25 heading checks (`_check`) |
| `logs/SAC_trials.zip` | 19 trials of the SAC branch of the BARN Challenge repository with its released weights loaded; none of them reached the goal, so SAC is not in the comparison |
| `results/runs_2400.csv` | one row per counted run: outcome, time, BARN score, simulation speed |
| `results/runs_all.csv` | the same for all 2,457 runs; the column `kind` says counted, repeat or heading check |
| `results/maps_300.csv` | one row per map with the results of all planners |
| `results/positions.csv.gz` | position of the robot during every counted run |
| `results/pose_robot.csv.gz` | position and heading in the simulator beside the robot's own estimate, for the runs with this recorder |
| `results/runs_metrics.csv`, `outcomes.csv`, `metrics.csv`, `tests.json` | output of `analysis/analyze.py` |
| `configs/` | parameters of DWA, TEB and EBand |
| `run/` | scripts that started the runs |
| `second_set/` | a second complete set of 2,400 runs, see below |
| `check_lflh_alone/` | LfLH without the planner that runs beside it, 300 maps |
| `check_teb_040/` | TEB with the simulation at 0.40 times real time, 50 maps |
| `analysis/` | scripts that compute the numbers and draw Figures 3 to 8; `missed_cycles.py` counts the missed 20 Hz control cycles in the runs of 2025 and 2026; `check_logs.py` compares every log in the zip files with its row |

The files use the names of the branches of the BARN Challenge repository. `LfH` is the branch that holds LfLH, and `e2e` is E2E.

## Reproduce the numbers

```bash
git clone https://github.com/Daffan/the-barn-challenge.git analysis/the-barn-challenge
cd analysis
python3 load.py ../results/runs_2400.csv ../results/positions.csv.gz
python3 analyze.py the-barn-challenge
python3 figs.py
```

Python packages: numpy, pandas, scipy, statsmodels, matplotlib, pyyaml.

## Which run counts

The first try counts if it gave an outcome and the simulation ran at 0.70 to 0.80 times real time on average.

| Runs | Number |
|---|---|
| counted, one per planner and map | 2,400 |
| discarded tries of 10 counted runs (no outcome, or speed outside the range) | 11 |
| repeats from the first hours, made with a narrower speed range | 21 |
| heading checks on maps 0, 6 and 12 | 25 |
| all | 2,457 |

The heading checks were made on 26 December 2026, 13:22 to 13:28 UTC, after the counted runs of these three maps (12:54 to 13:02 UTC). They tested whether the robot knows its heading with every planner. The first version of this folder held the logs of these checks in place of the logs of the counted runs, in 24 files. This is corrected: every log agrees with its row in `runs_2400.csv`. No result changed; the median number of 20 Hz control cycles that TEB did not keep went from 20.5 to 21.

The runs were made in parallel, at most three at a time, and at most two on maps with more than 520 obstacles. The column `parallel` holds this limit.

## Second set and two checks

All result tables and figures of the paper except Table 5 use the first set; Table 5 compares the two sets. The three folders below were added on 30 December 2026. Each holds `logs/`, `results/` and `analysis/check_logs.py`; the tables of the runs have the columns of `runs_all.csv`, and `pose_robot_*.csv.gz` holds the position and heading of the robot in the simulator beside its own estimate during every run.

`second_set/` repeats all 2,400 runs with the same programs, parameters and rule for counted runs. `second_set/analysis/compare_sets.py` prints the comparison of the two sets, the tests of all pairs and the tests of the two checks. TEB reached the goal on 272 maps in the first set and on 271 in the second, LfLH on 269 and 268. Between 11 and 24 percent of the maps, depending on the planner, were solved in only one of the two sets. TEB or LfLH solved 97.7 percent of the maps (mean of the four combinations of runs), two runs of LfLH 96.7 percent: a difference of 1.0 percentage points with a 95 percent interval of -0.8 to 2.2. No pair of planners has an interval above zero. If one set is used to choose the planner for each map and the other set to test this choice, TEB with LfLH gains 1.8 points (0.2 to 3.7).

The method of the pair comparison was fixed on 29 December 2026 at 17:25 UTC, before the first run of the second set (17:28 UTC). The record is `second_set/METHOD_29_DECEMBER.md`; it was added on 31 December 2026, after the runs.

`check_lflh_alone/`: in the LfLH branch, `move_base` with its own local planner runs beside the learned planner. Here its velocity commands go to a topic that nobody reads, so only the learned planner drives the robot. It reached the goal on 265 of 300 maps.

`check_teb_040/`: every sixth map, with the simulation at 0.40 instead of 0.75 times real time, so that TEB has more computing time per control cycle. A run counts if the mean speed was 0.35 to 0.45. TEB reached the goal on 44 of 50 maps; on the same maps it reached it on 43 in the first set and on 44 in the second. The median number of 20 Hz control cycles that TEB did not keep was 1 per run, against 23 and 25.5.

## Run the planners

The scripts in `run/` need the folder of the clones and containers in the variable `BARN_HOME` and the folder `configs/jackal_helper` in `BARN_CONFIGS`. Apart from these two paths, one renamed function and shorter comments they are the scripts that made the runs; the part for the SAC branch, which is not in the comparison (see `logs/SAC_trials.zip`), is left out.

## Relation to the older files

The folder `experiments/` holds the runs of 2025. The paper does not use them. In those files, runs labeled SAC were made with the default DWA planner, 121 of the runs that reached the time limit have no row in the metric tables, and FastDWA, LfH and APPLR used another version of the Jackal packages.
