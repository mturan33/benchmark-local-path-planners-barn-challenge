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
| `logs/repeats.zip` | tries that are not counted |
| `logs/SAC_trials.zip` | 19 trials of the SAC branch of the BARN Challenge repository with its released weights loaded; none of them reached the goal, so SAC is not in the comparison |
| `results/runs_2400.csv` | one row per counted run: outcome, time, BARN score, simulation speed |
| `results/runs_all.csv` | the same for all 2,432 tries, with a column that marks the counted ones |
| `results/maps_300.csv` | one row per map with the results of all planners |
| `results/positions.csv.gz` | position of the robot during every counted run |
| `results/pose_robot.csv.gz` | position and heading in the simulator beside the robot's own estimate, for the runs with this recorder |
| `results/runs_metrics.csv`, `outcomes.csv`, `metrics.csv`, `tests.json` | output of `analysis/analyze.py` |
| `configs/` | parameters of DWA, TEB and EBand |
| `run/` | scripts that started the runs |
| `analysis/` | scripts that compute the numbers and draw Figures 3 to 8; `missed_cycles.py` counts the missed 20 Hz control cycles in the runs of 2025 and 2026 |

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

## Run the planners

The scripts in `run/` need the folder of the clones and containers in the variable `BARN_HOME` and the folder `configs/jackal_helper` in `BARN_CONFIGS`. Apart from these two paths, one renamed function and shorter comments they are the scripts that made the runs; the part for a ninth planner that was not counted is left out.

## Relation to the older files

The folder `experiments/` holds the runs of 2025. The paper does not use them. In those files, runs labeled SAC were made with the default DWA planner, runs that reached the time limit have no row in the metric tables, and FastDWA, LfH and APPLR used another version of the Jackal packages.
