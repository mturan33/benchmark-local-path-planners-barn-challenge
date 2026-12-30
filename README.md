# Benchmark of Local Path Planners in ROS using the BARN Dataset

![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)
![ROS Version](https://img.shields.io/badge/ROS-Melodic-blue.svg)
![Python Version](https://img.shields.io/badge/Python-3.6+-brightgreen.svg)

![Comparative Results Plot](https://github.com/user-attachments/assets/22d543e7-b657-4ca0-bd57-44f9ff2dc5ee)

## Overview

This repository provides a comprehensive and reproducible framework for benchmarking local path planning algorithms within the ROS ecosystem. The primary goal is to systematically evaluate and compare the performance of classical and learning-based planners using the challenging **BARN (Benchmark for Agile Robot Navigation) dataset**.

Autonomous navigation in complex environments is a critical challenge in robotics. While numerous local planners exist, the literature often lacks standardized, quantitative comparisons that can guide researchers and practitioners. This framework addresses that gap by providing a unified testbed, automated logging tools, and analysis scripts to compare planners across a wide range of metrics.

A research paper detailing the findings from this framework is currently under review and will be published soon.

## Records of 2026

The folder [`revision_2026/`](revision_2026/) holds the records of the revised paper: eight planner configurations on all 300 maps, 2,400 runs, with logs, results, configurations and the scripts that made them. It also holds a second complete set of 2,400 runs and two checks: LfLH without the planner that runs beside it (300 maps), and TEB with a slower simulation (50 maps). The paper uses these runs. The files in `experiments/` are from 2025, and the paper does not use them.

## Key Features

-   **Reproducible Framework:** Standardized ROS/Gazebo setup for testing local planners under identical conditions across 300 unique maps.
-   **Automated Metric Collection:** Custom ROS logger nodes that automatically capture over 14 key performance metrics, including success rate, total time, path efficiency, control effort, and path smoothness.
-   **Modular Workspace Structure:** Each learning-based planner is isolated in its own Catkin workspace and Python virtual environment to manage complex and often conflicting dependencies.
-   **Analysis and Visualization Scripts:** Includes Python scripts to process raw metric data, perform statistical significance tests (Wilcoxon signed-rank test with Holm-Bonferroni correction), and generate comparative plots and heatmaps.

## Algorithms Benchmarked

The records of 2026 cover TEB, EBand, FastDWA, two DWA configurations, APPLR, LfLH (branch `LfH`) and E2E. The runs of 2025 cover the planners below, grouped into two categories:

#### Classical Planners
-   **DWA** (Dynamic Window Approach)
-   **TEB** (Timed Elastic Band)
-   **EBand** (Elastic Band)
-   **FastDWA** (A performance-optimized variant of DWA)

#### Learning-Based Planners
-   **SAC** (Soft Actor-Critic): the workspace is included, but SAC was not tested. The runs labeled SAC in the files of 2025 were made with the default DWA planner.
-   **APPLR** (Adaptive Planner Parameter Learning from Reinforcement)
-   **LfH** (Learning from Hallucination)

![Gazebo Simulation Environment](https://github.com/user-attachments/assets/52121c44-d66f-4e9b-b239-3c58913ea7f4)

## Repository Structure

The repository is organized to ensure modularity and ease of use. Each learning-based planner has a dedicated ROS workspace and Python environment to avoid dependency conflicts.

```
/
├── ws_barn_dwa_eband_teb/     # ROS workspace for core classical planners
├── ws_barn_fastdwa/           # ROS workspace for FastDWA
├── ws_barn_applr/             # ROS workspace for APPLR
├── ws_barn_lfh/               # ROS workspace for LfH
├── ws_barn_sac/               # ROS workspace for SAC
│
├── experiments/               # Main directory for running tests and analysis
│   ├── metrics/               # Raw and summarized metric CSV files are stored here
│   ├── auto_logger.py         # Script that started the runs of 2025
│   ├── metric_statistics.py   # Script for statistical analysis and heatmap generation
│   └── ...
│
└── revision_2026/             # Records and scripts of the revised paper
```

## Installation and Setup

This framework is designed for **Ubuntu 18.04 with ROS Melodic**.

#### 1. Prerequisites
-   Ubuntu 18.04
-   ROS Melodic Morenia (Desktop-Full Install recommended)
-   Python 3.6+ and `pip`

#### 2. Clone the Repository
```bash
git clone https://github.com/mturan33/benchmark-local-path-planners-barn-challenge.git 3v3
cd 3v3
```

#### 3. Setup Python Virtual Environments
Each learning-based planner requires a specific set of Python packages. We use virtual environments to keep them isolated.

```bash
# Create and activate an environment (example for SAC)
python3 -m venv venvs/sac_env
source venvs/sac_env/bin/activate

# Install the packages the planner needs. This repository holds no requirements files.
# Example requirements might include: torch, gym==0.21.0, numpy, rospkg, etc.

# Deactivate when done
deactivate
```
*Repeat this process for each learning-based planner (LfH, Applr) with the packages it needs.*

**Important Note on ROS & Python:** ROS Melodic uses Python 2 by default, but many modern RL libraries require Python 3. The provided scripts and workspaces are configured to handle this, but ensure you install system-level ROS dependencies correctly. For packages like `pyyaml` needed by ROS tools, you may need to install it for Python 2:
```bash
sudo apt-get install python-yaml
# or if using pip:
# sudo python2 -m pip install pyyaml
```

#### 4. Build ROS Workspaces
You need to build each Catkin workspace individually.

Most package folders in `ws_*/src/` are links to commits of other repositories, and a clone leaves them empty. Fill them before you build. This command lists the commit of each link of a workspace:

```bash
git ls-tree HEAD ws_barn_dwa_eband_teb/src/
```

The commits of `the-barn-challenge` belong to the BARN Challenge repository, which [`revision_2026/README.md`](revision_2026/README.md) clones.

```bash
# Example for the classical planners workspace
source /opt/ros/melodic/setup.bash
cd ws_barn_dwa_eband_teb/
catkin_make
cd ..
```
*Repeat the `catkin_make` process for every `ws_*` directory.*

## Running Experiments

#### Runs of 2026

The scripts in [`revision_2026/run/`](revision_2026/run/) made the runs of the revised paper. They need two folders, which the section "Run the planners" of [`revision_2026/README.md`](revision_2026/README.md) names. The containers are not in this repository.

| Script | Task |
|---|---|
| `make_trees.py` | makes one copy of the BARN Challenge code for each planner |
| `one.py` | makes one run of one planner on one map in its own container |
| `all8.py` | runs all eight planners map by map and repeats a run that does not count |
| `table.py` | prints the table of the planners |

The planner names are those of `run/all8.py`, and the maps have the numbers 0 to 299:

```bash
python3 one.py TEB 10 <output_folder>
python3 all8.py <output_folder> 3
```

#### Runs of 2025

`experiments/auto_logger.py` is the script of 2025 that started a planner and the metric logger for each run. It expects this repository in the home folder under the name `3v3`, and the start scripts `run_dwa.py`, `run_eband.py` and `run_teb.py`, which are not in this repository. It is kept as a record.

## Analyzing Results

The steps for the runs of 2026 are in [`revision_2026/README.md`](revision_2026/README.md). The metrics of the runs of 2025 are in `experiments/metrics/`. You can generate summary statistics and publication-ready plots using the provided analysis script.

```bash
# Navigate to the experiments directory
cd experiments/

# Run the statistical analysis script
python3 metric_statistics.py
```
This script will:
1.  Load and clean the data from all algorithm runs.
2.  Print summary tables with mean values and 95% confidence intervals.
3.  Generate and save statistical significance heatmaps (using Wilcoxon test + Holm correction) in the `statistical_results/` directory.

## How to Cite

If you use this framework, code, or results in your research, please consider citing our upcoming paper and the original BARN dataset paper.

**Our Paper Coming Soon:**
```bibtex
@article{YardimciCogurcu2025,
  title={Benchmarking Local Path Planners in ROS using the BARN Dataset},
  author={Yardimci, Mehmet Turan and Çogurcu, Yunus Emre},
  journal={Çukurova University Journal of the Faculty of Engineering},
  year={0},
  volume={0},
  number={0}
}
```

**BARN Dataset Paper:**
```bibtex
@inproceedings{perille2020benchmarking,
  title={Benchmarking Metric Ground Navigation},
  author={Perille, Daniel and Truong, Abigail and Xiao, Xuesu and Stone, Peter},
  booktitle={2020 IEEE International Symposium on Safety, Security, and Rescue Robotics (SSRR)},
  year={2020},
  organization={IEEE}
}
```

## License
This project is licensed under the MIT License.

---

For questions, contributions, or collaborations, please open an issue or contact [mehmetturan2003@gmail.com](mailto:mehmetturan2003@gmail.com).
