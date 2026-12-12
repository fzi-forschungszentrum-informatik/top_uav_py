---
venue: IROS
year: 2023
repo: fzi-forschungszentrum-informatik__top_uav_py
url: https://github.com/fzi-forschungszentrum-informatik/top_uav_py
commit: e299c02
paper: "TOP-UAV: Open-Source Time-Optimal Trajectory Planner for Point-Masses Under Acceleration and Velocity Constraints"
languages: Python
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/run_demo.py
base_image: python:3.9-slim-bookworm
gpu_required: "no"
data: synthetic
demo: pytest tests.py (3 tests) + main.py example with the sota/basic/improved planners, trajectory limit and boundary checks, 200 random problems basic vs improved, 3-D plot saved as PNG
run_command: docker build -t osrr/fzi-forschungszentrum-informatik__top_uav_py:demo . && docker run --rm --name osrr_top_uav_py osrr/fzi-forschungszentrum-informatik__top_uav_py:demo
result: success
result_detail: "pytest 3 passed; example durations sota/basic/improved 4.5901/11.8872/7.5704 s match tests.py exactly; basic/improved trajectories respect |v|<=4, |a|<=1 and reach the goal (err <= 3 mm); 200 random problems: 0 invalid, improved <= basic always (mean -1.13 %, max -30 %); sota MPC ends 1.55 m off the goal"
fixes: none needed in upstream code; PYTHONPATH set so the demo script in docker/ finds the package; headless matplotlib (Agg) with the plot saved to a file instead of plt.show()
image_size: 457 MB
build_minutes: 2
work_minutes: 25
date: "2026-12-12"
---

## Summary

TOP-UAV is a small, pure-Python analytic planner for time-optimal 3-D point-mass trajectories under
velocity and acceleration norm limits. It has no ROS, no GPU and no neural networks. It builds on
python:3.9-slim with the exact versions pinned in `requirements.txt` and needs no changes. The upstream
`pytest` suite passes (3/3). The headless demo reproduces the `main.py` example durations exactly and
checks that the TOP-UAV trajectories (basic and improved) are feasible. It also checks, on 200 random
problems, that TOP-UAV++ ("improved") is never slower than the basic version. Result: **success**.

**How the paper was identified:** the index had no title, URL or DOI. The repository README has a
"Citation" section with the BibTeX entry `Meyer, Glock, Sayah, "TOP-UAV: Open-Source Time-Optimal
Trajectory Planner for Point-Masses Under Acceleration and Velocity Constraints", IROS 2023,
pp. 2838-2845, doi:10.1109/IROS55552.2023.10342270`. The README title matches it, and researchr.org lists
the same title and authors (MeyerGS23). Confidence is high.

## Repository

- 1 commit (`e299c02`, Jan 2024, "removed unused files"). Contents: `main.py` (example + plot),
  `tests.py` (3 pytest tests), `trajectory_generation/` (planner, about 1000 lines), and `requirements.txt`
  (UTF-16 LE with BOM: numpy 1.24.2, scipy 1.10.0, cvxpy 1.3.0, matplotlib 3.6.3, pytest 5.3.5).
- Versions: `sota` returns the per-axis lower bound with no synchronization and samples it with a cvxpy MPC.
  `basic` (TOP-UAV) synchronizes the axes with per-axis limits `v_max/sqrt(3)`, `a_max/sqrt(3)`. `improved`
  (TOP-UAV++) also tries three distorted limit sets that keep the norm limits, and keeps the fastest result.
- No Dockerfile, no data. The paper's benchmark scenarios and evaluation scripts are not in the repo.

## Steps

1. Read README, main.py, tests.py and the planner. Chose Python 3.9 because pytest 5.3.5 has assertion-rewrite
   problems on 3.10+, and all pinned wheels exist for 3.9.
2. Wrote `Dockerfile` (python:3.9-slim-bookworm, `pip install -r requirements.txt`, non-root user `demo`).
   pip decodes the UTF-16 requirements file from its BOM. The build took about 1 to 2 minutes, and all
   wheels came from PyPI.
3. Wrote `docker/run_demo.sh` (pytest, then the demo) and `docker/run_demo.py`. The first run failed with
   `ModuleNotFoundError: No module named 'trajectory_generation'`, because the script directory is `docker/`.
   Fixed with `ENV PYTHONPATH=/opt/top_uav_py`.
4. While checking the `sota` trajectory, `get_traj(0.01, 1)` crashed with
   `UnboundLocalError: local variable 'x1' referenced before assignment` (Trajectory.py:226). This is an
   upstream bug: `mpc_control` returns unassigned variables when the cvxpy status is not OPTIMAL ("Solution
   may be inaccurate"). The demo samples sota with dt=0.05, as main.py does, and that works.
5. Added an informational line showing where the sota MPC trajectory ends. It misses the goal by 1.55 m /
   1.48 m/s, which illustrates the paper's argument that the unsynchronized per-axis lower bound is not
   reachable in general.
6. Tested the run as the non-root user, and with `--user $(id -u):$(id -g) -v $PWD/out:/out -e
   DEMO_OUTPUT_DIR=/out` (PNG written; the plot looks like main.py's). pyflakes reports nothing on the demo
   script.

## Result

```
tests.py::test_sota PASSED                                               [ 33%]
tests.py::test_top_uav PASSED                                            [ 66%]
tests.py::test_top_uav_pp PASSED                                         [100%]
============================== 3 passed in 0.54s ===============================
[demo] v_max=4.0 m/s, a_max=1.0 m/s^2
[demo] sota     duration = 4.5901 s (expected 4.5901) planning time = 0.05 ms -> OK
[demo] basic    duration = 11.8872 s (expected 11.8872) planning time = 0.14 ms -> OK
[demo] improved duration = 7.5704 s (expected 7.5704) planning time = 0.24 ms -> OK
[demo] --- 2) trajectory checks (dt = 0.001 s)
[demo] basic    max|v|=1.9442 (<= 4.0) max|a|=1.0000 (<= 1.0) end pos err=1.93e-03 m end vel err=1.18e-04 m/s -> OK
[demo] improved max|v|=1.9442 (<= 4.0) max|a|=1.0000 (<= 1.0) end pos err=3.00e-03 m end vel err=1.32e-03 m/s -> OK
[demo] sota     (info) MPC trajectory in t_LB ends at p=[3.584, -1.153, 2.571] v=[0.15, -0.319, 0.571]: end pos err=1.553 m, end vel err=1.481 m/s (the unsynchronized lower bound is not reachable here)
[demo] --- 3) 200 random boundary-value problems (seed 0)
[demo] mean duration basic = 11.900 s, improved = 11.757 s, mean reduction = 1.13 % (max 29.96 %), improved faster in 12/200 cases
[demo] mean planning time basic = 0.05 ms, improved = 0.06 ms
[demo] invalid trajectories or improved slower than basic: 0/200
[demo] RESULT: PASS
```

The whole run takes about 4 s on CPU.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/fzi-forschungszentrum-informatik__top_uav_py.git
cd fzi-forschungszentrum-informatik__top_uav_py
docker build -t osrr/fzi-forschungszentrum-informatik__top_uav_py:demo .
docker run --rm --name osrr_top_uav_py osrr/fzi-forschungszentrum-informatik__top_uav_py:demo
# keep the plot:
mkdir -p out && docker run --rm --name osrr_top_uav_py -v "$PWD/out:/out" -e DEMO_OUTPUT_DIR=/out \
  --user "$(id -u):$(id -g)" osrr/fzi-forschungszentrum-informatik__top_uav_py:demo
```
Options: `-e DEMO_N_RANDOM=200 -e DEMO_SEED=0 -e DEMO_V_MAX=4 -e DEMO_A_MAX=1`.

## Limitations / notes

- The expected values are the repository's own (README quickstart example and `tests.py`). The paper's
  benchmark tables (scenario sets, flight-time gains, comparison with other planners) cannot be reproduced,
  because the repo ships neither those scenarios nor the evaluation scripts. The random-problem batch is
  this replication's own sanity check: start and end velocities are uniform within `v_max/sqrt(3)` per axis,
  and positions are uniform in [-10, 10] m. With that sampling, the distorted limit sets are often inadmissible,
  so the improvement shows in only 12/200 cases. The numbers are not comparable to the paper.
- Upstream bug (not patched): `Trajectory.MPC.mpc_control` raises UnboundLocalError when cvxpy does not
  return OPTIMAL, for example `sota` with `get_traj(0.01, ...)`. Only the `sota` baseline is affected.
- Minor upstream quirks: in main.py the unpacked variable names for a_y/a_z are swapped (cosmetic). The planner
  prints "No trajectory found red" (an argument meant for a colour library) when an axis has no solution.
- No GPU is used or needed. No training is involved.
