# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

Python code for the ICRA 2023 paper "VP-STO: Via-point-based Stochastic Trajectory Optimization for Reactive Robot Behavior" (Jankowski, Brudermüller, Hawes, Calinon). It is a small, gradient-free, time-optimal trajectory optimizer: trajectories are parameterized by a few via-points, the duration is set to the minimum that respects the velocity and acceleration limits, and CMA-ES (`cma`) optimizes the via-points against a user-defined black-box loss. The package is pure NumPy, needs no GPU and has no ROS. There are no tests and no CI. The examples are the five notebooks in `examples/`.

## Install and run

```bash
pip install numpy cma            # README: pycma from git master; the PyPI release cma 3.3.0 works
pip install matplotlib shapely   # only for the notebooks
pip install .                    # package "vpsto" (setup.py, version 1.0.0)
jupyter notebook examples/
```

Minimal use (the commented-out README example uses an older API; this is the current one):
```python
from vpsto.vpsto import VPSTO, VPSTOOptions
opt = VPSTOOptions(ndof=7); opt.vel_lim = ...; opt.acc_lim = ...
sol = VPSTO(opt).minimize(lambda c: c['T'], q0, qT=qT, dqT=np.zeros(7))
pos, vel, acc = sol.get_posvelacc(np.linspace(0, sol.T_best, 1000))
```
The loss receives a dict `{'pos': (pop, N_eval, ndof), 'vel', 'acc', 'T': (pop,)}` and returns `pop` costs. With `opt.multithreading = True`, it receives one candidate at a time instead.

## Architecture

- `vpsto/obf.py`: `OBF` builds the basis matrices (`Phi`, `dPhi`, `ddPhi`) of piecewise cubic splines through via-points with given boundary positions and velocities. These are the "optimal basis functions" that minimize integrated squared acceleration.
- `vpsto/vptraj.py`: `VPTraj(ndof, N_eval, N_via, vel_lim, acc_lim)`. `get_min_duration` returns the shortest duration whose trajectory respects the limits at the evaluation points. `get_trajectory` / `get_trajectory_at_time` evaluate a via-point vector. `sample_trajectories` draws trajectories from a Gaussian prior over via-points (acceleration penalty `R`, goal penalty `Q`, optional via-point prior `mu_prior`/`P_prior`); the MPC example uses it as a predictive sampler.
- `vpsto/vpsto.py`: `VPSTOOptions` (N_via, N_eval, pop_size, sigma_init, max_iter, CMA_diagonal, ...), `VPSTO.minimize(loss, q0, dq0, qT, dqT, T)`. Each of `qT` and `dqT` can be given or left free: a free one becomes part of the optimized vector. If neither `dqT` nor `T` is given, `dqT = 0`. CMA-ES runs in a whitened space (Cholesky factor of the prior covariance), and the best via-points and duration are stored in `VPSTOSolution`. With `opt.log = True`, per-iteration candidates and losses are kept.
- CMA-ES is created without a `seed` option, so it seeds itself from the clock and runs are not reproducible through `np.random.seed`. `docker/run_demo.py` wraps `cma.CMAEvolutionStrategy` to inject a seed.
- Velocity/acceleration limits and collision losses are only evaluated at the `N_eval` points. Sampling the final trajectory more densely can show overshoots of about 0.1% and sub-millimetre corner cuts.

## Docker

`Dockerfile` (usage in its header): `python:3.11-slim-bookworm` with numpy 1.26.4, cma 3.3.0, matplotlib 3.8.2 and shapely 2.0.2. It installs the package and runs as a non-root user (`vpsto`). The default command, `docker/run_demo.py`, converts every notebook in `examples/` to a script (it drops IPython `%` magics and skips the MP4 animation cell) and runs it with `runpy` under the Agg backend. It then checks the notebook's variables, prints one PASS/FAIL line per example and ends with `[demo] RESULT: PASS|FAIL`. The checks are: 7-DoF time-optimal motion compared to the bang-bang bound; the two 2D collision-avoidance notebooks run `DEMO_TRIALS` times each (collision-free, limits, goal, success rate); the 2-link manipulator (collision-free via-point solution); biased sampling (Q and P effects); and MPC among moving obstacles over `MPC_EPISODES` random episodes (collision-free and goal-reached counts). Figures are saved as PNG to `DEMO_OUT` (default: a temporary dir).

```bash
docker build --progress=plain -t osrr/jujankowski__vp-sto:demo .
docker run --rm --name osrr_vpsto -e NVIDIA_VISIBLE_DEVICES=void osrr/jujankowski__vp-sto:demo
```
