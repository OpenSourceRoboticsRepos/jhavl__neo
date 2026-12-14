# CLAUDE.md

## What this is

Companion repository of *NEO: A Novel Expeditious Optimisation Algorithm for
Reactive Motion Control of Manipulators* (Haviland & Corke, RA-L 2021).
It contains **only the benchmark scenes** of the paper's Experiment 2
(the five hardest PR2 scenes of the MoveIt!/Trajopt motion-planning
benchmark): `examples/{bookshelf,counter,industrial_a,industrial_b,tunnel}.py`.
Each script defines `qs` (right-arm joint configurations), the cuboid
obstacles `s`, places a PR2 (`rtb.models.PR2()`) and opens the Swift browser
simulator for 5 s. The NEO controller itself is part of the Robotics Toolbox
for Python (`roboticstoolbox-python`, see its `examples/neo.py`); no controller
code is in this repo.

## Build / run (upstream)

No build. `pip install roboticstoolbox-python swift-sim` and
`python examples/bookshelf.py` (needs a browser for Swift). The scripts were
written against the 2021 toolbox: `sm.Cuboid` (now `spatialgeometry.Cuboid`)
and a 45-joint PR2 model (today's model has 31 joints).

## Architecture of the replication (docker/)

- `docker/neo_benchmark.py` runs each upstream scene script unchanged via
  `runpy` with shims: headless `swift.Swift` stub, `sm.Cuboid -> sg.Cuboid`,
  a `PR2Compat` model mapping the 45-joint vector to the 31-joint model,
  `time.sleep` no-op. It then implements NEO as in Sec. V-VI of the paper
  (QP over [qd; slack], lambda_q = 0.01, lambda_delta = 1/e, beta = 1,
  collision velocity dampers xi = 1, di = 0.3, ds = 0.05 from pybullet
  closest points of every right-arm link collision mesh, joint-limit dampers
  eta = 1, rho_i = 50 deg, rho_s = 2 deg, optional manipulability gradient
  of the 7-joint arm Jacobian (NEO_MANIP, off by default: it leaves a ~0.08
  steady-state error on the PR2), re-implemented retreat heuristic, quadprog) and solves every
  problem qs[i] -> qs[j], i < j (198 problems), target = fkine(qs[j]) of
  `r_wrist_roll_link`. Writes `results.csv` and prints per-scene success.
- `docker/run_demo.sh` is the container entry point.

## Docker

```
docker build -t osrr/jhavl__neo:demo .
docker run --rm --cpus=3 osrr/jhavl__neo:demo           # all 198 problems (~3 min, 134/198 succeed)
docker run --rm -e NEO_SCENES=tunnel osrr/jhavl__neo:demo  # quick (6 problems)
```
Env vars: `NEO_SCENES`, `NEO_DT` (0.05), `NEO_TMAX` (30 s), `NEO_MANIP` (0), `NEO_RETREAT` (0.3 m/s),
`NEO_COLL_TOL` (0.02 m), `NEO_MAX_PROBLEMS`, `NEO_OUT` (results dir).
CPU only (python:3.10-slim; roboticstoolbox 1.1.1, rtb-data 1.0.1,
spatialgeometry 1.1.0 pinned because newer versions drop / break the PR2 model).
Runs as non-root user `neo`.
