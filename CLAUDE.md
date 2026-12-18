# CLAUDE.md

## What this is

STLPlanning (Sun, Chen, Mitra, Fan, "Multi-Agent Motion Planning From Signal Temporal Logic
Specifications", RA-L 2022, arXiv:2201.05247): a pure-Python planner that encodes an STL
specification for one or more agents as a MILP over piecewise-linear (PWL) reference paths with
time stamps, and solves it with Gurobi. The paper's Table I reports run times on eight benchmarks
(stlcg-1/2, doorpuzzle-1/2, rover-1/2, wall-1/2), all bundled as scripts.

## Layout

- `PWLPlan.py` - the method. `Node(op, deps, info)` builds the STL tree (`mu`, `negmu`, `and`, `or`,
  `F`, `A`, `U`, `BF`); `handleSpecTree` turns it into an AND-OR tree of linear constraints per PWL
  segment (`always`, `eventually`, `until`, `mu`, `negmu`, ...); `gen_CDTree_constraints` adds one
  binary per OR child with big-M (`M = 1e3`); `add_velocity_constraints` (L1 speed via `abs_`),
  `add_time_constraints`, `add_mutual_clearance_constraints` (pairwise segment separation);
  `plan(x0s, specs, bloat, num_segs, tmax, vmax, MIPGap, tasks, hard_goals)` minimises the sum of
  arrival times and returns `[[x, t], ...]` per agent (or `[None]`).
- `run_<benchmark>.py` - one script per benchmark: builds polytopes (`A x <= b`) and the spec, calls
  `plan`, then `vis.vis` plots the regions (pypoman) and the paths and calls `plt.show()`.
- `vis.py` - matplotlib plot.

## Build / run (upstream)

`pip install numpy matplotlib pypoman` (+ `libgmp-dev`) and a licensed Gurobi (`gurobipy`), then
`python run_stlcg-1.py`. Opens a window; writes `test.lp` in the cwd.

## Docker (replication)

- `Dockerfile` - `python:3.10-slim-bookworm`, numpy 1.26.4, matplotlib 3.8.4, pycddlib 2.1.7,
  pypoman 1.1.0, highspy 1.7.2. No Gurobi.
- `docker/shim/gurobipy.py` - open stand-in for the gurobipy subset used here (Model, addVar(s),
  addConstr(s), `abs_` linearised exactly with one binary and big-M `STL_ABS_BIGM=1e3`, MIPGap,
  IntFeasTol, NumBinVars, Var.X) that solves with HiGHS. On `PYTHONPATH`, so upstream code runs
  unchanged. `STL_TIME_LIMIT` (default 600 s) bounds each solve; the incumbent is returned on timeout.
- `docker/run_demo.py` - runs selected `run_*.py` scripts with runpy (plt.show -> PNG), captures the
  `plan()` call and checks the plans independently: start, time order, tmax, L1 speed, hard goals,
  the STL spec on a 5 ms grid of the PWL trajectory, rover-2 tasks, inter-agent distance. Prints
  `[demo] RESULT: PASS|FAIL`. Outputs in `$STL_OUTPUT_DIR` or a temp dir.

```
docker build -t osrr/sundw2014__stlplanning:demo .
docker run --rm --cpus=3 osrr/sundw2014__stlplanning:demo                 # stlcg-1/2
docker run --rm --cpus=3 osrr/sundw2014__stlplanning:demo python3 docker/run_demo.py wall-1 rover-2
```

HiGHS is much slower than Gurobi on the larger benchmarks (see the replication log).
