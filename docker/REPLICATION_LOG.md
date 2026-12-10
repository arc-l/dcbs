---
venue: IROS
year: 2023
repo: arc-l__dcbs
url: https://github.com/arc-l/dcbs
commit: a661dfc
paper: Efficient Heuristics for Multi-Robot Path Planning in Crowded Environments
languages: C++, Python
ros: none
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/CMakeLists.txt, docker/run_benchmark.py
base_image: ubuntu:22.04
gpu_required: "no"
data: bundled maps (map/*.map) + downloaded DDM sub-problem databases from arc-l/ddm (14 .db files, ~42 MB) + OR-tools 9.5 C++ binary; instances generated (seeded random)
demo: "headless mini-benchmark: globally dense random instances on 20x20 empty, warehouse (24x18) and lak103f (24x24) with ECBS(w=1.5)/DDM/DCBS, and locally dense corner-block rearrangement on 20x20 with ECBS/DDM/DCBS/SCBS; 3 instances per point, 20 s limit, every plan validated"
run_command: docker build --progress=plain -t osrr/arc-l__dcbs:demo . && docker run --rm --name osrr_dcbs osrr/arc-l__dcbs:demo
result: success
result_detail: "78 runs in 91 s, 0 invalid plans; globally dense solved ECBS 10/18, DDM 16/18, DCBS 14/18 (DCBS MKPN/LB 1.6-1.9 vs DDM 4.8-7.8); locally dense ECBS 0/6, DDM 5/6, DCBS 3/6, SCBS 6/6 (0.03-0.17 s, MKPN/LB 2.6-2.9); 60 s/5-instance run: DCBS 25/30 vs ECBS 24/30, SCBS 8/10 vs ECBS 0/10; PASS"
fixes: own CMakeLists in docker/ (upstream requires exactly Python 3.6 and hardcodes /usr/local/lib/libortools.so without include path); OR-tools pinned to v9.5 (old StarGraph/MaxFlow API); DDM databases (loaded by relative path data/ddm-database/ and database/, not in repo) fetched from arc-l/ddm@e3acd44; C++ per-expansion stdout discarded; new benchmark/validator script because the upstream drivers need unbundled ./instances/*.json and LaTeX
image_size: 1.03 GB
build_minutes: 2
work_minutes: 50
date: "2026-12-05"
---

## Summary
The repo implements DCBS (ECBS plus DDM database conflict resolution, C++ class `DDECBS`) and SCBS (greedy start/goal sparsification, then unlabeled min-cost-flow moves plus ECBS), along with the ECBS, DDM, CBDFS and HCA/WHCA baselines. The solvers are C++ exposed to Python through pybind11 (`Grids`, `MAPF`).

The repo has no README and no Docker files, so I added an Ubuntu 22.04 image. It uses OR-tools 9.5 (the code needs the old flow API) and the DDM databases from the arc-l/ddm repo, which this repo does not contain but DDM and DCBS need at runtime.

The default container runs a headless mini-benchmark of the paper's two experiment classes, on the bundled maps with seeded random instances. It checks every plan for collisions and goals and prints success, run time, and makespan and SOC ratios to lower bounds. It took 1.5 min.

The results reproduce the paper's qualitative claims:
- DCBS scales to densities where ECBS starts to time out.
- DCBS solution quality is far better than DDM's (MKPN/LB about 1.6-1.9 vs 5-8).
- On locally dense rearrangement instances, ECBS fails, while SCBS solves them in a fraction of a second.

## Repository
- Single commit a661dfc ("first"). `CMakeLists.txt` builds `Grids` and `MAPF`. `cpp/mapf/` holds the solvers (`ecbs`, `ddm`, `ddecbs`=DCBS, `greedy`, `maxflow`=FlowBasedUMRPP with OR-tools, `cbdfs`, `hca`, `whca`, `wrapper.cpp`). `map/` holds 25 grid maps.
- Python drivers: `debugger.py` (`benchmarkMRPP`, instance generators), `plot_hist.py` (`test_converge` with DDECBS, and `main()` with the full SCBS pipeline), `test_umapf.py`, `visualize.py`, `MCP.py`. All of them read `./instances/<type>/agentsN_k.json`, which is not in the repo. The plotting scripts set `text.usetex=True`.
- Paper (arXiv 2306.14409) settings: ECBS w=1.5, a 60 s limit, 20 instances per point.
  - Maps: 20x20 empty (200-280 robots), warehouse (180-210), lak103 (100-180).
  - DCBS variants: NOC=20, POC=10% and w2=2.
  - SCBS with rho*=50%/60% on corner-dense "rearrangement" and Gaussian instances.

## Steps
1. Read the build files and drivers.
   - Upstream CMake uses `find_package(Python3 3.6 EXACT)` and links `/usr/local/lib/libortools.so` but gives no OR-tools include path.
   - `maxflow.cpp` uses `operations_research::StarGraph`, `MaxFlow(&graph,...)` and `MinCostFlow(&graph)`. Those are from the old ebert_graph API, so I pinned OR-tools v9.5 (the Dec 2022 C++ binary for Ubuntu 22.04), which is contemporary with the code (Feb 2023).
2. Found that `DDM::load_database()` reads `data/ddm-database/2x3-*.db` and `database/3x3-obs-*.db` relative to the working directory. These files are absent here and present in `arc-l/ddm` (`DDM/DDM/database/`). The Dockerfile downloads them at commit e3acd44.
3. Wrote `docker/CMakeLists.txt`. It has the same targets and sources as upstream, with any Python 3, `find_package(ortools CONFIG)` and C++20 at -O3. The first build succeeded (about 2 min including downloads; only harmless warnings).
4. Wrote `docker/run_benchmark.py`.
   - Each solver run is a forked child, killed at the time limit, with stdout sent to /dev/null: `ECBS::run` and `DDECBS::run` print a line per expansion because `info()` ignores `verbose`.
   - For ECBS, the time limit is passed through `MAPF.Problem(g,S,G,ms,5000)`. DCBS keeps its hardcoded 60 s internal limit, and the parent kills it earlier.
   - SCBS follows `plot_hist.py:main()` with both phases: `greedy(…,0.6)` for starts and goals, then `FlowBasedUMRPP.solveWeighted()` for start->sparse and sparse->goal (reversed), with ECBS in between. The three plans are concatenated.
   - Every plan is validated (4-connected moves on free cells, no vertex or swap conflicts, correct start and goal). MKPN and SOC are divided by the BFS lower bounds, matching the paper's "conservative optimality ratio".
5. The first run reported 3 "invalid" DDM plans with a goal mismatch only. `DDM::simulate` stops after `max_steps_allowed=300` and returns the partial plan as the solution. These plans are collision-free but incomplete, so the script now counts them as failures ("incomplete plan"), not invalid.
6. Changed the PASS criterion to: no invalid plans, no crashes, DCBS solves at least as many globally dense instances as ECBS, and SCBS at least as many locally dense instances as ECBS. A first version required every solver to solve at least one instance, which failed because ECBS solves no locally dense instance; that failure is the paper's point.
7. Ran the default demo (3 instances per point, 20 s limit) and an extra run closer to the paper's setting (5 instances, 60 s limit). Both gave PASS.

## Result
Default run (`docker run --rm --name osrr_dcbs osrr/arc-l__dcbs:demo`, 91 s wall, 8 parallel jobs on a 16-core host):
```
[demo] 78 solver runs, 3 instances per point, time limit 20 s, 8 parallel jobs, seed 0
[demo] map empty20: 400 free cells
[demo] map warehouse: 360 free cells
[demo] map lak103f: 293 free cells
[demo] all runs finished in 91 s
[demo] --- globally dense, map empty20 ---
[demo]   n=200 ( 50%)  ECBS   success 3/3  time   1.45s  MKPN/LB  1.28  SOC/LB  1.46
[demo]   n=200 ( 50%)  DDM    success 3/3  time   1.17s  MKPN/LB  4.82  SOC/LB  7.65
[demo]   n=200 ( 50%)  DCBS   success 3/3  time   2.00s  MKPN/LB  1.61  SOC/LB  1.81
[demo]   n=240 ( 60%)  ECBS   success 2/3  time   7.15s  MKPN/LB  1.27  SOC/LB  1.65
[demo]   n=240 ( 60%)  DDM    success 3/3  time   1.31s  MKPN/LB  6.13  SOC/LB 10.43
[demo]   n=240 ( 60%)  DCBS   success 3/3  time   7.01s  MKPN/LB  1.69  SOC/LB  2.06
[demo] --- globally dense, map warehouse ---
[demo]   n=180 ( 50%)  ECBS   success 2/3  time   3.49s  MKPN/LB  1.37  SOC/LB  1.62
[demo]   n=180 ( 50%)  DDM    success 3/3  time   1.46s  MKPN/LB  6.43  SOC/LB  9.33
[demo]   n=180 ( 50%)  DCBS   success 3/3  time   5.38s  MKPN/LB  1.78  SOC/LB  2.04
[demo]   n=200 ( 56%)  ECBS   success 0/3
[demo]   n=200 ( 56%)  DDM    success 3/3  time   1.58s  MKPN/LB  7.06  SOC/LB  9.65
[demo]   n=200 ( 56%)  DCBS   success 2/3  time   9.35s  MKPN/LB  1.93  SOC/LB  2.14
[demo] --- globally dense, map lak103f ---
[demo]   n=120 ( 41%)  ECBS   success 3/3  time   1.64s  MKPN/LB  1.44  SOC/LB  1.71
[demo]   n=120 ( 41%)  DDM    success 3/3  time   1.47s  MKPN/LB  5.60  SOC/LB  9.56
[demo]   n=120 ( 41%)  DCBS   success 3/3  time   2.41s  MKPN/LB  1.75  SOC/LB  2.08
[demo]   n=160 ( 55%)  ECBS   success 0/3
[demo]   n=160 ( 55%)  DDM    success 1/3  time   1.61s  MKPN/LB  7.79  SOC/LB 13.95
[demo]        case1: incomplete plan (not all robots reach their goals)
[demo]        case2: incomplete plan (not all robots reach their goals)
[demo]   n=160 ( 55%)  DCBS   success 0/3
[demo] --- locally dense, map empty20 ---
[demo]   n= 36 (  9%)  ECBS   success 0/3
[demo]   n= 36 (  9%)  DDM    success 3/3  time   1.37s  MKPN/LB 17.81  SOC/LB 30.43
[demo]   n= 36 (  9%)  DCBS   success 3/3  time   4.35s  MKPN/LB  1.89  SOC/LB  2.96
[demo]   n= 36 (  9%)  SCBS   success 3/3  time   0.03s  MKPN/LB  2.56  SOC/LB  3.97
[demo]   n= 64 ( 16%)  ECBS   success 0/3
[demo]   n= 64 ( 16%)  DDM    success 2/3  time   1.40s  MKPN/LB 22.16  SOC/LB 40.53
[demo]        case0: incomplete plan (not all robots reach their goals)
[demo]   n= 64 ( 16%)  DCBS   success 0/3
[demo]   n= 64 ( 16%)  SCBS   success 3/3  time   0.17s  MKPN/LB  2.90  SOC/LB  4.82
[demo] global: ECBS 10/18, DDM 16/18, DCBS 14/18
[demo] local: ECBS 0/6, DDM 5/6, DCBS 3/6, SCBS 6/6
[demo] check DCBS solves >= ECBS (global): True;  SCBS solves >= ECBS (local): True
[demo] invalid plans 0, crashed runs 0
[demo] RESULT: PASS

real	1m31.584s
user	0m0.018s
sys	0m0.013s
```
Run with `-e DEMO_CASES=5 -e DEMO_TIMEOUT=60` (4m54s):
```
[demo]   n=200 ( 50%)  ECBS   success 5/5  time   1.23s  MKPN/LB  1.28  SOC/LB  1.45
[demo]   n=200 ( 50%)  DDM    success 5/5  time   1.03s  MKPN/LB  4.87  SOC/LB  7.81
[demo]   n=200 ( 50%)  DCBS   success 5/5  time   1.75s  MKPN/LB  1.59  SOC/LB  1.80
[demo]   n=240 ( 60%)  ECBS   success 5/5  time   6.20s  MKPN/LB  1.34  SOC/LB  1.65
[demo]   n=240 ( 60%)  DDM    success 5/5  time   1.16s  MKPN/LB  5.87  SOC/LB  9.74
[demo]   n=240 ( 60%)  DCBS   success 5/5  time   6.34s  MKPN/LB  1.70  SOC/LB  1.95
[demo]   n=180 ( 50%)  ECBS   success 5/5  time   3.43s  MKPN/LB  1.35  SOC/LB  1.61
[demo]   n=180 ( 50%)  DDM    success 5/5  time   1.46s  MKPN/LB  6.44  SOC/LB  8.83
[demo]   n=180 ( 50%)  DCBS   success 5/5  time   4.25s  MKPN/LB  1.72  SOC/LB  1.92
[demo]   n=200 ( 56%)  ECBS   success 4/5  time  10.49s  MKPN/LB  1.31  SOC/LB  1.70
[demo]   n=200 ( 56%)  DDM    success 4/5  time   1.42s  MKPN/LB  6.68  SOC/LB 11.00
[demo]        case4: incomplete plan (not all robots reach their goals)
[demo]   n=200 ( 56%)  DCBS   success 5/5  time  10.37s  MKPN/LB  1.72  SOC/LB  2.04
[demo]   n=120 ( 41%)  ECBS   success 5/5  time   1.81s  MKPN/LB  1.44  SOC/LB  1.62
[demo]   n=120 ( 41%)  DDM    success 5/5  time   1.25s  MKPN/LB  6.12  SOC/LB  9.37
[demo]   n=120 ( 41%)  DCBS   success 5/5  time   2.77s  MKPN/LB  1.85  SOC/LB  2.02
[demo]   n=160 ( 55%)  ECBS   success 0/5
[demo]   n=160 ( 55%)  DDM    success 0/5
[demo]        case0: incomplete plan (not all robots reach their goals)
[demo]        case1: incomplete plan (not all robots reach their goals)
[demo]        case2: incomplete plan (not all robots reach their goals)
[demo]        case3: incomplete plan (not all robots reach their goals)
[demo]        case4: incomplete plan (not all robots reach their goals)
[demo]   n=160 ( 55%)  DCBS   success 0/5
[demo]   n= 36 (  9%)  ECBS   success 0/5
[demo]   n= 36 (  9%)  DDM    success 5/5  time   0.89s  MKPN/LB 17.82  SOC/LB 34.24
[demo]   n= 36 (  9%)  DCBS   success 4/5  time   9.44s  MKPN/LB  1.83  SOC/LB  2.88
[demo]   n= 36 (  9%)  SCBS   success 5/5  time   9.15s  MKPN/LB  2.55  SOC/LB  4.03
[demo]   n= 64 ( 16%)  ECBS   success 0/5
[demo]   n= 64 ( 16%)  DDM    success 4/5  time   0.94s  MKPN/LB 24.48  SOC/LB 45.87
[demo]        case0: incomplete plan (not all robots reach their goals)
[demo]   n= 64 ( 16%)  DCBS   success 0/5
[demo]   n= 64 ( 16%)  SCBS   success 3/5  time   0.22s  MKPN/LB  3.04  SOC/LB  4.75
[demo] global: ECBS 24/30, DDM 24/30, DCBS 25/30
[demo] local: ECBS 0/10, DDM 9/10, DCBS 4/10, SCBS 8/10
[demo] invalid plans 0, crashed runs 0
[demo] RESULT: PASS
```

**Comparison with the paper.** The paper's results are plots only (Figs. 4-8), so this comparison is qualitative.
- **Globally dense** (paper: "DCBS and DDM are more scalable than ECBS"; on empty and warehouse maps, DCBS succeeds almost always at 60-70 % density; on lak103, DCBS solves more than ECBS; "the suboptimality ratio of DCBS is around 1.x").
  - Here, at the denser points (empty 60 %, warehouse 56 %), DCBS solves 5/6 vs 2/3 for ECBS with a 20 s limit, and 10/10 vs 9/10 with 60 s.
  - DCBS MKPN/LB is 1.6-1.9 and SOC/LB 1.8-2.1, vs 4.8-7.8 and 7.7-14 for DDM. ECBS, when it succeeds, has the best ratios (1.3-1.5).
  - DDM is always fast (about 1 s, mostly database loading) but gives poor quality. This matches the paper's message.
  - On lak103f at 160 robots (55 %), no solver succeeded within 60 s. The paper's lak103 curves also drop at the high end (I could not read exact values from the figure).
- **Locally dense rearrangement** (paper: "ECBS struggles to solve instances with more than 36 robots. SCBS yields 100% success rate", suboptimality "around 1.x-2.x").
  - Here, ECBS solved 0/6 and 0/10 at 36 and 64 robots. SCBS solved 6/6 (20 s run) and 8/10 (60 s run), mostly in under 0.2 s.
  - SCBS MKPN/LB is 2.6-3.0 and SOC/LB 4-4.8, a bit above the paper's 1.x-2.x. The lower bound for a corner block is small, and the 20x20 grid limits how far the configuration can be sparsified; the paper uses a "sufficiently large" graph.

## How to reproduce
```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/arc-l__dcbs.git
cd arc-l__dcbs
docker build --progress=plain -t osrr/arc-l__dcbs:demo .
docker run --rm --name osrr_dcbs osrr/arc-l__dcbs:demo
# closer to the paper's setting:
docker run --rm --name osrr_dcbs -e DEMO_CASES=5 -e DEMO_TIMEOUT=60 osrr/arc-l__dcbs:demo
# Python API:
docker run --rm -it --name osrr_dcbs osrr/arc-l__dcbs:demo python3 -c "import Grids,MAPF; g=Grids.Grid('./map/warehouse.map'); print(g.getNodesSize())"
```
Build logs and run outputs were kept locally (build1.log, run1.log, run2.log, run60.log).

## Limitations / notes
- Only the variant hardcoded in `DDECBS` is tested. It switches to database repair at NOC<=20 or after 500 stagnant iterations, and accepts the repaired plan only if its makespan is below 2x the lower bound. That combines the paper's NOC=20 and w2=2 variants. The POC=10 % variant (the private `proportion` field) is not exposed to Python.
- Few instances, short limits and parallel runs on a shared host, so run times are noisy. Instances are freshly generated, because the paper's instance JSONs are not published in the repo. The Gaussian-distributed SCBS experiment (60x60) was not run.
- The upstream Python drivers were not run as-is: they need the missing `./instances` data, they need LaTeX for plotting, and their solver choices are hardcoded in commented-out lines.
- DDM returns its partial plan when it hits 300 steps. Upstream `benchmarkMRPP` only checks `solution.size() > 1`, so it would count such runs as solved. Here the validator counts them as failures.
- In 2 of the 10 locally dense instances at 64 robots, SCBS did not finish within 60 s. No time was spent finding out which stage got stuck (the flow or the ECBS stage).
- CPU only. No GPU and no learning.
