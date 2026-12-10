#!/usr/bin/env python3
"""Headless mini-benchmark of the dcbs solvers (replication demo).

Globally dense instances (paper Sec. VI-A, Figs. 4-6): uniformly random starts/goals on
  20x20 empty grid, 24x18 warehouse map, 24x24 lak103 map;  solvers ECBS(w=1.5), DDM, DCBS.
Locally dense instances (paper Sec. VI-B, "multi-robot rearrangement"): robots packed in a
  WxW block in the corner of a 20x20 grid, goals a random permutation of the same block;
  solvers ECBS, DDM, DCBS, SCBS(rho*=60%).

PASS = no invalid plan, no crashed run, DCBS solves at least as many globally dense instances as
ECBS and SCBS at least as many locally dense instances as ECBS (the paper's claims).
Every solver run is executed in a forked child (killed at the time limit); C++ stdout is
discarded. Every returned plan is checked here: starts/goals, 4-connected moves on free cells,
no vertex or swap conflicts. Makespan/SOC are reported as ratios to the trivial lower bounds
(max / sum of single-robot BFS distances), i.e. the paper's "conservative optimality ratios".
"""
import collections
import multiprocessing as mp
import os
import sys
import time

import numpy as np

ROOT = "/dcbs" if os.path.isdir("/dcbs") else os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
os.chdir(ROOT)  # DDM databases are loaded by relative path
sys.path.insert(0, ROOT)

CASES = int(os.environ.get("DEMO_CASES", "3"))
TIMEOUT = float(os.environ.get("DEMO_TIMEOUT", "20"))
JOBS = int(os.environ.get("DEMO_JOBS", "8"))
SEED = int(os.environ.get("DEMO_SEED", "0"))

MAPS = {
    "empty20": None,                  # Grids.Grid(20, 20, [])
    "warehouse": "./map/warehouse.map",
    "lak103f": "./map/lak103f.map",
}
GLOBAL = [("empty20", [200, 240]), ("warehouse", [180, 200]), ("lak103f", [120, 160])]
GLOBAL_SOLVERS = ["ECBS", "DDM", "DCBS"]
LOCAL = [("empty20", [36, 64])]
LOCAL_SOLVERS = ["ECBS", "DDM", "DCBS", "SCBS"]


def make_graph(name):
    import Grids
    if MAPS[name] is None:
        return Grids.Grid(20, 20, [])
    return Grids.Grid(MAPS[name])


def plan_to_xy(plan):
    out = []
    for t in range(plan.size()):
        out.append([(n.pos.x, n.pos.y) for n in plan.get(t)])
    return out


def solve(map_name, solver, starts, goals, timeout, conn):
    """Child process: run one solver, send back the plan as coordinates."""
    devnull = os.open(os.devnull, os.O_WRONLY)
    os.dup2(devnull, 1)
    try:
        import MAPF
        g = make_graph(map_name)
        S = [g.getNode(x, y) for x, y in starts]
        G = [g.getNode(x, y) for x, y in goals]
        t0 = time.time()
        if solver == "ECBS":
            prob = MAPF.Problem(g, S, G, int(timeout * 1000), 5000)
            s = MAPF.ECBS(prob)
            s.solve()
            plan = plan_to_xy(s.getSolution())
        elif solver == "DDM":
            s = MAPF.DDM(g, S, G)
            s.solve()
            plan = plan_to_xy(s.getSolution())
        elif solver == "DCBS":
            s = MAPF.DDECBS(g, S, G)   # NOC<=20 (or 500 stagnant iterations) -> DDM repair, MKPN<2xLB check
            s.solve()
            plan = plan_to_xy(s.getSolution())
        elif solver == "SCBS":
            # configuration sparsification (rho*=60%): unlabeled moves starts->sparse, labeled ECBS
            # sparse->sparse, unlabeled sparse->goals (pipeline of plot_hist.py:main()).
            tmp_s = MAPF.greedy(g, S, 0.6)
            tmp_g = MAPF.greedy(g, G, 0.6)
            fs = MAPF.FlowBasedUMRPP(g, S, tmp_s)
            ps = fs.solveWeighted()
            fg = MAPF.FlowBasedUMRPP(g, G, tmp_g)
            pg = fg.solveWeighted()
            mid_s, mid_g = ps.last(), pg.last()
            prob = MAPF.Problem(g, mid_s, mid_g, int(timeout * 1000), 5000)
            s = MAPF.ECBS(prob)
            s.solve()
            pe = s.getSolution()
            if pe.size() == 0:
                plan = []
            else:
                a, b, c = plan_to_xy(ps), plan_to_xy(pe), plan_to_xy(pg.reverse())
                plan = a + b[1:] + c[1:]
        else:
            raise ValueError(solver)
        conn.send({"plan": plan, "time": time.time() - t0})
    except Exception as e:  # noqa
        conn.send({"error": repr(e)})
    conn.close()


def bfs(free, src):
    d = {src: 0}
    q = collections.deque([src])
    while q:
        x, y = q.popleft()
        for n in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
            if n in free and n not in d:
                d[n] = d[(x, y)] + 1
                q.append(n)
    return d


def check(plan, starts, goals, free):
    if not plan:
        return "empty plan"
    n = len(starts)
    if [tuple(p) for p in plan[0]] != starts:
        return "start mismatch"
    for t in range(1, len(plan)):
        prev, cur = [tuple(p) for p in plan[t - 1]], [tuple(p) for p in plan[t]]
        if len(set(cur)) != n:
            return f"vertex conflict at t={t}"
        pos_prev = {p: i for i, p in enumerate(prev)}
        for i in range(n):
            a, b = prev[i], cur[i]
            if b not in free or abs(a[0] - b[0]) + abs(a[1] - b[1]) > 1:
                return f"invalid move robot {i} t={t}"
            j = pos_prev.get(b)
            if j is not None and j != i and cur[j] == a:
                return f"swap conflict {i}<->{j} t={t}"
    if [tuple(p) for p in plan[-1]] != goals:
        return "INCOMPLETE"  # collision-free but not all robots at their goals (solver gave up)
    return None


def costs(plan, goals):
    soc, mk = 0, 0
    T = len(plan)
    for i, g in enumerate(goals):
        c = T - 1
        while c > 0 and tuple(plan[c - 1][i]) == g:
            c -= 1
        soc += c
        mk = max(mk, c)
    return mk, soc


def main():
    import Grids  # noqa: parent only needs the free cells
    rng = np.random.RandomState(SEED)
    free_cells = {}
    devnull = os.open(os.devnull, os.O_WRONLY)
    saved = os.dup(1)
    sys.stdout.flush()
    os.dup2(devnull, 1)  # Grid() prints "map name=..."
    for m in MAPS:
        g = make_graph(m)
        free_cells[m] = sorted((v.pos.x, v.pos.y) for v in g.getV())
    sys.stdout.flush()
    os.dup2(saved, 1)

    tasks = []  # (group, map, n, case, solver, starts, goals)
    for m, ns in GLOBAL:
        cells = free_cells[m]
        for n in ns:
            for k in range(CASES):
                si = rng.permutation(len(cells))[:n]
                gi = rng.permutation(len(cells))[:n]
                st, go = [cells[i] for i in si], [cells[i] for i in gi]
                for s in GLOBAL_SOLVERS:
                    tasks.append(("global", m, n, k, s, st, go))
    for m, ns in LOCAL:
        for n in ns:
            W = int(np.sqrt(n))
            block = [(x, y) for x in range(W) for y in range(W)]
            for k in range(CASES):
                st = [block[i] for i in rng.permutation(len(block))]
                go = [block[i] for i in rng.permutation(len(block))]
                for s in LOCAL_SOLVERS:
                    tasks.append(("local", m, n, k, s, st, go))

    print(f"[demo] {len(tasks)} solver runs, {CASES} instances per point, time limit {TIMEOUT:.0f} s, "
          f"{JOBS} parallel jobs, seed {SEED}")
    for m in MAPS:
        print(f"[demo] map {m}: {len(free_cells[m])} free cells")

    results = {}
    pending = list(enumerate(tasks))
    running = {}
    ctx = mp.get_context("fork")
    t_all = time.time()
    while pending or running:
        while pending and len(running) < JOBS:
            idx, (grp, m, n, k, s, st, go) = pending.pop(0)
            a, b = ctx.Pipe(duplex=False)
            p = ctx.Process(target=solve, args=(m, s, st, go, TIMEOUT, b))
            p.start()
            b.close()
            running[idx] = (p, a, time.time())
        for idx in list(running):
            p, conn, t0 = running[idx]
            res = None
            if conn.poll():
                try:
                    res = conn.recv()
                except EOFError:
                    res = {"error": f"child died (exit {p.exitcode})"}
            elif not p.is_alive():
                res = {"error": f"child died (exit {p.exitcode})"}
            elif time.time() - t0 > TIMEOUT + 5:
                p.kill()
                res = {"timeout": True}
            if res is not None:
                p.join()
                conn.close()
                res["wall"] = time.time() - t0
                results[idx] = res
                del running[idx]
        time.sleep(0.02)

    # evaluate
    agg = collections.OrderedDict()
    n_invalid = n_error = 0
    for idx, (grp, m, n, k, s, st, go) in enumerate(tasks):
        r = results[idx]
        key = (grp, m, n, s)
        a = agg.setdefault(key, {"ok": 0, "tot": 0, "time": [], "mk": [], "soc": [], "notes": []})
        a["tot"] += 1
        free = set(free_cells[m])
        if "error" in r:
            n_error += 1
            a["notes"].append(f"case{k}: error {r['error']}")
            continue
        if r.get("timeout") or not r.get("plan") or r["time"] > TIMEOUT:
            a["notes"].append(f"case{k}: timeout/no solution")
            continue
        err = check(r["plan"], st, go, free)
        if err == "INCOMPLETE":
            a["notes"].append(f"case{k}: incomplete plan (not all robots reach their goals)")
            continue
        if err:
            n_invalid += 1
            a["notes"].append(f"case{k}: INVALID ({err})")
            continue
        mk, soc = costs(r["plan"], go)
        d = [bfs(free, g)[s_] for s_, g in zip(st, go)]
        lb_mk, lb_soc = max(d), sum(d)
        a["ok"] += 1
        a["time"].append(r["time"])
        a["mk"].append(mk / max(lb_mk, 1))
        a["soc"].append(soc / max(lb_soc, 1))

    print(f"[demo] all runs finished in {time.time() - t_all:.0f} s")
    last = None
    for (grp, m, n, s), a in agg.items():
        if (grp, m) != last:
            print(f"[demo] --- {grp}ly dense, map {m} ---")
            last = (grp, m)
        dens = n / len(free_cells[m])
        line = f"[demo]   n={n:3d} ({dens:4.0%})  {s:<5}  success {a['ok']}/{a['tot']}"
        if a["ok"]:
            line += (f"  time {np.mean(a['time']):6.2f}s  MKPN/LB {np.mean(a['mk']):5.2f}"
                     f"  SOC/LB {np.mean(a['soc']):5.2f}")
        print(line)
        for note in a["notes"]:
            if "INVALID" in note or "error" in note or "incomplete" in note:
                print(f"[demo]        {note}")

    totals = collections.Counter()
    for (grp, m, n, s), a in agg.items():
        totals[(grp, s, "ok")] += a["ok"]
        totals[(grp, s, "tot")] += a["tot"]
    for grp, solvers in (("global", GLOBAL_SOLVERS), ("local", LOCAL_SOLVERS)):
        print(f"[demo] {grp}: " + ", ".join(f"{s} {totals[(grp, s, 'ok')]}/{totals[(grp, s, 'tot')]}" for s in solvers))
    # paper claims: DCBS scales better than ECBS on globally dense instances; SCBS better than ECBS
    # on locally dense ones
    c1 = totals[("global", "DCBS", "ok")] >= totals[("global", "ECBS", "ok")] and totals[("global", "DCBS", "ok")] > 0
    c2 = totals[("local", "SCBS", "ok")] >= totals[("local", "ECBS", "ok")] and totals[("local", "SCBS", "ok")] > 0
    print(f"[demo] check DCBS solves >= ECBS (global): {c1};  SCBS solves >= ECBS (local): {c2}")
    print(f"[demo] invalid plans {n_invalid}, crashed runs {n_error}")
    ok = n_invalid == 0 and n_error == 0 and c1 and c2
    print(f"[demo] RESULT: {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
