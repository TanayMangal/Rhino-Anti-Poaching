"""Phased experiments; each phase reloads and appends to data/experiments.json."""
import json, os, random, sys, time, statistics as st
import numpy as np
from real_model import build_model
from osm_routing import build_routing_graph
from osm_solver import solve, topk_coverage, prep, dtime, cell_path_nodes

phase = sys.argv[1] if len(sys.argv) > 1 else "base"
TL = 4
m = build_model(); g = build_routing_graph(m); cells = m["cells"]
P = prep(m, g)
true_r = [c["reward"] for c in cells]
risk = [c["risk"] for c in cells]; hab = [c["hab"] for c in cells]
avail = sum(true_r)
bases = [b["name"] for b in m["bases"]]
base_cell = {b["name"]: b["cell"] for b in m["bases"]}

JF = "data/experiments.json"
out = json.load(open(JF)) if os.path.exists(JF) else {"available": avail}


def eval_stops(vehicle_stops):
    trav = set(); hours = 0.0
    for stops in vehicle_stops:
        for a, b in zip(stops[:-1], stops[1:]):
            hours += dtime(P, a, b)
            for nid in cell_path_nodes(P, a, b):
                trav.add(int(P["nmap"][nid]))
    return sum(true_r[c] for c in trav), hours


def greedy(budget=8.0, q=0.5):
    cand = [i for i in range(len(cells)) if true_r[i] >= 0.05 and i not in base_cell.values()]
    thr = np.quantile([true_r[i] for i in cand], q)
    hot = [i for i in cand if true_r[i] >= thr]
    used = set(); vs = []
    for nm in bases:
        cur = base_cell[nm]; t = 0.0; stops = [cur]
        while True:
            opts = [(dtime(P, cur, i), i) for i in hot if i not in used]
            opts = [(dt, i) for dt, i in opts if t+dt+dtime(P, i, base_cell[nm]) <= budget]
            if not opts:
                break
            dt, nx = min(opts); t += dt; cur = nx; stops.append(nx); used.add(nx)
        stops.append(base_cell[nm]); vs.append(stops)
    return eval_stops(vs)[0]


def random_loops(budget=8.0, seeds=15):
    cand = [i for i in range(len(cells)) if true_r[i] >= 0.05 and i not in base_cell.values()]
    vals = []
    for s in range(seeds):
        rng = random.Random(s); used = set(); vs = []
        for nm in bases:
            cur = base_cell[nm]; t = 0.0; stops = [cur]; fails = 0
            while fails < 40:
                i = cand[rng.randrange(len(cand))]
                if i in used:
                    fails += 1; continue
                dt = dtime(P, cur, i)
                if t+dt+dtime(P, i, base_cell[nm]) <= budget:
                    t += dt; cur = i; stops.append(i); used.add(i); fails = 0
                else:
                    fails += 1
            stops.append(base_cell[nm]); vs.append(stops)
        vals.append(eval_stops(vs)[0])
    return st.mean(vals), st.pstdev(vals)


t0 = time.time()
if phase == "base":
    opt = solve(m, g, budget_h=8, time_limit_s=TL)
    out["optimised"] = {"trav": opt["total_trav_reward"], "stop": opt["total_stop_reward"],
                        "hours": opt["total_hours"],
                        "cov": {str(k): v for k, v in topk_coverage(m, opt).items()}}
    out["risk_only"] = {"trav": solve(m, g, budget_h=8, time_limit_s=TL, sel=risk)["total_trav_reward"]}
    out["habitat_only"] = {"trav": solve(m, g, budget_h=8, time_limit_s=TL, sel=hab)["total_trav_reward"]}
    out["greedy_hotspot"] = {"trav": greedy(8.0)}
    mn, sd = random_loops(8.0, 15); out["random"] = {"trav_mean": mn, "trav_sd": sd}
    # per-patrol detail for the main table
    out["per_patrol"] = {k: {"hours": r["hours"], "stop_reward": r["stop_reward"],
                             "n_stops": r["n_stops"], "traversed": len(r["traversed"])}
                         for k, r in opt["routes"].items()}
elif phase == "marg":
    base = out["optimised"]["trav"]; out["marginal"] = {}
    for nm in bases:
        r2 = solve(m, g, budget_h=8, time_limit_s=TL, vehicle_bases=bases + [nm])
        out["marginal"][nm] = r2["total_trav_reward"] - base
elif phase == "sens":
    out["topn"] = {}
    for nn in (80, 130, 200):
        out["topn"][str(nn)] = solve(m, g, budget_h=8, time_limit_s=TL, top_n=nn)["total_trav_reward"]
    out["budget"] = {}
    for bud in (4, 6, 8, 10, 12):
        r = solve(m, g, budget_h=bud, time_limit_s=TL)
        out["budget"][str(bud)] = {"trav": r["total_trav_reward"], "hours": r["total_hours"]}
elif phase == "robust":
    # robustness to risk-map error: perturb reward by Gaussian noise, re-solve,
    # evaluate TRUE traversed reward captured.
    base = out["optimised"]["trav"]; vals = []
    for s in range(8):
        rng = np.random.default_rng(s)
        noisy = [max(0.0, true_r[i]*(1.0 + rng.normal(0, 0.15))) for i in range(len(cells))]
        r = solve(m, g, budget_h=8, time_limit_s=TL, sel=noisy)
        vals.append(r["total_trav_reward"])
    out["robust"] = {"mean": st.mean(vals), "sd": st.pstdev(vals),
                     "min": min(vals), "max": max(vals), "clean": base,
                     "retention_pct": 100*st.mean(vals)/base}

json.dump(out, open(JF, "w"), indent=2)
print(f"phase={phase} done in {time.time()-t0:.0f}s; keys={list(out)}")
