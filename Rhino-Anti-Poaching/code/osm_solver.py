"""TOP solver on the real OSM graph, using SciPy C-based multi-source Dijkstra."""
import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra
from ortools.constraint_solver import pywrapcp, routing_enums_pb2
from osm_routing import build_routing_graph

RSCALE = 1_000_000
TSCALE = 3600
_PREP = {}


def prep(m, g):
    """Precompute all-cell-source shortest paths on the OSM graph (once)."""
    if id(g) in _PREP:
        return _PREP[id(g)]
    N = len(g["node_xy"])
    rows, cols, data = [], [], []
    for u, nbrs in enumerate(g["adj"]):
        for v, w in nbrs:
            rows.append(u); cols.append(v); data.append(w)
    csr = csr_matrix((data, (rows, cols)), shape=(N, N))
    cells = m["cells"]
    cell_gnode = np.array([g["cell_node"][i] for i in range(len(cells))])
    dist, pred = dijkstra(csr, directed=False, indices=cell_gnode,
                          return_predecessors=True)
    # nearest cell for each graph node (for traversed scoring)
    cxy = np.array([[c["lon"], c["lat"]] for c in cells])
    nx = np.array(g["node_xy"]); nmap = np.empty(N, int)
    for s in range(0, N, 4000):
        ch = nx[s:s+4000]
        d = ((ch[:, None, 0]-cxy[None, :, 0])**2 + (ch[:, None, 1]-cxy[None, :, 1])**2)
        nmap[s:s+4000] = d.argmin(axis=1)
    out = {"dist": dist, "pred": pred, "cell_gnode": cell_gnode, "nmap": nmap}
    _PREP[id(g)] = out
    return out


def dtime(P, a, b):
    return P["dist"][a, P["cell_gnode"][b]]


def cell_path_nodes(P, a, b):
    """Graph-node path from cell a to cell b via predecessors of source a."""
    pr = P["pred"][a]; t = P["cell_gnode"][b]; out = []
    while t != -9999 and t >= 0:
        out.append(t)
        if t == P["cell_gnode"][a]:
            break
        t = pr[t]
    return out[::-1]


def select_candidates(cells, sel, top_n, min_reward=0.05):
    idx = [i for i in range(len(cells)) if sel[i] >= min_reward]
    idx.sort(key=lambda i: sel[i], reverse=True)
    return idx if top_n is None else idx[:top_n]


def solve(m, g, budget_h=8.0, vehicle_bases=None, top_n=130, time_limit_s=15,
          seed=0, sel=None, min_reward=0.05):
    cells = m["cells"]; P = prep(m, g)
    true_r = [c["reward"] for c in cells]
    if sel is None:
        sel = true_r
    if vehicle_bases is None:
        vehicle_bases = [b["name"] for b in m["bases"]]
    byname = {b["name"]: b for b in m["bases"]}
    ubases = list(dict.fromkeys(vehicle_bases))
    base_cell = {nm: byname[nm]["cell"] for nm in ubases}
    ucells = [base_cell[nm] for nm in ubases]
    cand = [i for i in select_candidates(cells, sel, top_n) if i not in set(ucells)]
    node_cells = ucells + cand
    idx_of = {c: k for k, c in enumerate(node_cells)}
    n = len(node_cells)
    D = np.array([[dtime(P, a, b) for b in node_cells] for a in node_cells])

    starts = [idx_of[base_cell[nm]] for nm in vehicle_bases]
    mgr = pywrapcp.RoutingIndexManager(n, len(vehicle_bases), starts, list(starts))
    routing = pywrapcp.RoutingModel(mgr)

    def cb(a, b):
        return int(round(D[mgr.IndexToNode(a), mgr.IndexToNode(b)] * TSCALE))
    t = routing.RegisterTransitCallback(cb)
    routing.SetArcCostEvaluatorOfAllVehicles(t)
    routing.AddDimension(t, 0, int(round(budget_h*TSCALE)), True, "Time")
    for k in range(len(ubases), n):
        routing.AddDisjunction([mgr.NodeToIndex(k)], int(sel[node_cells[k]]*RSCALE))

    p = pywrapcp.DefaultRoutingSearchParameters()
    p.first_solution_strategy = routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
    p.local_search_metaheuristic = routing_enums_pb2.LocalSearchMetaheuristic.GUIDED_LOCAL_SEARCH
    p.time_limit.FromSeconds(time_limit_s)
    sol = routing.SolveWithParameters(p)
    if sol is None:
        raise RuntimeError("no solution")

    routes = {}; trav_cov = set(); stop_cov = set(); tot_h = 0.0
    for v in range(len(vehicle_bases)):
        nm = vehicle_bases[v]; idx = routing.Start(v); stops=[]; hrs=0.0
        while not routing.IsEnd(idx):
            stops.append(node_cells[mgr.IndexToNode(idx)])
            nxt = sol.Value(routing.NextVar(idx))
            hrs += D[mgr.IndexToNode(idx), mgr.IndexToNode(nxt)]; idx = nxt
        stops.append(node_cells[mgr.IndexToNode(idx)])
        path_xy=[]; trav=set()
        for a_c, b_c in zip(stops[:-1], stops[1:]):
            seg = cell_path_nodes(P, a_c, b_c)
            for nid in (seg if not path_xy else seg[1:]):
                path_xy.append(g["node_xy"][nid]); trav.add(int(P["nmap"][nid]))
        key = nm if nm not in routes else nm + " (2)"
        uniq_stops = set(stops)   # base appears at start and end; count each cell once
        routes[key] = {"stops": stops, "path_xy": path_xy, "traversed": trav,
                       "hours": hrs,
                       "stop_reward": sum(true_r[c] for c in uniq_stops if true_r[c] > 0),
                       "n_stops": len([c for c in uniq_stops if true_r[c] > 0])}
        for c in stops:
            if true_r[c] > 0: stop_cov.add(c)
        trav_cov |= trav; tot_h += hrs
    return {"routes": routes, "stop_cov": stop_cov, "trav_cov": trav_cov,
            "budget_h": budget_h, "total_hours": tot_h,
            "total_stop_reward": sum(true_r[c] for c in stop_cov),
            "total_trav_reward": sum(true_r[c] for c in trav_cov),
            "reward_available": sum(true_r), "candidates": cand}


def topk_coverage(m, res, ks=(25, 50, 100)):
    cells = m["cells"]
    order = sorted(range(len(cells)), key=lambda i: cells[i]["reward"], reverse=True)
    return {k: (len(set(order[:k]) & res["trav_cov"]),
                len(set(order[:k]) & res["stop_cov"])) for k in ks}
