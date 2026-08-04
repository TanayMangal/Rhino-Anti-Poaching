"""
Routing graph built on the ACTUAL OSM road network plus explicit off-road links.

Nodes:
  - every OSM road vertex (deduplicated by rounding coordinates); shared
    vertices act as junctions.
  - every grid-cell centroid (the routable set of bases and candidates).

Edges (weighted by travel TIME in hours):
  - road edges: consecutive vertices of an OSM way, at a class-dependent speed.
  - access links: each cell centroid <-> its nearest road vertex, at off-road
    speed (pan speed if the cell is on the salt pan).
  - off-road links: adjacent cell centroids (<= LINK_KM apart), at off-road
    speed, so patrols may move cross-country where no road exists.

This replaces the earlier 8-connected lattice, which only *coloured* cells as
roads. Here a route follows real road geometry and pays a realistic penalty to
leave it.
"""
import json, math, heapq
import numpy as np
from matplotlib.path import Path as _MplPath
from real_model import haversine, build_model

# road-class speeds (km/h) -- graded park roads, conservative
ROAD_SPEED = {"primary": 70, "primary_link": 45, "secondary": 60,
              "tertiary": 45, "tertiary_link": 35, "unclassified": 35,
              "road": 35, "track": 25, "service": 25}
OFFROAD_SPEED = 32.0
PAN_SPEED = 15.0
LINK_KM = 7.6          # adjacent-cell off-road link threshold
ROUND = 5              # coord rounding for junction detection


def _key(lon, lat):
    return (round(lon, ROUND), round(lat, ROUND))


def build_routing_graph(m):
    cells = m["cells"]
    # ---- road vertices ----
    node_xy = []          # list of (lon,lat)
    node_id = {}          # key -> id

    def get_node(lon, lat):
        k = _key(lon, lat)
        i = node_id.get(k)
        if i is None:
            i = len(node_xy); node_id[k] = i; node_xy.append((lon, lat))
        return i

    adj = []              # adj[i] = list of (j, hours)

    def ensure(i):
        while len(adj) <= i:
            adj.append([])

    def add_edge(a, b, hrs):
        ensure(a); ensure(b)
        adj[a].append((b, hrs)); adj[b].append((a, hrs))

    # ---- salt-pan polygon (drawn Salt.geojson) used as the pan authority ----
    pan_paths = [_MplPath(np.asarray(ring)) for ring in m.get("pan", [])]

    def _in_pan_pt(lon, lat):
        return any(pp.contains_point((lon, lat)) for pp in pan_paths)

    # ---- roads: collect raw edges, then apply a pan penalty after nodes exist ----
    road_edges = []                     # (a, b, dist_km, class_speed)
    for coords, hw in m["roads"]:
        spd = ROAD_SPEED.get(hw, 35)
        prev = None
        for lon, lat in coords:
            nid = get_node(lon, lat)
            if prev is not None:
                d = haversine(node_xy[prev][0], node_xy[prev][1], lon, lat)
                if d > 0:
                    road_edges.append((prev, nid, d, spd))
            prev = nid
    n_road_nodes = len(node_xy)

    # which road vertices lie on the salt pan?
    road_pan = np.zeros(n_road_nodes, bool)
    if pan_paths:
        pts = np.asarray(node_xy[:n_road_nodes])
        for pp in pan_paths:
            road_pan |= pp.contains_points(pts)
    # driving on the pan surface (soft soda/salt) is slow regardless of road class
    for a, b, d, spd in road_edges:
        if road_pan[a] and road_pan[b]:
            spd = min(spd, PAN_SPEED)
        add_edge(a, b, d / spd)

    # ---- cell pan membership: Model-1 flag OR inside the drawn pan polygon ----
    cell_pan = [bool(c["pan"]) or _in_pan_pt(c["lon"], c["lat"]) for c in cells]

    # ---- cell-centroid nodes ----
    cell_node = []
    for c in cells:
        nid = get_node(c["lon"], c["lat"])
        ensure(nid)
        cell_node.append(nid)

    # ---- access links: each cell -> nearest road vertex ----
    road_pts = node_xy[:n_road_nodes]
    for ci, c in enumerate(cells):
        best, bd = None, 1e18
        clon, clat = c["lon"], c["lat"]
        for ri in range(n_road_nodes):
            rlon, rlat = road_pts[ri]
            if abs(rlon - clon) > 0.06 or abs(rlat - clat) > 0.06:
                continue
            d = haversine(clon, clat, rlon, rlat)
            if d < bd:
                bd, best = d, ri
        if best is None:
            for ri in range(n_road_nodes):
                rlon, rlat = road_pts[ri]
                d = haversine(clon, clat, rlon, rlat)
                if d < bd:
                    bd, best = d, ri
        if best is not None:
            spd = PAN_SPEED if (cell_pan[ci] or road_pan[best]) else OFFROAD_SPEED
            add_edge(cell_node[ci], best, bd / spd)

    # ---- off-road links between adjacent cells ----
    for a in range(len(cells)):
        ca = cells[a]
        for b in range(a + 1, len(cells)):
            cb = cells[b]
            d = haversine(ca["lon"], ca["lat"], cb["lon"], cb["lat"])
            if d <= LINK_KM:
                spd = PAN_SPEED if (cell_pan[a] or cell_pan[b]) else OFFROAD_SPEED
                add_edge(cell_node[a], cell_node[b], d / spd)
    ensure(len(node_xy) - 1)
    return {"node_xy": node_xy, "adj": adj, "cell_node": cell_node,
            "n_road_nodes": n_road_nodes, "cell_pan": cell_pan}


def dijkstra_pred(adj, src):
    dist = {src: 0.0}; prev = {src: None}; pq = [(0.0, src)]
    while pq:
        d, u = heapq.heappop(pq)
        if d > dist.get(u, 1e18):
            continue
        for v, w in adj[u]:
            nd = d + w
            if nd < dist.get(v, 1e18):
                dist[v] = nd; prev[v] = u; heapq.heappush(pq, (nd, v))
    return dist, prev


def path_between(prev, dst):
    out = []
    while dst is not None:
        out.append(dst); dst = prev.get(dst)
    return out[::-1]


if __name__ == "__main__":
    import time
    m = build_model()
    t0 = time.time()
    g = build_routing_graph(m)
    print(f"graph built in {time.time()-t0:.1f}s: "
          f"{len(g['node_xy'])} nodes ({g['n_road_nodes']} road), "
          f"{sum(len(a) for a in g['adj'])//2} edges")
    # sanity: base-to-base time, and how much of a path is on road
    bc = [b["cell"] for b in m["bases"]]
    src = g["cell_node"][bc[0]]
    dist, prev = dijkstra_pred(g["adj"], src)
    for k in range(1, len(bc)):
        dst = g["cell_node"][bc[k]]
        pth = path_between(prev, dst)
        onroad = sum(1 for nid in pth if nid < g["n_road_nodes"])
        print(f"  {m['bases'][0]['name'][:10]} -> {m['bases'][k]['name'][:10]}: "
              f"{dist.get(dst,float('nan')):.2f} h, {len(pth)} nodes, "
              f"{100*onroad/max(len(pth),1):.0f}% on road")
