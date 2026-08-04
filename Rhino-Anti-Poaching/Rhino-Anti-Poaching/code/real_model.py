"""
Etosha patrol routing -- REAL DATA model.

Loads the user's curated GIS layers:
  data/grid.geojson          805 real 5-km cells + Model-1 attributes
  data/park_boundary.geojson real park outline
  data/salt_pan.geojson      real Etosha Pan polygon
  data/etosha_ranger_bases.csv, etosha_gates.csv, etosha_waterholes_full.csv
  data/etosha_osm_real.geojson  real OSM roads (for the map)

Reward and cost are built from REAL Model-1 fields:
  reward = poaching_risk_score_raw * habitat_integrity_index
           (patrol priority = threat x where black rhino habitat is good;
            uses habitat resources, not sensitive rhino GPS)
  edge cost = travel TIME (hours) between adjacent cell centroids, at
           terrain speeds: main road 60, off-road 25, salt pan 15 km/h.
"""
import json, csv, math, heapq
import numpy as np

DATA = "data"


def haversine(lon1, lat1, lon2, lat2):
    R = 6371.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dphi = math.radians(lat2 - lat1); dl = math.radians(lon2 - lon1)
    a = math.sin(dphi/2)**2 + math.cos(p1)*math.cos(p2)*math.sin(dl/2)**2
    return 2*R*math.asin(math.sqrt(a))


def _centroid(geom):
    if geom["type"] == "Polygon":
        ring = geom["coordinates"][0]
    else:  # MultiPolygon
        ring = geom["coordinates"][0][0]
    xs = [p[0] for p in ring]; ys = [p[1] for p in ring]
    return sum(xs)/len(xs), sum(ys)/len(ys)


def load_cells():
    d = json.load(open(f"{DATA}/grid.geojson"))
    cells = []
    for f in d["features"]:
        p = f["properties"]
        lon, lat = _centroid(f["geometry"])
        risk = p.get("poaching_risk_score_raw")
        hab = p.get("habitat_integrity_index")
        if risk is None or hab is None:
            continue
        cells.append({
            "lon": lon, "lat": lat,
            "risk": float(risk),
            "hab": float(hab),
            "reward": float(risk) * float(hab),
            "pan": int(round(p.get("is_etosha_pan", 0) or 0)),
            "on_road": int(round(p.get("on_main_road", 0) or 0)),
            "dist_road": float(p.get("dist_to_road_km", 99) or 99),
            "ttb": float(p.get("travel_time_from_base_hours", np.nan)),
            "forage": float(p.get("forage_adequacy", np.nan)),
            "cover": float(p.get("cover_index", np.nan)),
            "emega": float(p.get("E_megafauna", np.nan)),
            "geometry": f["geometry"],
        })
    return cells


def load_points(path, name_key="name"):
    out = []
    with open(f"{DATA}/{path}") as fh:
        for row in csv.DictReader(fh):
            try:
                out.append({"name": row[name_key],
                            "lat": float(row["latitude"]),
                            "lon": float(row["longitude"]),
                            "raw": row})
            except (KeyError, ValueError):
                continue
    return out


def load_polygon(path):
    d = json.load(open(f"{DATA}/{path}"))
    g = d["features"][0]["geometry"]
    if g["type"] == "Polygon":
        return [g["coordinates"][0]]
    return [poly[0] for poly in g["coordinates"]]


def load_roads():
    d = json.load(open(f"{DATA}/etosha_osm_real.geojson"))
    lines = []
    for f in d["features"]:
        if f.get("properties", {}).get("layer") == "road" and \
           f["geometry"]["type"] == "LineString":
            lines.append((f["geometry"]["coordinates"],
                          f["properties"].get("highway", "")))
    return lines


# ---- terrain speeds (km/h) -- justified in README ----
SPEED_ROAD = 60.0
SPEED_OFF = 32.0   # calibrated so graph base->cell hours ~ Model-1 travel_time_from_base_hours
SPEED_PAN = 15.0


def cell_speed(cell):
    if cell["pan"]:
        return SPEED_PAN
    if cell["on_road"] or cell["dist_road"] < 2.5:
        return SPEED_ROAD
    return SPEED_OFF


def build_graph(cells, link_km=7.6):
    """8-neighbour adjacency on the 5-km lattice; edge cost = travel hours."""
    n = len(cells)
    adj = [[] for _ in range(n)]
    xy = [(c["lon"], c["lat"]) for c in cells]
    for i in range(n):
        for j in range(i+1, n):
            dkm = haversine(xy[i][0], xy[i][1], xy[j][0], xy[j][1])
            if dkm <= link_km:
                spd = 0.5*(cell_speed(cells[i]) + cell_speed(cells[j]))
                hrs = dkm / spd
                adj[i].append((j, hrs)); adj[j].append((i, hrs))
    return adj


def dijkstra(adj, src):
    dist = {src: 0.0}; pq = [(0.0, src)]
    while pq:
        d, u = heapq.heappop(pq)
        if d > dist.get(u, 1e18):
            continue
        for v, w in adj[u]:
            nd = d + w
            if nd < dist.get(v, 1e18):
                dist[v] = nd; heapq.heappush(pq, (nd, v))
    return dist


def dijkstra_pred(adj, src):
    """Shortest-time tree from src with predecessors for path reconstruction."""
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
    """Reconstruct node list from a dijkstra_pred tree to dst."""
    out = []
    while dst is not None:
        out.append(dst); dst = prev.get(dst)
    return out[::-1]


def nearest_cell(cells, lon, lat):
    return min(range(len(cells)),
              key=lambda i: haversine(cells[i]["lon"], cells[i]["lat"], lon, lat))


def build_model():
    cells = load_cells()
    bases = load_points("etosha_ranger_bases.csv")
    gates = load_points("etosha_gates.csv")
    waterholes = load_points("etosha_waterholes_full.csv")
    park = load_polygon("park_boundary.geojson")
    pan = load_polygon("salt_pan.geojson")
    roads = load_roads()
    adj = build_graph(cells)
    for b in bases:
        b["cell"] = nearest_cell(cells, b["lon"], b["lat"])
    return {"cells": cells, "bases": bases, "gates": gates,
            "waterholes": waterholes, "park": park, "pan": pan,
            "roads": roads, "adj": adj}


if __name__ == "__main__":
    m = build_model()
    c = m["cells"]
    print(f"cells: {len(c)}  bases: {len(m['bases'])}  gates: {len(m['gates'])}"
          f"  waterholes: {len(m['waterholes'])}  roads: {len(m['roads'])}")
    rw = [x["reward"] for x in c]
    print(f"reward  total={sum(rw):.1f}  max={max(rw):.3f}")
    deg = [len(a) for a in m["adj"]]
    print(f"graph degree  min={min(deg)} mean={sum(deg)/len(deg):.1f} max={max(deg)}")
    # ---- calibrate off-road speed vs Model-1 travel_time_from_base_hours ----
    base_cells = [b["cell"] for b in m["bases"]]
    dists = [dijkstra(m["adj"], bc) for bc in base_cells]
    mine, theirs = [], []
    for i, cell in enumerate(c):
        t = min(d.get(i, 1e9) for d in dists)
        if t < 1e8 and not math.isnan(cell["ttb"]):
            mine.append(t); theirs.append(cell["ttb"])
    mine = np.array(mine); theirs = np.array(theirs)
    print(f"base->cell hours  mine med={np.median(mine):.2f}  "
          f"Model1 med={np.median(theirs):.2f}  "
          f"corr={np.corrcoef(mine, theirs)[0,1]:.3f}")
    for b in m["bases"]:
        print(f"  base {b['name']:24s} -> cell#{b['cell']} "
              f"({c[b['cell']]['lon']:.3f},{c[b['cell']]['lat']:.3f})")
