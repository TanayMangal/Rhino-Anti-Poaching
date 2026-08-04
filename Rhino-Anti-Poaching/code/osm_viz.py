"""Figures for the OSM-routed model: routes on real roads + budget curve."""
import json
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as MplPoly
from matplotlib.collections import PatchCollection, LineCollection
from matplotlib.lines import Line2D
from real_viz import _rings, _cell_patches, _draw_base_layers, _ASPECT, _XLIM, _YLIM, BASE_COLORS


def plot_routes(m, res, path):
    cells = m["cells"]
    fig, ax = plt.subplots(figsize=(13, 5.6))
    patches, vals = _cell_patches(cells, "reward")
    pc = PatchCollection(patches, cmap="magma", alpha=0.92)
    pc.set_array(vals); ax.add_collection(pc)
    fig.colorbar(pc, ax=ax, fraction=0.03, pad=0.02, label="Reward (poaching risk x habitat)")
    _draw_base_layers(ax, m, roads=True)
    handles = []
    for k, (b, r) in enumerate(res["routes"].items()):
        col = BASE_COLORS[k % len(BASE_COLORS)]
        xy = np.array(r["path_xy"])
        if len(xy):
            ax.plot(xy[:, 0], xy[:, 1], "-", color=col, lw=1.7, alpha=0.95, zorder=9)
        b0 = m["bases"][k]
        ax.plot(b0["lon"], b0["lat"], "^", ms=14, mfc=col, mec="k", mew=1.5, zorder=11)
        handles.append(Line2D([0], [0], color=col, lw=2.4,
                       label=f"{b.replace(' Rest Camp','').replace(' Camp','')}: "
                             f"{r['hours']:.1f} h, stop-rew {r['stop_reward']:.1f}"))
    handles += [
        Line2D([0],[0], marker="o", color="w", mfc="#00b3d6", mec="k", ms=8, label="waterhole"),
        Line2D([0],[0], marker="s", color="w", mfc="#ffd400", mec="k", ms=9, label="gate"),
        Line2D([0],[0], color="#5fa8ff", lw=2, label="OSM road"),
        Line2D([0],[0], marker="^", color="w", mfc="gray", mec="k", ms=11, label="ranger base"),
    ]
    ax.set_xlim(*_XLIM); ax.set_ylim(*_YLIM); ax.set_aspect(_ASPECT)
    ax.set_xlabel("Longitude"); ax.set_ylabel("Latitude")
    # legend placed below the map so it never overlaps the data
    ax.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.5, -0.14),
              fontsize=8.5, framealpha=0.95, ncol=5, columnspacing=1.2,
              handletextpad=0.5)
    fig.savefig(path, dpi=150, bbox_inches="tight"); plt.close(fig)


def plot_budget_curve(exp, path, avail):
    bud = exp["budget"]
    xs = sorted(int(k) for k in bud)
    trav = [bud[str(x)]["trav"] for x in xs]
    pct = [100*t/avail for t in trav]
    fig, ax = plt.subplots(figsize=(5.4, 3.4))
    ax.plot(xs, pct, "o-", color="#0b6e4f", lw=2)
    for x, p in zip(xs, pct):
        ax.annotate(f"{p:.0f}%", (x, p), textcoords="offset points", xytext=(0, 7),
                    ha="center", fontsize=8)
    ax.set_xlabel("Time budget per patrol (h)")
    ax.set_ylabel("Traversed risk-reward captured (%)")
    ax.grid(alpha=0.3); ax.set_ylim(0, max(pct)*1.18)
    fig.tight_layout(); fig.savefig(path, dpi=150, bbox_inches="tight"); plt.close(fig)


if __name__ == "__main__":
    from real_model import build_model
    from osm_routing import build_routing_graph
    from osm_solver import solve, topk_coverage
    m = build_model(); g = build_routing_graph(m)
    res = solve(m, g, budget_h=8, time_limit_s=20)
    plot_routes(m, res, "data/osm_routes.png")
    exp = json.load(open("data/experiments.json"))
    plot_budget_curve(exp, "data/budget_curve.png", exp["available"])
    # dump the canonical main-plan numbers so Table 1 exactly matches this figure
    cov = topk_coverage(m, res)
    mainplan = {
        "total_trav": res["total_trav_reward"], "total_stop": res["total_stop_reward"],
        "total_hours": res["total_hours"], "available": res["reward_available"],
        "coverage": {str(k): v[0] for k, v in cov.items()},
        "per_patrol": {k.split()[0]: {"hours": round(r["hours"], 1),
                        "stop": round(r["stop_reward"], 1),
                        "trav": len(r["traversed"])} for k, r in res["routes"].items()},
        "trav_union": len(res["trav_cov"]),
    }
    json.dump(mainplan, open("data/mainplan.json", "w"), indent=2)
    print("wrote figures + data/mainplan.json;",
          f"trav={mainplan['total_trav']:.1f} stop={mainplan['total_stop']:.1f}")
