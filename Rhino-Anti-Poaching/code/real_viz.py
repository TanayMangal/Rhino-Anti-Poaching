"""Map real routes over real Etosha geometry."""
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as MplPoly
from matplotlib.collections import PatchCollection, LineCollection
from matplotlib.lines import Line2D

BASE_COLORS = ["#e6194B", "#3cb44b", "#4363d8", "#f58231", "#911eb4", "#000075"]


def _rings(geom):
    if geom["type"] == "Polygon":
        return [geom["coordinates"][0]]
    return [p[0] for p in geom["coordinates"]]


def _cell_patches(cells, key):
    patches, vals = [], []
    for c in cells:
        for ring in _rings(c["geometry"]):
            patches.append(MplPoly(ring, closed=True)); vals.append(c[key])
    return patches, np.array(vals)


def _draw_base_layers(ax, m, roads=True):
    # park outline
    for ring in m["park"]:
        ax.add_patch(MplPoly(ring, closed=True, fill=False,
                             edgecolor="black", lw=1.6, zorder=6))
    # salt pan
    for ring in m["pan"]:
        ax.add_patch(MplPoly(ring, closed=True, facecolor="#f2f2f2",
                             edgecolor="#bdbdbd", lw=0.6, zorder=2, alpha=0.9))
    # real roads
    if roads:
        segs = [np.array(coords) for coords, _ in m["roads"]]
        ax.add_collection(LineCollection(segs, colors="#5fa8ff",
                                         linewidths=0.7, alpha=0.7, zorder=3))
    # waterholes
    wx = [w["lon"] for w in m["waterholes"]]; wy = [w["lat"] for w in m["waterholes"]]
    ax.scatter(wx, wy, s=22, c="#00b3d6", edgecolor="k", linewidth=0.4,
               marker="o", zorder=7)
    # gates
    for g in m["gates"]:
        ax.plot(g["lon"], g["lat"], "s", ms=8, mfc="#ffd400", mec="k",
                mew=1, zorder=8)


import numpy as _np
_ASPECT = 1.0 / _np.cos(_np.radians(18.98))   # true geographic aspect for Etosha
# zoomed out to show the whole park boundary + all features with margin
_XLIM = (14.24, 17.28)
_YLIM = (-19.54, -18.43)


def plot_surfaces(m, path):
    cells = m["cells"]
    # stack vertically so each panel keeps Etosha's true wide-short proportions
    fig, axs = plt.subplots(3, 1, figsize=(7.2, 8.4))
    for ax, key, title, cmap in [
        (axs[0], "risk", "(a) Poaching risk", "Reds"),
        (axs[1], "hab", "(b) Habitat integrity (rhino-presence proxy)", "Greens"),
        (axs[2], "reward", "(c) Reward = risk x habitat", "magma"),
    ]:
        patches, vals = _cell_patches(cells, key)
        pc = PatchCollection(patches, cmap=cmap)
        pc.set_array(vals); ax.add_collection(pc)
        fig.colorbar(pc, ax=ax, fraction=0.020, pad=0.01)
        _draw_base_layers(ax, m, roads=False)
        ax.set_title(title, fontsize=11)
        ax.set_xlim(*_XLIM); ax.set_ylim(*_YLIM)
        ax.set_aspect(_ASPECT)
        ax.set_xlabel("Longitude"); ax.set_ylabel("Latitude")
    fig.tight_layout(); fig.savefig(path, dpi=150, bbox_inches="tight"); plt.close(fig)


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
        pc_cells = r.get("path_cells", r["cells"])
        plons = [cells[i]["lon"] for i in pc_cells]
        plats = [cells[i]["lat"] for i in pc_cells]
        ax.plot(plons, plats, "-", color=col, lw=2.1, alpha=0.95, zorder=9)
        # stops (visited targets)
        slons = [cells[i]["lon"] for i in r["cells"]]
        slats = [cells[i]["lat"] for i in r["cells"]]
        ax.plot(slons, slats, ".", color=col, ms=6, zorder=10)
        ax.plot(slons[0], slats[0], "^", ms=15, mfc=col, mec="k", mew=1.6, zorder=11)
        handles.append(Line2D([0], [0], color=col, lw=2.6,
                       label=f"{b.replace(' Rest Camp','').replace(' Camp','')}: "
                             f"{r['hours']:.1f} h, reward {r['reward']:.1f}"))
    handles += [
        Line2D([0],[0], marker="o", color="w", mfc="#00b3d6", mec="k", ms=8, label="waterhole"),
        Line2D([0],[0], marker="s", color="w", mfc="#ffd400", mec="k", ms=9, label="gate"),
        Line2D([0],[0], color="#5fa8ff", lw=2, label="road (OSM)"),
        Line2D([0],[0], marker="^", color="w", mfc="gray", mec="k", ms=11, label="ranger base"),
    ]
    ax.legend(handles=handles, loc="lower left", fontsize=8.5, framealpha=0.92, ncol=2)
    ax.set_xlim(*_XLIM); ax.set_ylim(*_YLIM)
    ax.set_aspect(_ASPECT)
    ax.set_xlabel("Longitude"); ax.set_ylabel("Latitude")
    fig.tight_layout(); fig.savefig(path, dpi=150, bbox_inches="tight"); plt.close(fig)


if __name__ == "__main__":
    from real_model import build_model
    from real_solver import solve
    m = build_model(); res = solve(m, budget_h=8.0, time_limit_s=15)
    plot_surfaces(m, "data/real_surfaces.png")
    plot_routes(m, res, "data/real_routes.png")
    print("wrote data/real_surfaces.png, data/real_routes.png")
