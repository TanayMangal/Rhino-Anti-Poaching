# Rhino Anti-Poaching Patrol Routing

Coverage-oriented patrol routing for rhino anti-poaching in **Etosha National Park, Namibia**, formulated as a multi-depot **Team Orienteering Problem (TOP)** and solved on the real OpenStreetMap road network.

Instead of routing patrols to *avoid* difficulty, the model routes them to *maximise the poaching risk they cover*, weighted by where rhinos are likely to be, subject to a per-patrol time budget. This repository contains the full code, input data, figures, and manuscript.

![Optimised patrol routes](figures/routes.png)

## What it does

- Reward per cell `r = ρ · h` — modelled poaching risk `ρ` times a resource-based habitat-integrity index `h` (both from an antecedent spatial model, "Model-1").
- Routing on the **actual OSM road graph** with explicit off-road links; the salt pan is penalised whether crossed on a road or off-road.
- Multi-depot TOP solved with **Google OR-Tools** guided local search; shortest paths via **SciPy** multi-source Dijkstra.
- Benchmarks against four baselines, a marginal-value analysis of adding a patrol per station, and sensitivity/robustness tests.

## Repository layout

```
code/       Python source
  real_model.py     load real grid, bases, gates, waterholes, boundary, pan
  osm_routing.py    build the OSM road + off-road routing graph (with pan penalty)
  osm_solver.py     team-orienteering solver (OR-Tools GLS) + SciPy Dijkstra
  osm_viz.py        route map (Fig 2) and budget-curve (Fig 3)
  real_viz.py       input-surface figure (Fig 1)
  experiments.py    baselines, marginal-vehicle, sensitivity, robustness, calibration
data/       real GIS inputs + machine-readable results (experiments.json)
figures/    the three manuscript figures
paper/      manuscript (single- and two-column PDFs, LaTeX source, references)
```

## Reproduce

```bash
pip install -r requirements.txt        # Python 3.12; OR-Tools 9.15.6755
cd code
python3 real_viz.py                    # Figure 1 (input surfaces)
python3 osm_viz.py                     # Figure 2 (routes) + Figure 3 (budget curve)
python3 experiments.py base            # optimiser + baselines + per-patrol table
python3 experiments.py marg            # marginal value of a 2nd patrol per base
python3 experiments.py sens            # top-N and time-budget sensitivity
python3 experiments.py robust          # robustness to 15% risk-map noise
# results are written to ../data/experiments.json
```

The OR-Tools routing solver is deterministic given its inputs, so the reported numbers reproduce end to end.

## Headline results (five 8-hour patrols)

- Traverses cells covering **26%** of the total mapped risk-reward and **70–80%** of the highest-priority cells.
- Beats greedy, risk-only, habitat-only, and random baselines.
- Essentially unchanged under 15% risk-map noise.
- A marginal second patrol adds the most at the western Okaukuejo and Dolomite stations.

## Data provenance

- Road, boundary, gate, and waterhole layers: **OpenStreetMap** contributors, licensed under the **Open Database License (ODbL)**.
- The 5 km analytical grid and its per-cell poaching-risk and habitat fields come from an antecedent multi-source model built from ESA WorldCover, MODIS NDVI, CHIRPS rainfall, NASA FIRMS, GBIF, OpenStreetMap, and the World Database on Protected Areas.

## Status and caveats

This is a **modelling prototype**, not a deployable plan. The risk and habitat fields are modelled inputs, the travel model is compared only against another model (not observed ranger movement), and the guided-local-search solution carries no optimality guarantee. See the manuscript's Discussion for details.

## Citation

If you use this work, please cite the manuscript (see `paper/`) and this repository (`CITATION.cff`).

## License

Code: MIT (see `LICENSE`). Geographic data: OpenStreetMap under ODbL.

## Authors

Tanay Mangal¹\*, Ronit Sharma², Ishan Kasam¹, Neil Gupta¹
¹ Massachusetts Academy of Mathematics and Science at WPI, Worcester, MA, USA
² Shrewsbury High School, Shrewsbury, MA, USA
\* Corresponding author: tanay@techawarenessma.com
