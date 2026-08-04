# Rhino Anti-Poaching Patrol Routing

**Coverage-oriented patrol routing for rhino anti-poaching in Etosha National Park, Namibia**, formulated as a multi-depot **Team Orienteering Problem (TOP)** and solved on the real **OpenStreetMap** road network with **Google OR-Tools**.

![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)
![Python 3.12](https://img.shields.io/badge/Python-3.12-blue.svg)
![OR-Tools 9.15](https://img.shields.io/badge/OR--Tools-9.15.6755-orange.svg)

![Optimised patrol routes](figures/routes.png)

---

## Table of contents
- [Overview](#overview)
- [The core idea](#the-core-idea)
- [Method](#method)
  - [1. Reward model](#1-reward-model)
  - [2. Movement graph and travel-time cost](#2-movement-graph-and-travel-time-cost)
  - [3. Team orienteering formulation](#3-team-orienteering-formulation)
  - [4. Solver](#4-solver)
- [Results](#results)
- [Repository layout](#repository-layout)
- [Installation](#installation)
- [Reproducing every number and figure](#reproducing-every-number-and-figure)
- [Changing the scenario](#changing-the-scenario)
- [Data dictionary](#data-dictionary)
- [Limitations and roadmap](#limitations-and-roadmap)
- [Data provenance and licensing](#data-provenance-and-licensing)
- [Citation](#citation)
- [Authors](#authors)

---

## Overview

Rhino poaching in Namibia intensified through the mid-2020s, and Etosha National Park absorbed a large share of the losses. Once deterrents such as dehorning and arrests are in place, the remaining operational lever is **patrol efficiency**: given limited vehicles, fuel, and ranger-hours, where should patrols drive?

This repository turns that question into an optimisation problem and solves it on **real geographic data**: the real park boundary and salt pan, five real ranger camps, four gates, fifty-five waterholes, and the real OpenStreetMap road network. It contains the full source code, the input data, the generated figures, and the manuscript (single- and two-column PDFs plus LaTeX source).

## The core idea

Ordinary route planning **minimises** travel effort or steers around hazard. This model does the opposite: it **maximises the poaching risk that patrols cover**, weighted by where rhinos are likely to be, subject to a per-patrol time budget. Each cell of a 5 km grid carries a *reward*; patrols are prize-collecting loops that gather as much reward as possible within a working-day budget. This is exactly the structure of the **Team Orienteering Problem**.

## Method

### 1. Reward model

Each cell `i` has reward equal to modelled poaching risk times a resource-based habitat proxy:

$$ r_i = \rho_i \, h_i, \qquad \rho_i, h_i \in [0,1]. $$

Both fields come from an antecedent multi-source spatial model of the park ("Model-1"). The poaching-risk score is a bounded human-threat proxy, highest where illegal entry and ambush are easiest:

$$ \rho_i = 0.35\,e^{-d^{\text{gate}}_i/20} + 0.25\,e^{-d^{\text{edge}}_i/25} + 0.20\,e^{-d^{\text{WH}}_i/8} + 0.20\,\text{RoadDens}_i, $$

where the distances (km) are to the nearest gate, park boundary, and waterhole. The habitat-integrity index is `h = 1 − D_hab`, where `D_hab` aggregates forage adequacy, cover, and water reliability. Because a patrol only scores highly when threat **and** habitat are both high, the reward concentrates effort where it matters.

### 2. Movement graph and travel-time cost

Routing is done on the **actual OSM road graph**: every road vertex is a node, shared vertices are junctions. Two kinds of off-road links let patrols leave the roads (each cell centroid to its nearest road vertex, and adjacent cells to each other). Edge weights are travel **times**:

- roads: 70 / 60 / 45 / 35 km/h for primary / secondary / tertiary / unclassified;
- off-road: 32 km/h;
- salt pan: **15 km/h — applied whether the pan is crossed off-road or on a road that runs across it**, so a patrol gains no advantage from a nominal track over the pan.

Cell-to-cell travel time is the shortest-path time, computed with SciPy multi-source Dijkstra.

### 3. Team orienteering formulation

With patrols `m`, arc variables `x`, visit variables `y`, and order variables `u`:

$$ \max \sum_m \sum_{i} r_i\, y^m_i - \lambda \sum_m \sum_{(i,j)} T(i,j)\, x^m_{ij} $$

subject to: each cell counted for at most one patrol; each patrol leaves and returns to its base; flow consistency; a per-patrol time budget `T_max`; and Miller–Tucker–Zemlin subtour elimination. The small weight `λ` makes travel only a tie-breaker (`λ·T_max` is below the smallest candidate reward), so travel never causes a positive-reward cell to be dropped.

### 4. Solver

Solved with **Google OR-Tools 9.15.6755** routing (guided local search) under a fixed time limit; optional visits are modelled as reward-penalised disjunctions. The routing solver is deterministic given its inputs, so results reproduce end to end.

## Results

Five eight-hour patrols:

| Method | Traversed reward | Share of 149.8 |
|---|---:|---:|
| **Team orienteering (risk × habitat)** | **38.7** | **26%** |
| Risk-only selection | 37.7 | 25% |
| Greedy nearest-hotspot | 31.2 | 21% |
| Habitat-only selection | 27.1 | 18% |
| Random feasible loops | 23.0 ± 2.4 | 15% |

- Traverses cells covering **70–80%** of the highest-priority cells.
- Beats every baseline (margin over risk-only is small; large over the rest).
- **Essentially unchanged** under 15% risk-map noise.
- Marginal value of a second patrol is largest in the west (Okaukuejo +5.6, Dolomite +5.2).
- Travel-time model vs the reference field: MAE 0.68 h, r = 0.50 (a model-vs-model check, not field validation).

Figures: `figures/surfaces.png` (risk / habitat / reward), `figures/routes.png` (routes on real roads), `figures/budget.png` (reward vs time-budget curve).

## Repository layout

```
code/
  real_model.py     load the real grid, bases, gates, waterholes, boundary, pan
  osm_routing.py    build the OSM road + off-road routing graph (with salt-pan penalty)
  osm_solver.py     team-orienteering solver (OR-Tools GLS) + SciPy Dijkstra
  osm_viz.py        route map (Figure 2) + budget-curve (Figure 3); writes mainplan.json
  real_viz.py       input-surface figure (Figure 1)
  experiments.py    baselines, marginal-vehicle, sensitivity, robustness, calibration
data/
  grid.geojson               805-cell 5 km grid with Model-1 attributes
  park_boundary.geojson       real park outline
  salt_pan.geojson            real Etosha Pan polygon
  etosha_osm_real.geojson     OSM roads / waterholes (ODbL)
  etosha_ranger_bases.csv     5 ranger camps
  etosha_gates.csv            4 entry gates
  etosha_waterholes_full.csv  55 waterholes
  experiments.json            machine-readable results used in the paper
figures/                      the three manuscript figures
paper/                        manuscript PDFs, LaTeX source, references
requirements.txt · LICENSE · CITATION.cff · .gitignore
```

## Installation

```bash
git clone https://github.com/<your-username>/Rhino-Anti-Poaching.git
cd Rhino-Anti-Poaching
python3 -m venv venv && source venv/bin/activate     # optional
pip install -r requirements.txt                      # Python 3.12
```

## Reproducing every number and figure

```bash
cd code
python3 real_viz.py            # Figure 1  -> ../figures/surfaces.png
python3 osm_viz.py             # Figure 2 + 3, and ../data/mainplan.json (Table 1 numbers)
python3 experiments.py base    # optimiser + 4 baselines + per-patrol table (Tables 1-2)
python3 experiments.py marg    # marginal value of a 2nd patrol per base (Table 3)
python3 experiments.py sens    # top-N and time-budget sensitivity
python3 experiments.py robust  # robustness to 15% risk-map noise
```

Aggregated results land in `data/experiments.json`; the canonical main-plan numbers (which the routes figure is drawn from) land in `data/mainplan.json`.

## Changing the scenario

The solver is parameterised — edit the call in `osm_viz.py`/`experiments.py` or import `osm_solver.solve`:

```python
from real_model import build_model
from osm_routing import build_routing_graph
from osm_solver import solve

m = build_model(); g = build_routing_graph(m)
res = solve(m, g,
            budget_h=8,                 # working-day budget per patrol (hours)
            vehicle_bases=None,         # list of camp names; None = all five
            top_n=130,                  # number of candidate reward cells
            time_limit_s=20)            # solver time budget
print(res["total_trav_reward"], res["total_stop_reward"])
```

## Data dictionary

`grid.geojson` — one feature per 5 km cell, with (among 150+ fields):
- `poaching_risk_score_raw` (ρ, 0–1), `habitat_integrity_index` (h, 0–1)
- `is_etosha_pan`, `on_main_road`, `dist_to_road_km`, `dist_to_nearest_waterhole_km`
- `dist_to_ranger_base_km`, `travel_time_from_base_hours` (τ_ref, the reference field)

`etosha_ranger_bases.csv`, `etosha_gates.csv`, `etosha_waterholes_full.csv` — `name, latitude, longitude, …`.

## Limitations and roadmap

This is a **modelling prototype**, not a deployable plan.
- The risk (ρ) and habitat (h) fields are modelled inputs, not measurements.
- The travel model is compared only against another model, not observed ranger GPS.
- Guided local search gives strong feasible solutions with **no optimality guarantee**.
- The objective maximises *selected-stop* reward while results are judged by *traversed* reward.

Planned next steps: optimise traversed coverage directly; validate travel times against ranger GPS logs; add operational constraints (dwell time, breaks, gate hours, vehicle range, safety); and add a Green-Security-Games randomisation layer so repeated patrols are not predictable.

## Data provenance and licensing

- Road, boundary, gate, and waterhole layers: **OpenStreetMap** contributors, **ODbL**.
- The 5 km analytical grid and its risk/habitat fields derive from ESA WorldCover, MODIS NDVI, CHIRPS rainfall, NASA FIRMS, GBIF, OpenStreetMap, and the World Database on Protected Areas.
- **Code: MIT** (see `LICENSE`). Please retain the OSM/ODbL attribution for the geographic data.

## Citation

If you use this software or data, please cite the manuscript in `paper/` and this repository (`CITATION.cff`).

## Authors

Tanay Mangal¹\* · Ronit Sharma² · Ishan Kasam¹ · Neil Gupta¹
¹ Massachusetts Academy of Mathematics and Science at WPI, Worcester, MA, USA
² Shrewsbury High School, Shrewsbury, MA, USA
\* Corresponding author: tanay@techawarenessma.com

*Authorship is not equal: the first author (T.M.) conceived and led the project and carried out the majority of the work.*
