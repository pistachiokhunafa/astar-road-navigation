<div align="center">

# 🗺️ astar-road-navigation

**Optimal routing on the real Delhi road network with Dijkstra and A\*, plus a benchmark that measures how much the heuristic saves.**

[![CI](https://github.com/pistachiokhunafa/astar-road-navigation/actions/workflows/ci.yml/badge.svg)](https://github.com/pistachiokhunafa/astar-road-navigation/actions/workflows/ci.yml)
![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)
![CMake](https://img.shields.io/badge/build-CMake-064F8C?logo=cmake&logoColor=white)
![Python](https://img.shields.io/badge/tooling-Python%203-3776AB?logo=python&logoColor=white)
![Data](https://img.shields.io/badge/data-OpenStreetMap%20via%20Overture-7EBC6F?logo=openstreetmap&logoColor=white)
[![License: MIT](https://img.shields.io/badge/license-MIT-green.svg)](LICENSE)

**235,078 intersections** · **592,492 road arcs** · **1,000 benchmark routes** · **386,677 test checks**

<img src="docs/explored_iitd_to_india_gate.png" width="720" alt="Nodes explored by Dijkstra and A* on the route from IIT Delhi to India Gate">

<sub>IIT Delhi → India Gate. Dots are the nodes each algorithm settled (dark = early); red is the route.
For the shortest route, A* settles <b>2,633</b> nodes and Dijkstra settles <b>38,395</b>. Both find the same 9.56 km route.</sub>

</div>

---

## Contents

- [Highlights](#-highlights)
- [Results](#-results)
- [Quick start](#-quick-start)
- [How it works](#-how-it-works)
- [Architecture](#-architecture)
- [Project structure](#-project-structure)
- [Testing](#-testing)
- [Reproducing the benchmark](#-reproducing-the-benchmark)
- [Limitations and roadmap](#-limitations-and-roadmap)
- [Data and licence](#-data-and-licence)

## ✨ Highlights

- **Real map, not a toy grid.** This is central Delhi from Overture Maps (OpenStreetMap data). It includes one-way streets, and road classes set the speed limits.
- **Two algorithms, one engine.** Dijkstra and A\* share a single best-first loop. Dijkstra is A\* with `h ≡ 0`, and that case compiles away.
- **A heuristic that is consistent by proof.** The scale on the great-circle distance is computed from the graph itself, so the heuristic never overestimates on any of the 592k arcs. A test checks every arc.
- **Fast by design.** The graph is stored in compressed sparse row (CSR) form. Per-node state is reset with epoch stamps instead of O(n) clears, and A\* breaks ties towards the target.
- **Honest benchmark.** Every configuration runs the same 1,000 random queries. If any optimal configuration disagrees with Dijkstra on even one route cost, the run aborts.
- **Extras.** Weighted A\* (`f = g + w·h`, at most `w` times the optimal cost), and two priority queues: lazy deletion and an indexed heap with decrease-key.

## 📊 Results

1,000 random source–target pairs, single-threaded, Intel Xeon 2.1 GHz, GCC 13 `-O2`.
Full tables are in [`results/summary.md`](results/summary.md).

| Edge weight | Algorithm | Nodes settled (mean) | vs Dijkstra | Query time (mean) | Speed-up |
|---|---|---:|---:|---:|---:|
| Distance | Dijkstra | 116,155 | 1.00 | 18.70 ms | 1.00× |
| Distance | **A\*** | **31,087** | **0.25** | **7.04 ms** | **2.66×** |
| Distance | Weighted A\*, w = 1.25 | 9,722 | 0.09 | 2.17 ms | 8.62× |
| Travel time | Dijkstra | 116,347 | 1.00 | 20.68 ms | 1.00× |
| Travel time | A\* | 78,388 | 0.63 | 17.53 ms | 1.18× |

A\* (w = 1) returned exactly Dijkstra's cost on **all 1,000 queries** for both metrics.

<table>
<tr>
<td><img src="docs/settled_vs_distance.png" alt="Nodes settled against straight-line distance"></td>
<td><img src="docs/weighted_astar_tradeoff.png" alt="Weighted A* speed-up against extra route cost"></td>
</tr>
</table>

**What the numbers mean**

1. **For distance, A\* does about a quarter of Dijkstra's work.** The straight-line distance averages 75% of the true road distance, so it is a strong guide.
2. **For travel time, A\* helps only about 1.2×.** A lower bound on time has to assume the top speed on the map (120 km/h) along the whole straight line. On average it reaches only 29% of the true travel time. On the longest time-based routes, A\* is even 6% *slower* than Dijkstra, because it computes a haversine on every push.
3. **Fewer nodes does not mean proportionally less time.** A\* settles 4× fewer nodes but runs 2.7× faster, because each node now costs a heuristic evaluation.
4. **Weighted A\* is a dial.** At w = 1.25, routes are 0.6% longer on average (6.2% in the worst case) for an 8.6× speed-up. At w = 2, they are 8.5% longer for a 103× speed-up.
5. **Lazy deletion versus decrease-key** makes less than a 5% difference here. The frontier peaks at about 700 entries, because on a near-planar graph it is the perimeter of the explored region, not its area.

## 🚀 Quick start

**Requirements:** a C++17 compiler, CMake ≥ 3.16, and Python 3 with `pandas` and `matplotlib` for the plots.

```bash
git clone https://github.com/pistachiokhunafa/astar-road-navigation.git
cd astar-road-navigation
gunzip -k data/*.gz                          # the Delhi graph, in DIMACS format
cmake -S . -B build && cmake --build build -j
./build/tests data/delhi                     # 386,677 checks, about 3 s
```

**Route between two points** (latitude, longitude):

```console
$ ./build/route --graph data/delhi --metric distance --from 28.5450,77.1926 --to 28.6129,77.2295
graph: 235078 nodes, 592492 arcs; heuristic scale 0.93917
source node 51031, target node 87332, straight line 8.36 km
dijkstra     9.56 km   settled   38395  pushes   42234     6.26 ms
astar        9.56 km   settled    2633  pushes    3196     0.59 ms
```

Use `--metric time` for the fastest route, `--geojson route.geojson` to export the path (it opens in [geojson.io](https://geojson.io)), and `--explored nodes.csv` to dump the order in which nodes were settled.

## 🧠 How it works

### Dijkstra

Dijkstra keeps `g(v)`, the cost of the best known path from the source to `v`. It repeatedly pops the node with the smallest `g`, marks it final, and relaxes its outgoing arcs. With non-negative weights a popped node is final, so the search can stop as soon as it pops the target. The running time is `O((n + m) log n)` with a binary heap.

### A\*

A\* runs the same loop but orders nodes by `f(v) = g(v) + h(v)`, where `h(v)` is a lower bound on the remaining cost to the target. With a **consistent** heuristic (`h(u) ≤ w(u,v) + h(v)` for every arc), A\* is exactly Dijkstra on the reduced weights `w(u,v) − h(u) + h(v) ≥ 0`. So it stays optimal, never reopens a node, and settles a subset of the nodes Dijkstra settles.

### The heuristic

```
h(v) = c · greatcircle(v, target)      where   c = min over all arcs (u,v) of  w(u,v) / greatcircle(u,v)
```

The great-circle distance is a metric, so for every arc
`h(u) = c·d(u,t) ≤ c·d(u,v) + c·d(v,t) ≤ w(u,v) + h(v)`. That is consistency, proved rather than hoped for.
This one formula works for both metrics. For distance it gives `c = 0.939`, which is not 1 because coordinates are stored to 10⁻⁶°, about 0.1 m. For travel time it gives `c = 0.300` deciseconds per metre, which is 120 km/h.

### The engineering

| Technique | Why |
|---|---|
| **CSR graph** (`first_out`, `head`, `weight`) | The graph never changes, so it is 3 contiguous arrays, 5.7 MB, with each node's arcs adjacent in memory. |
| **Integer weights, rounded up** | Route costs compare exactly, and each arc stays at least as long as its straight line. |
| **Epoch-stamped node state** | Starting a query is just `++epoch`, so a query costs `O(work done)`, not `O(n)`. |
| **Tie-break on larger `g`** | When many nodes share the same `f`, the search runs along the route instead of spreading out. |
| **Largest strongly connected component** | One-way dead ends are removed, so every query has an answer. |

## 🏗️ Architecture

```mermaid
flowchart LR
    A[(Overture Maps<br/>S3 GeoParquet)] -->|fetch_overture_roads.py| B[Road segments<br/>+ connectors]
    B --> C{Build graph}
    C -->|intersections| N[Nodes]
    C -->|road pieces, one-ways| E[Directed arcs]
    N & E --> S[Largest SCC]
    S --> D[(DIMACS files<br/>.co .d.gr .t.gr)]
    D --> G[CSR Graph]
    G --> R[Router]
    R --> DJ[Dijkstra]
    R --> AS[A* / weighted A*]
    DJ & AS --> CLI[route CLI]
    DJ & AS --> BEN[bench: 1,000 queries × 8 configs]
    BEN --> AN[analyze.py → tables + plots]
```

## 📁 Project structure

```
astar-road-navigation/
├── include/
│   ├── graph.hpp              # CSR graph, DIMACS loader, haversine
│   ├── indexed_heap.hpp       # binary heap with decrease-key
│   └── search.hpp             # Router: Dijkstra, A*, weighted A*, heuristics
├── src/
│   ├── graph.cpp
│   ├── search.cpp
│   ├── route.cpp              # command-line router
│   └── bench.cpp              # benchmark harness (CSV per query and configuration)
├── tests/test_search.cpp      # unit, randomised and real-map tests
├── scripts/
│   ├── fetch_overture_roads.py   # builds the graph from Overture Maps
│   └── analyze.py                # results/summary.md + docs/*.png
├── data/delhi.*.gz            # the graph used for every result
├── results/                   # raw benchmark CSVs and summary
└── docs/                      # figures
```

## 🧪 Testing

```bash
./build/tests              # synthetic tests only
./build/tests data/delhi   # also checks the real map
```

- **Reference implementation:** Dijkstra and A\* are checked against Bellman-Ford on 40 random geometric graphs with one-way arcs, using both priority queues.
- **Paths, not just costs:** every returned path is re-walked arc by arc, and its cost must equal the reported cost.
- **A\* never does more work than Dijkstra:** this is asserted on every random query.
- **Weighted A\* bound:** the cost must be ≤ `w × optimal`, checked for w = 1.5, 2 and 3.
- **The tests can catch a broken heuristic:** an inadmissible heuristic (`c = 50`) must produce suboptimal routes.
- **Real map:** the consistency inequality is checked on all 592,492 arcs for both metrics, and A\* must equal Dijkstra on random queries.
- **Edge cases:** source equals target, an unreachable target, and arc direction.

CI runs the full suite on every push.

## 🔁 Reproducing the benchmark

```bash
./build/bench --graph data/delhi --metric distance --queries 1000 --seed 42 --out results/bench_distance.csv
./build/bench --graph data/delhi --metric time     --queries 1000 --seed 42 --out results/bench_time.csv
./build/route --graph data/delhi --metric distance --from 28.5450,77.1926 --to 28.6129,77.2295 \
              --explored results/explored_distance.csv --geojson results/route_distance.geojson
pip install pandas matplotlib && python3 scripts/analyze.py
```

To build a map of another city (this needs `pyarrow` and `shapely`):

```bash
python3 scripts/fetch_overture_roads.py --bbox 72.77,18.89,72.98,19.27 --name mumbai --out data
```

## 🛣️ Limitations and roadmap

**Current limitations:** speeds are free-flow only (no live traffic), there are no turn costs or turn restrictions, and access restrictions that cover only part of a segment are ignored. The nearest-node lookup is a linear scan.

- [ ] **ALT landmarks.** These give lower bounds measured in real travel time, which would fix the weak time heuristic.
- [ ] **Bidirectional search.** Two half-radius searches meet in the middle.
- [ ] **Contraction hierarchies.** These bring queries under a millisecond on country-sized graphs.
- [ ] **A k-d tree for snapping** coordinates to the road network.
- [ ] **Turn costs** and time-dependent weights.

## 📜 Data and licence

Road data is © OpenStreetMap contributors, distributed by the [Overture Maps Foundation](https://overturemaps.org) under the [ODbL](https://opendatacommons.org/licenses/odbl/). It comes from Overture release `2026-11-18.0`, bounding box 77.05,28.50 to 77.35,28.75.

The code is released under the [MIT licence](LICENSE).
