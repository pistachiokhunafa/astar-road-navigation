# A* vs Dijkstra on the Delhi road network

A C++17 navigation engine that computes optimal routes on a real road network with
**Dijkstra's algorithm** and **A\* search**, and a benchmark that measures how much the
A\* heuristic cuts the search.

The map is central Delhi from [Overture Maps](https://overturemaps.org) (OpenStreetMap data):
intersections are graph nodes and road pieces between them are weighted, directed edges.

![Nodes settled by Dijkstra and A* from IIT Delhi to India Gate](docs/explored_iitd_to_india_gate.png)

## Results

1,000 random source-target pairs on the full graph (235,078 nodes, 592,492 arcs), single-threaded,
Intel Xeon 2.1 GHz, `-O2`. A\* returned exactly the Dijkstra cost on every query (the benchmark
aborts on any mismatch). Full tables: [`results/summary.md`](results/summary.md).

| Edge weight | Algorithm | Mean nodes settled | Settled vs Dijkstra (mean per query) | Mean time | Speed-up |
|---|---|---:|---:|---:|---:|
| distance (m) | Dijkstra | 116,155 | 1.00 | 18.70 ms | 1.00x |
| distance (m) | **A\*** | **31,087** | **0.25** | **7.04 ms** | **2.66x** |
| travel time | Dijkstra | 116,347 | 1.00 | 20.68 ms | 1.00x |
| travel time | A\* | 78,388 | 0.63 | 17.53 ms | 1.18x |

What the numbers say:

* **For shortest distance, A\* settles about a quarter of the nodes Dijkstra does** and is 2.7x
  faster. The time saving is smaller than the node saving because every A\* push also computes a
  haversine distance.
* **For fastest time, A\* helps much less (1.2x).** The heuristic must assume you could drive the
  straight line at the fastest speed anywhere on the map (120 km/h on the expressways), so it badly
  underestimates time on 25 km/h residential streets. A weaker lower bound means a wider search.
* **Weighted A\*** (`f = g + w·h`) trades optimality for speed with a guaranteed bound of `w`. On
  distance, `w = 1.25` is 8.6x faster than Dijkstra with routes 0.6% longer on average (6.2% worst
  case); `w = 2` is 100x faster with routes 8.5% longer on average.
* **Lazy deletion vs decrease-key:** a binary heap with decrease-key (indexed heap) and the simpler
  "push duplicates, skip stale entries" approach perform within 5% of each other. Lazy Dijkstra
  pushes 12% more entries (130k vs 116k).

| Example: IIT Delhi to India Gate (8.4 km straight line) | Route | Settled | Time |
|---|---|---:|---:|
| Dijkstra, distance | 9.56 km | 38,395 | 6.26 ms |
| A\*, distance | 9.56 km | 2,633 | 0.59 ms |
| Dijkstra, time | 12.99 min | 36,660 | 6.29 ms |
| A\*, time | 12.99 min | 18,639 | 3.78 ms |

![Search effort against distance](docs/settled_vs_distance.png)
![Weighted A* trade-off](docs/weighted_astar_tradeoff.png)

## How it works

### Graph model

* **Nodes** are Overture *connectors* (intersections and road ends) with latitude/longitude.
* **Arcs** are the road pieces between consecutive connectors of a segment. Two-way roads give two
  arcs, one-way roads give one (38,074 one-way arcs). Only drivable classes are kept (motorway to
  service road), and only the largest strongly connected component, so every query has an answer.
* **Weights**: length in metres, or free-flow travel time in deciseconds using the posted speed limit,
  or a default speed per road class (80 km/h motorway down to 15 km/h service road). Weights are
  integers, rounded up and never below the straight-line length between the endpoints.
* **Storage**: compressed sparse row (CSR). The arcs out of node `u` are
  `head[first_out[u] .. first_out[u+1])`. That is two flat arrays, cache-friendly, `O(n + m)` memory.

### Dijkstra

Best-first search from the source ordered by `g(v)`, the best known distance. When a node is popped
its distance is final (all weights are positive), so the search stops as soon as the target is popped.
`O((n + m) log n)` with a binary heap.

### A\*

The same loop ordered by `f(v) = g(v) + h(v)`, where `h(v)` is a lower bound on the remaining cost.
Here `h(v) = c · greatcircle(v, target)` with

```
c = min over arcs (u,v) of  weight(u,v) / greatcircle(u,v)
```

computed from the graph at load time (`GreatCircleHeuristic::calibrate`). This makes `h`
**consistent**: for every arc, `h(u) = c·d(u,t) ≤ c·d(u,v) + c·d(v,t) ≤ w(u,v) + h(v)` by the
triangle inequality and the choice of `c`. A consistent heuristic is admissible, and A\* with it is
Dijkstra on the reduced weights `w(u,v) - h(u) + h(v) ≥ 0`, so it is optimal and never reopens a node.

* Distance metric: `c = 0.939` (not 1, because node coordinates are stored to 6 decimal places, about
  0.1 m, which makes a few 1-metre arcs look slightly longer than their weight).
* Time metric: `c = 0.300` deciseconds per metre, i.e. a top speed of 120 km/h.

`tests/` checks the consistency inequality on every one of the 592,492 arcs for both metrics.

### Engineering details

* **No O(n) reset per query.** Per-node state carries an epoch stamp, so a query only touches the
  nodes it explores. Without this, clearing 235k-entry arrays would dominate short queries.
* **Two priority queues.** `std::priority_queue` with lazy deletion, and an indexed binary heap with
  `decrease-key` (`include/indexed_heap.hpp`).
* **Tie-breaking** on equal `f` prefers the larger `g` (the node nearer the target).
* **Weighted A\*** does not reopen closed nodes; its cost is still within a factor `w` of optimal,
  which the tests check.

## Repository layout

```
include/graph.hpp          CSR graph, DIMACS loader, haversine
include/indexed_heap.hpp   binary heap with decrease-key
include/search.hpp         Router: Dijkstra, A*, weighted A*, heuristics
src/route.cpp              command-line router
src/bench.cpp              benchmark (writes one CSV row per query and configuration)
tests/test_search.cpp      unit, randomised and real-map tests
scripts/fetch_overture_roads.py   builds the graph from Overture Maps
scripts/analyze.py         results/summary.md and docs/*.png from the CSVs
data/delhi.*.gz            the graph used for all results (DIMACS format)
```

## Run it

```bash
gunzip -k data/*.gz
cmake -S . -B build && cmake --build build -j

./build/tests data/delhi            # 386,677 checks
./build/route --graph data/delhi --metric distance --from 28.5450,77.1926 --to 28.6129,77.2295
./build/bench --graph data/delhi --metric distance --queries 1000 --out results/bench_distance.csv
./build/bench --graph data/delhi --metric time     --queries 1000 --out results/bench_time.csv
pip install pandas matplotlib && python3 scripts/analyze.py
```

To rebuild the map, or another city, from Overture (needs `pyarrow` and `shapely`):

```bash
python3 scripts/fetch_overture_roads.py --bbox 77.05,28.50,77.35,28.75 --name delhi --out data
```

## Tests

* Indexed heap against a brute-force reference.
* Hand-made graph: correct path, source equals target, unreachable target, one-way arcs.
* 40 random geometric graphs (30 to 147 nodes, some one-way arcs): Dijkstra and A\* against
  Bellman-Ford for many source-target pairs, path cost equals reported cost, A\* settles no more
  nodes than Dijkstra, weighted A\* is within `w` of optimal.
* A deliberately inadmissible heuristic (`c = 50`) returns suboptimal routes, so the tests would
  catch a broken lower bound.
* Real map: the consistency inequality on every arc, and A\* equals Dijkstra on 30 random queries per
  metric.

## Limitations

* Free-flow speeds only: no traffic, turn costs or turn restrictions.
* Access restrictions that apply to part of a segment, or only at some times, are ignored.
* Nearest-node lookup is a linear scan (fine for a CLI, a k-d tree would be needed for a service).
* Speed-ups like ALT landmarks, bidirectional search or contraction hierarchies are not implemented.

## Data licence

Road data © OpenStreetMap contributors, distributed by the Overture Maps Foundation under the
[ODbL](https://opendatacommons.org/licenses/odbl/). Overture release `2026-11-18.0`, bounding box
77.05,28.50 to 77.35,28.75.
