# Benchmark summary

1,000 random source-target pairs (seed 42) on the Delhi road graph; one run per query
after 50 warm-up queries. `settled` = nodes popped and finalised. Times are single-threaded.

## Metric: shortest distance (metres)

| algorithm | queue | w | mean settled | median settled | settled vs Dijkstra | mean ms | median ms | speed-up (mean ms) | mean cost / optimal | worst cost / optimal |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| dijkstra | lazy | 1 | 116,155 | 117,352 | 1.000 | 18.70 | 18.76 | 1.00x | 1.0000 | 1.0000 |
| dijkstra | indexed | 1 | 116,155 | 117,354 | 1.000 | 18.01 | 18.10 | 1.04x | 1.0000 | 1.0000 |
| astar | lazy | 1 | 31,087 | 24,860 | 0.249 | 7.04 | 5.51 | 2.66x | 1.0000 | 1.0000 |
| astar | indexed | 1 | 31,087 | 24,860 | 0.249 | 6.66 | 5.06 | 2.81x | 1.0000 | 1.0000 |
| astar | lazy | 1.1 | 22,243 | 16,938 | 0.181 | 5.01 | 3.69 | 3.73x | 1.0001 | 1.0027 |
| astar | lazy | 1.25 | 9,722 | 6,409 | 0.088 | 2.17 | 1.37 | 8.62x | 1.0058 | 1.0619 |
| astar | lazy | 1.5 | 2,484 | 1,538 | 0.028 | 0.52 | 0.31 | 35.99x | 1.0382 | 1.1928 |
| astar | lazy | 2 | 917 | 654 | 0.011 | 0.18 | 0.12 | 102.55x | 1.0848 | 1.3382 |

Lazy-deletion Dijkstra pushes 130,307 entries per query on average, 13,597 of them stale; the indexed heap does 13,653 decrease-keys instead. Peak queue size: 744 (lazy) vs 667 (indexed).

## Metric: fastest free-flow time (deciseconds)

| algorithm | queue | w | mean settled | median settled | settled vs Dijkstra | mean ms | median ms | speed-up (mean ms) | mean cost / optimal | worst cost / optimal |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| dijkstra | lazy | 1 | 116,347 | 114,992 | 1.000 | 20.68 | 20.30 | 1.00x | 1.0000 | 1.0000 |
| dijkstra | indexed | 1 | 116,348 | 114,994 | 1.000 | 20.28 | 19.91 | 1.02x | 1.0000 | 1.0000 |
| astar | lazy | 1 | 78,388 | 67,670 | 0.631 | 17.53 | 14.58 | 1.18x | 1.0000 | 1.0000 |
| astar | indexed | 1 | 78,388 | 67,670 | 0.631 | 17.66 | 14.62 | 1.17x | 1.0000 | 1.0000 |
| astar | lazy | 1.1 | 74,657 | 63,282 | 0.599 | 16.50 | 13.27 | 1.25x | 1.0000 | 1.0000 |
| astar | lazy | 1.25 | 69,034 | 57,234 | 0.552 | 15.25 | 11.94 | 1.36x | 1.0000 | 1.0000 |
| astar | lazy | 1.5 | 59,826 | 47,373 | 0.478 | 13.27 | 9.85 | 1.56x | 1.0002 | 1.0292 |
| astar | lazy | 2 | 41,632 | 31,650 | 0.336 | 9.28 | 6.46 | 2.23x | 1.0009 | 1.0748 |

Lazy-deletion Dijkstra pushes 131,625 entries per query on average, 14,179 of them stale; the indexed heap does 14,320 decrease-keys instead. Peak queue size: 1,417 (lazy) vs 1,234 (indexed).

