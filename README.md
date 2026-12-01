# NEATLIIT: a graph routing engine in C++

A routing engine of the kind behind map and delivery apps, built in C++17 for the CS293 (Data
Structures and Algorithms Lab) course project at IIT Bombay, Autumn 2025, under Prof. Ashutosh Gupta.
It answers shortest-path, nearest-place and alternative-route queries on road graphs of up to
100,000 nodes, and schedules a fleet of delivery riders.

Author: Divyaansh Narkhede (24B0981). Solo project: all the C++ and the Python test tools are mine.
The course staff provided the problem statement (`Phase-*/CS293 2025 Lab Project.pdf`), the JSON
formats and `SampleDriver.cpp`. `json.hpp` is [nlohmann/json](https://github.com/nlohmann/json).

## The three phases

| Phase | Problem | What I built |
|---|---|---|
| 1 | Queries on a road graph that changes while it is queried | Dijkstra by distance or by time with live traffic, avoiding forbidden nodes and road types; k nearest places of a type (Euclidean or road distance); edge updates |
| 2 | Faster and better routes | Exact k shortest loopless paths (Yen); k *different* good routes (penalty method); approximate distances under a tight time budget (landmarks + A\*) |
| 3 | Delivery scheduling, a travelling-salesman variant | Assigning orders to riders and ordering each rider's pickups and drop-offs (ALNS with simulated annealing; k-means + greedy for large inputs) |

## Phase 1: queries on a changing graph

`Phase-1/Graph.cpp`

- **Shortest path by distance or by time.** Dijkstra with a binary heap. In time mode each road
  has a speed for each 15-minute slot of the day (96 slots). `traveltime()` walks a road across
  slot boundaries, so a trip that starts at 08:50 on a road that slows at 09:00 is timed correctly.
- **Constraints.** A query can forbid nodes or road types (for example, "no expressways").
- **k nearest places.** The k closest nodes with a given type of place (hospital, ATM, ...), by
  straight-line distance or by road distance. A bounded heap keeps only the k best.
- **Updates.** Between queries a road can be removed, or modified (length, travel time, speed
  profile, road type), which also reopens it if it was removed.

## Phase 2: alternative routes and fast approximate distances

`Phase-2/`

- **Exact k shortest paths** (`KShortestPath.cpp`): Yen's algorithm. Each new path branches off a
  previous one at a "spur" node, with the edges already used from that root removed. All paths
  are loopless, as the spec requires.
- **k useful alternatives** (`KShortestPathHeuristic.cpp`): Yen's paths are usually near-copies of
  each other, which is not what a user wants. This version runs A\* repeatedly and multiplies the
  weight of every edge it has already used by 1.2, so later searches look elsewhere. From those
  candidates it picks the k that minimise overlap (share of common edges above a threshold), while
  penalising routes much longer than the shortest. The overlap threshold is a query parameter, so
  the trade-off between variety and length can be tuned.
- **Approximate distances under a time budget** (`ApproxShortestPath.cpp`, `Graph.hpp`): a batch of
  queries must finish within a fixed time budget.
  - Preprocessing: 3 to 6 landmark nodes, chosen for high degree and spread apart, with Dijkstra
    run from and to each one.
  - Per query: the triangle inequality on landmark distances gives a lower bound (the A\* heuristic)
    and an upper bound (the route through a landmark). A\* runs with the heuristic inflated by 1.15,
    which trades a little accuracy for speed, and with a cap on expanded nodes.
  - If time or the node cap runs out, the landmark upper bound is returned, so every query that
    starts gets an answer.

### Measured (Phase 2, test 2)

Graph: 10,000 nodes and 40,286 roads, 100 mixed queries, one CPU core of a cloud VM.

| Query type | Count | Median time | Worst time |
|---|---|---|---|
| Exact k shortest paths (Yen) | 30 | 199 ms | 3.4 s |
| k alternatives (penalty method) | 44 | 30 ms | 121 ms |
| Approximate distances, per batch of 10 queries | 26 | 3.5 ms | 5.4 ms |

Approximate distances, checked against exact Dijkstra: 255 of the 260 queries were answered within
the 100 ms batch budget. All 255 were within the allowed 15% error, the mean error was 1.7%, and 25
were exact.

## Phase 3: delivery scheduling

`Phase-3/Graph.cpp`

Riders start at a depot. Each order has a pickup and a drop-off, and the pickup must come first.
The goal is to minimise the sum of all delivery times. This is a variant of the travelling salesman
problem, so it is NP-hard, and the code uses heuristics.

1. **Travel-time matrix.** Dijkstra from every pickup, drop-off and the depot, only to those points.
2. **Routing one rider** (`solve_trp_greedy`): repeatedly go to the next stop with the lowest
   weighted travel time. Drop-offs are slightly preferred, since every minute a carried order waits
   adds to the total. A\* fills in the actual road path between stops.
3. **Assigning orders to riders:**
   - up to 105 orders: ALNS (adaptive large neighbourhood search). Each step removes 15% of the
     orders, reinserts each with the rider where it costs least, and keeps the result by
     simulated annealing (temperature 100, cooling 0.995). It runs for a fixed 5 s.
   - more orders: k-means on pickup locations gives one cluster per rider, then greedy routing.

On the included test (1,000 nodes, 100 orders, 10 riders) it finishes in about 7 s, and the
validator (`check_output.py`) accepts the output: every order is picked up before it is dropped
off, the routes are valid, and the load is spread evenly (10 orders per rider).

## Testing

The spec gives no test cases, so I wrote the generators and checkers:

- `generator.py` in each phase: random road graphs (Mumbai-like coordinates, average degree about
  4, up to 50,000 nodes) and query sets.
- `Phase-2/check_shortest_dist.py`, `check_if_path.py`, `check_overlap.py`, `give_all_paths.py`:
  check that distances are right, that every returned path is a real path, and how much
  alternative routes overlap.
- `Phase-3/check_output.py`, `validate.py`: check pickup-before-drop-off order, that routes are
  valid, and load balance.

## Build and run

Requires g++ with C++17.

```bash
make phase1 phase2          # builds ./phase1 and ./phase2 in the project root
./phase2 Phase-2/inputs/2/graph.json Phase-2/inputs/2/queries.json output.json

cd Phase-3 && make          # Phase 3 builds in its own folder
./phase3 inputs/graph.json inputs/queries.json output.json
python3 check_output.py inputs/graph.json inputs/queries.json output.json
```

Each program reads a graph file and a query file and writes one JSON output, with each query's
processing time in milliseconds.

## Layout

```
SampleDriver.cpp, Makefile   course driver (reads input, times each query) and build targets
Phase-1/                     Graph.cpp: Dijkstra (distance / time-dependent), constraints, kNN, updates
Phase-2/                     KShortestPath.cpp (Yen), KShortestPathHeuristic.cpp (penalty method),
                             ApproxShortestPath.cpp + Graph.hpp (landmarks, A*), checkers, inputs/
Phase-3/                     Graph.cpp: time matrix, greedy routing, ALNS, k-means; validator
```
