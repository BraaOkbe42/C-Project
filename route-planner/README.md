# Route Planner

Shortest and fastest routes over a road network, with Dijkstra and A*.

```
$ ./route_cli maps/sample_city.txt 0 0 1500 1000
route: 0 4 8 11
length: 2500 m, time: 132 s
```

The sample map has a slow town center and a 90 km/h one-way bypass. The fastest route takes the bypass even though it is longer. In the other direction the bypass is not allowed, so the route goes through town.

## Design

**RoadGraph** (`road_graph.hpp`). Intersections with coordinates in meters, and directed roads with a length and a speed limit. After `finalize()`, edges are stored in compressed sparse row (CSR) form: one contiguous array of all edges, with each node's edges in a slice (`std::span`). The search loop then walks memory in order instead of following a pointer per node. It is built with a counting sort in O(V + E).

**Map files.** A simple text format (`node`, `road`, `oneway` records, `#` comments). Every error, such as an unknown node, a bad number or an unexpected token, is reported with its line number.

**Router** (`router.hpp`). One implementation serves both algorithms:

- **Dijkstra** settles nodes in order of cost from the start.
- **A\*** adds a lower bound on the remaining cost: the straight-line distance, or for travel time, the straight-line distance at the network's top speed. The bound never overestimates, so the route is still optimal, but the search heads toward the goal.
- The priority queue uses lazy deletion: instead of a decrease-key operation, a better entry is pushed and stale entries are skipped when popped.
- The Router keeps its working arrays between queries and resets only the nodes the last query touched, so repeated queries do not allocate.

**SpatialIndex** (`spatial_index.hpp`). A uniform grid that finds the nearest intersection to a position, to snap a GPS-like point onto the map. It searches rings of cells outward and stops when the next ring cannot hold anything closer. Points outside the map are handled too.

## Benchmark

`route_benchmark`, 200 random queries on a 400 x 400 grid city (160,000 intersections, 574,584 directed roads, 10% of streets closed), optimizing travel time:

| Algorithm | Nodes settled per query | Time per query |
| --- | --- | --- |
| Dijkstra | 80,052 | 12.8 ms |
| A* | 38,281 | 9.6 ms |

Both return exactly the same total cost. Times are from a 2-core cloud VM and depend on the machine.

## Tests

Distance and time choose different routes, one-way streets, unreachable targets, parse errors with line numbers, and a differential test: on 300 random queries A* must match Dijkstra's cost exactly while settling fewer nodes. The spatial index is checked against brute force on 500 random points.
