# In-Vehicle SD Map Provider

A C++17 service that plays the role of the in-car **SD (standard-definition) map provider**. It loads a road graph built from an OpenStreetMap extract, stored as tiled [FlatBuffers](https://flatbuffers.dev) files, and serves map queries over gRPC to other in-car consumers: localization, planning and HMI.

- **`tools/osm_to_tiles.py`** converts an OSM extract into fixed-size grid tiles.
- **`sd_map_server`** memory-maps the tiles, keeps them in an LRU cache and answers `NearestRoad`, `MatchTrace`, a streaming `Horizon` and `Health` over gRPC.
- A **health monitor** thread reports whether the map data is loaded, fresh and fast.

## Architecture

```
          OSM extract (.osm.pbf / .osm)
                     │
                     ▼
        tools/osm_to_tiles.py ──────────►  data/tiles/tile_<id>.bin  (FlatBuffers)
        (drivable ways → directed edges,   data/tiles/manifest.txt
         grid tiles + spatial index)
                                                     │ mmap (zero-copy)
 ┌───────────────────────────── sd_map_server ──────┼───────────────────────────┐
 │                                                  ▼                           │
 │  ┌──────────────┐ atomic load ┌─────────────────────────────────┐            │
 │  │ gRPC handlers│────────────►│ TileCache                       │◄─ loader   │
 │  │ NearestRoad  │  snapshot   │  shared_ptr<Snapshot>           │   thread   │
 │  │ MatchTrace   │             │  {tile_id → shared_ptr<Tile>}   │  (mmap,    │
 │  │ Horizon ⇉    │◄────────────│  LRU eviction, snapshot swap    │   verify,  │
 │  │ Health       │  MapQueries └─────────────────────────────────┘   publish) │
 │  └──────┬───────┘  nearest / HMM match / horizon        ▲                    │
 │         │                                               │ stats              │
 │         └───────────── HealthMonitor thread ────────────┘ (latency, count,  │
 │                        periodic [health] log line           data age)       │
 └──────────────────────────────────────────────────────────────────────────────┘
                     ▲ gRPC (proto/map_provider.proto)
                     │
     localization · planning · HMI   (demo: sd_map_client)
```

| Path | Contents |
|---|---|
| `schema/map_tile.fbs` | FlatBuffers tile schema |
| `proto/map_provider.proto` | gRPC service definition |
| `tools/osm_to_tiles.py` | OSM → tile converter |
| `tools/sample_trace.csv` | 122-point noisy GPS trace through Erlangen for the client demo |
| `include/sdmap/`, `src/` | tile store (`tile`), cache (`tile_cache`), queries (`map_queries`), health monitor, gRPC service, server and client mains |
| `bench/nearest_road_bench.cpp` | nearest-road latency benchmark |

## Data flow

1. **Convert.** `osm_to_tiles.py` reads the extract with pyosmium (`.osm.pbf`) or the standard-library XML parser (`.osm`). It keeps drivable `highway=*` ways (motorway … service, without private/no-access ways, parking aisles or driveways). Each pair of consecutive way nodes becomes a directed edge: one direction for oneways, both directions otherwise. Every edge carries its way id, its length (haversine), a speed limit (`maxspeed`, or a default for its road class) and its road class.
2. **Tile.** The world is cut into a fixed 0.05° grid (≈5.6 km × 3.6 km at 49° N). Each node goes into the tile that contains it, and each edge into the tile of its from-node. Owned edges are sorted by from-node, so `Node.first_edge/edge_count` form a CSR adjacency list. An edge that crosses into a neighbouring tile is also copied there as a *ghost* edge, so the neighbour's spatial index can find it. Each tile has a 64 × 64 uniform-grid spatial index (≈87 m × 56 m cells), and every edge is listed in all the cells its bounding box touches.
3. **Load.** `Tile::open` `mmap`s a file read-only, runs the FlatBuffers verifier once and from then on reads everything in place through the generated accessors. There is no parsing or copying.
4. **Cache.** `TileCache` publishes an immutable `Snapshot` (`shared_ptr` to a `tile_id → shared_ptr<Tile>` map). A reader takes one `std::atomic_load` of the snapshot per request (a `MapView`) and takes no lock on a hit, stamping the tile's `last_used` counter. On a miss the reader queues the tile for the background loader thread and waits. The loader maps the new tiles and builds the next snapshot, evicting the least-recently-used tiles beyond capacity. It swaps that snapshot in atomically. Evicted tiles are unmapped only after the last reader holding an old snapshot lets go.
5. **Query.**
   - **NearestRoad**: a ring search over the global index-cell grid, crossing tile borders. After each ring, the distance to the searched box's boundary bounds how close any unseen edge can be, so the search stops as soon as the best hit is closer than that bound.
   - **MatchTrace**: HMM map matching (Newson & Krumm 2009). Candidates are edges within 50 m of a point (at most 8). The emission model is Gaussian on the GPS distance. The transition model is `exp(-|route − great-circle| / β)`, with route distances from a bounded Dijkstra over the tile graph. The best path comes from Viterbi decoding, and the matcher restarts when a gap breaks the chain.
   - **Horizon**: from a matched position, it follows the most probable path ahead up to *N* m. At each node it stays on the same way where possible, otherwise takes the straightest continuation, and makes U-turns only at dead ends. The streaming RPC matches a sliding window of the last 8 positions for every position in the request and pushes one `HorizonUpdate` per position.
6. **Health.** `HealthMonitor` checks the cache every `--health-interval-s` and logs a `[health]` line. The `Health` RPC returns the same report: tiles cached/available, p50/p99/max/last tile load latency, data age (from the tile set's `created_unix`), snapshot version, and load/eviction/failure counters. The status is `SERVING` when the data is loaded, fresh (`--max-data-age-h`) and fast (tile load p99 ≤ `--max-load-ms`), `DEGRADED` when loaded but stale or slow, and `NOT_LOADED` otherwise.

## Tile schema

See [`schema/map_tile.fbs`](schema/map_tile.fbs). In short:

```
table Tile {
  tile_id, row, col: uint;  tile_size_deg, min_lat, min_lon: double;  created_unix: ulong;
  nodes: [Node];            // struct { id: long; lat, lon: double; first_edge, edge_count: uint }   sorted by id
  edges: [Edge];            // struct { way_id, from_node, to_node: long;
                            //          from_lat, from_lon, to_lat, to_lon: double;
                            //          length_m: float; speed_kph: ubyte; road_class: RoadClass }
  owned_edge_count: uint;   // edges[0..owned) are CSR-ordered, the rest are ghost copies
  grid_dim: ushort;         // spatial index: grid_dim × grid_dim cells
  cell_offsets: [uint];     // cell c → cell_edges[cell_offsets[c] .. cell_offsets[c+1])
  cell_edges: [uint];
}
```

`tile_id = row * (360 / tile_size_deg) + col`, with `row = ⌊(lat + 90) / size⌋` and `col = ⌊(lon + 180) / size⌋`. Both nodes and edges are fixed-size FlatBuffers *structs*, so a vector of them is a flat array inside the mmapped file. `manifest.txt` records the source, creation time, tile size, grid size, counts and bounding box.

## How to run

### Get map data

The reference data set is the **Erlangen** city extract from [BBBike](https://download.bbbike.org/osm/bbbike/Erlangen/). It is about 29 MB, covers Erlangen and its surroundings, and is © OpenStreetMap contributors under ODbL. Any Geofabrik/BBBike `.osm.pbf` or `.osm` file works.

```sh
mkdir -p data
curl -L -o data/Erlangen.osm.pbf https://download.bbbike.org/osm/bbbike/Erlangen/Erlangen.osm.pbf
```

### Docker

```sh
docker build -t sd-map-provider .

# Convert OSM → tiles
docker run --rm -v "$PWD/data:/data" sd-map-provider \
    python3 tools/osm_to_tiles.py /data/Erlangen.osm.pbf /data/tiles

# Benchmark
docker run --rm -v "$PWD/data:/data" sd-map-provider nearest_road_bench /data/tiles

# Server (port 50051) and client demo
docker run --rm -d --name sdmap -p 50051:50051 -v "$PWD/data:/data" sd-map-provider
docker exec sdmap sd_map_client --server localhost:50051 --trace /app/tools/sample_trace.csv
```

### Native build (macOS / Linux)

Requirements: CMake ≥ 3.16, a C++17 compiler, gRPC + Protobuf, FlatBuffers (`flatc` and headers), and Python 3 with `flatbuffers` and `osmium` (pyosmium; only needed for `.pbf` input).

```sh
brew install cmake grpc flatbuffers        # or: apt install libgrpc++-dev protobuf-compiler-grpc libflatbuffers-dev flatbuffers-compiler
python3 -m venv .venv && .venv/bin/pip install flatbuffers osmium

.venv/bin/python tools/osm_to_tiles.py data/Erlangen.osm.pbf data/tiles
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j

./build/nearest_road_bench data/tiles
./build/sd_map_server --tiles data/tiles --preload &
./build/sd_map_client --trace tools/sample_trace.csv
```

Converter options: `--tile-size` (degrees, default 0.05) and `--grid-dim` (index cells per side, default 64). Server options: `--port`, `--cache-tiles` (default 128), `--preload`, `--health-interval-s`, `--max-data-age-h`, `--max-load-ms`.

Example client output:

```
NearestRoad: found=1 way=147640288 class=SECONDARY speed=50 km/h distance=2.9 m
MatchTrace: 122/122 points matched, mean GPS offset 3.1 m, 27 way changes
Horizon[  0]: way=147640288 47 edges ahead, 1000 m, next speed limits: 50@0m
Horizon[ 90]: way=1228897623 38 edges ahead, 1000 m, next speed limits: 40@0m 130@9m 80@235m
...
Horizon: received 122 updates (ok)
Health: SERVING loaded=1 fresh=1 fast=1 tiles=81/81 load p50=0.02 ms p99=0.02 ms data age=0.2 h (ok)
```

Server log:

```
map: Erlangen.osm.pbf, 81 tiles, 149896 nodes, 296512 edges (cache capacity 128)
preloaded 81 tiles
[health] status=SERVING tiles=81/81 snapshot=v2 load_ms p50=0.02 p99=0.02 last=0.02 loads=81 evictions=0 failures=0 data_age=0.2h (ok)
sd_map_server listening on 0.0.0.0:50051
```

## Results

**Map** (BBBike Erlangen extract, converted with the defaults):

| Tiles | Nodes | Directed edges | Drivable ways | Tile data on disk | Conversion time |
|---:|---:|---:|---:|---:|---:|
| 81 (0.05° grid, 64 × 64 index cells each) | 149,896 | 296,512 | 31,444 | 27.1 MB | ≈7 s |

**Nearest-road latency**: `bench/nearest_road_bench.cpp` runs 100,000 random lookups (200 m search radius) in a single process with all tiles loaded and no gRPC. Each timed lookup includes taking a fresh snapshot `MapView`, just like a request handler. It measures two query distributions:

- **road**: points 0–100 m from a uniformly chosen road edge, so they are weighted towards the dense street network
- **bbox**: points uniform over the road-data bounding box, which includes fields and forest

| Environment | Distribution | Found | p50 (µs) | p90 (µs) | p99 (µs) | p99.9 (µs) |
|---|---|---:|---:|---:|---:|---:|
| macOS, Apple M5, native | road | 100 % | 0.21 | 0.42 | **0.58** | 0.79 |
| macOS, Apple M5, native | bbox | 43 % | 0.21 | 0.46 | **0.75** | 1.08 |
| Docker (Ubuntu 24.04, Linux VM on the same Mac) | road | 100 % | 0.54 | 1.21 | **1.71** | 2.71 |
| Docker (Ubuntu 24.04, Linux VM on the same Mac) | bbox | 43 % | 0.38 | 1.00 | **1.88** | 3.12 |

The p99 is well below the 50 µs target. Across repeated native runs the road p99 varied between 0.58 and 0.96 µs (the first run after a build was the slowest). The macOS `steady_clock` ticks every ≈42 ns, so the sub-microsecond figures are quantised to that step. The lookup was checked against a brute-force scan over all 296,512 edges for 1,000 random points: the results matched exactly.

**Tile load latency** (mmap + FlatBuffers verify, reported by the health monitor while preloading 81 tiles): p50 0.29 ms and p99 0.46 ms on the first server start after conversion, and about 0.02 ms on later starts, when the files are already in the OS page cache. Under Docker the first start (64 tiles preloaded) measured p50 0.41 ms and p99 0.78 ms.
