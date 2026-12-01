// Map queries over the tile cache: nearest road, HMM map matching and the
// route-ahead horizon.
#pragma once

#include <cstdint>
#include <vector>

#include "sdmap/tile_cache.h"

namespace sdmap {

// A position on a directed edge.
struct RoadPosition {
  bool found = false;
  fb::Edge edge{};     // copy of the edge record
  double dist_m = 0;   // distance from the query point to the edge
  double frac = 0;     // position along the edge, 0..1
  double lat = 0, lon = 0;  // snapped point
  double offset_m() const { return frac * edge.length_m(); }
};

struct GpsPoint {
  double lat = 0, lon = 0;
  int64_t timestamp_ms = 0;
};

struct MatchParams {
  double gps_sigma_m = 10.0;     // GPS noise std-dev (emission model)
  double beta_m = 10.0;          // route vs. straight-line tolerance (transition model)
  double search_radius_m = 50.0; // candidate search radius per point
  int max_candidates = 8;
};

struct HorizonEdge {
  fb::Edge edge{};
  double start_m = 0;  // distance from the vehicle to the edge start (negative = behind)
  double end_m = 0;    // distance from the vehicle to the edge end
};

class MapQueries {
 public:
  explicit MapQueries(TileCache& cache) : cache_(cache) {}

  // Closest drivable edge to (lat, lon) within max_radius_m.
  RoadPosition nearest_road(MapView& view, double lat, double lon, double max_radius_m = 200.0) const;

  // Edges within radius_m, closest first, one entry per directed edge.
  std::vector<RoadPosition> candidates(MapView& view, double lat, double lon, double radius_m,
                                       int max_k) const;

  // Hidden-Markov-model map matching (Newson & Krumm 2009) with Viterbi
  // decoding. Returns one RoadPosition per input point; found=false where a
  // point had no candidate road.
  std::vector<RoadPosition> match_trace(MapView& view, const std::vector<GpsPoint>& trace,
                                        const MatchParams& params = {}) const;

  // Most-probable path ahead of `pos` up to length_m metres: at each junction
  // continue on the same way if possible, else take the straightest edge.
  std::vector<HorizonEdge> horizon(MapView& view, const RoadPosition& pos, double length_m) const;

  TileCache& cache() const { return cache_; }

 private:
  // Network distance from candidate a to candidate b, or a negative value if
  // b is not reachable within limit_m.
  void route_distances(MapView& view, const RoadPosition& a, const std::vector<RoadPosition>& bs,
                       double limit_m, std::vector<double>* out) const;

  TileCache& cache_;
};

}  // namespace sdmap
