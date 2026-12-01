#include "sdmap/map_queries.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <unordered_map>
#include <unordered_set>

namespace sdmap {

namespace {

constexpr double kNegInf = -std::numeric_limits<double>::infinity();

// Visits every edge stored in the index cells around (lat, lon), one square
// ring of cells at a time, across tile borders. `visit(edge, projection)` is
// called for each edge occurrence. After each ring we know that every edge
// closer than the distance to the searched box's boundary has been seen, so
// the search stops once that bound reaches `need()`.
template <typename Visit, typename Need>
void ring_search(MapView& view, double lat, double lon, double max_radius_m, Visit&& visit,
                 Need&& need) {
  const TileGrid& g = view.grid();
  const double cell = g.cell_deg();
  const int64_t dim = g.grid_dim;
  const uint32_t cols = g.cols();
  const LocalProj proj(lat, lon);
  const int64_t gx = static_cast<int64_t>(std::floor((lon + 180.0) / cell));
  const int64_t gy = static_cast<int64_t>(std::floor((lat + 90.0) / cell));
  const double cell_m = std::min(cell * proj.mx, cell * proj.my);
  const int max_ring = static_cast<int>(std::ceil(max_radius_m / cell_m)) + 1;

  auto visit_cell = [&](int64_t x, int64_t y) {
    const int64_t row = y / dim, col = x / dim;
    const Tile* t = view.tile(static_cast<uint32_t>(row * cols + col));
    if (!t) return;
    const fb::Tile* ft = t->root();
    const auto* offsets = ft->cell_offsets();
    const auto* cell_edges = ft->cell_edges();
    const auto* edges = ft->edges();
    const int64_t c = (y - row * dim) * dim + (x - col * dim);
    for (uint32_t i = offsets->Get(c), end = offsets->Get(c + 1); i < end; ++i) {
      const fb::Edge* e = edges->Get(cell_edges->Get(i));
      visit(*e, project_origin(proj, e->from_lat(), e->from_lon(), e->to_lat(), e->to_lon()));
    }
  };

  for (int r = 0; r <= max_ring; ++r) {
    for (int64_t y = gy - r; y <= gy + r; ++y) {
      const bool full_row = (y == gy - r || y == gy + r);
      const int64_t step = (full_row || r == 0) ? 1 : 2 * r;
      for (int64_t x = gx - r; x <= gx + r; x += step) visit_cell(x, y);
    }
    const double west = lon - ((gx - r) * cell - 180.0), east = ((gx + r + 1) * cell - 180.0) - lon;
    const double south = lat - ((gy - r) * cell - 90.0), north = ((gy + r + 1) * cell - 90.0) - lat;
    const double bound = std::min(std::min(west, east) * proj.mx, std::min(south, north) * proj.my);
    if (bound >= need() || bound >= max_radius_m) break;
  }
}

RoadPosition make_position(const fb::Edge& e, const SegmentProjection& sp) {
  RoadPosition p;
  p.found = true;
  p.edge = e;
  p.dist_m = sp.dist_m;
  p.frac = sp.frac;
  p.lat = e.from_lat() + sp.frac * (e.to_lat() - e.from_lat());
  p.lon = e.from_lon() + sp.frac * (e.to_lon() - e.from_lon());
  return p;
}

bool same_edge(const fb::Edge& a, const fb::Edge& b) {
  return a.from_node() == b.from_node() && a.to_node() == b.to_node();
}

struct EdgeKeyHash {
  size_t operator()(const std::pair<int64_t, int64_t>& k) const {
    return std::hash<int64_t>()(k.first * 1000003 ^ k.second);
  }
};

}  // namespace

RoadPosition MapQueries::nearest_road(MapView& view, double lat, double lon, double max_radius_m) const {
  const fb::Edge* best = nullptr;
  SegmentProjection best_sp{max_radius_m, 0};
  ring_search(
      view, lat, lon, max_radius_m,
      [&](const fb::Edge& e, const SegmentProjection& sp) {
        if (sp.dist_m < best_sp.dist_m) {
          best = &e;
          best_sp = sp;
        }
      },
      [&] { return best_sp.dist_m; });
  if (!best) return {};
  return make_position(*best, best_sp);
}

std::vector<RoadPosition> MapQueries::candidates(MapView& view, double lat, double lon, double radius_m,
                                                 int max_k) const {
  std::vector<std::pair<const fb::Edge*, SegmentProjection>> found;
  ring_search(
      view, lat, lon, radius_m,
      [&](const fb::Edge& e, const SegmentProjection& sp) {
        if (sp.dist_m > radius_m) return;
        for (auto& f : found) {
          if (same_edge(*f.first, e)) {  // same edge seen in another cell / as a ghost copy
            if (sp.dist_m < f.second.dist_m) f.second = sp;
            return;
          }
        }
        found.emplace_back(&e, sp);
      },
      [&] { return radius_m; });
  std::sort(found.begin(), found.end(),
            [](const auto& a, const auto& b) { return a.second.dist_m < b.second.dist_m; });
  if (static_cast<int>(found.size()) > max_k) found.resize(max_k);
  std::vector<RoadPosition> out;
  out.reserve(found.size());
  for (auto& f : found) out.push_back(make_position(*f.first, f.second));
  return out;
}

void MapQueries::route_distances(MapView& view, const RoadPosition& a, const std::vector<RoadPosition>& bs,
                                 double limit_m, std::vector<double>* out) const {
  out->assign(bs.size(), -1.0);

  // Targets reached through the network, keyed by the target edge's from-node.
  std::unordered_map<int64_t, std::vector<size_t>> targets;
  for (size_t j = 0; j < bs.size(); ++j) {
    const RoadPosition& b = bs[j];
    if (same_edge(a.edge, b.edge)) {
      double d = (b.frac - a.frac) * a.edge.length_m();
      if (d > -15.0) {  // forward along the same edge, or GPS jitter backwards
        (*out)[j] = std::fabs(d);
        continue;
      }
    }
    targets[b.edge.from_node()].push_back(j);
  }
  if (targets.empty()) return;

  // Dijkstra from the end of a's edge.
  const double base = (1.0 - a.frac) * a.edge.length_m();
  struct QItem {
    double d;
    int64_t node;
    double lat, lon;
    bool operator>(const QItem& o) const { return d > o.d; }
  };
  std::priority_queue<QItem, std::vector<QItem>, std::greater<QItem>> pq;
  std::unordered_map<int64_t, double> dist;
  pq.push({0.0, a.edge.to_node(), a.edge.to_lat(), a.edge.to_lon()});
  dist[a.edge.to_node()] = 0.0;
  size_t remaining = targets.size();

  while (!pq.empty() && remaining > 0) {
    QItem q = pq.top();
    pq.pop();
    if (q.d > dist[q.node]) continue;
    auto tit = targets.find(q.node);
    if (tit != targets.end()) {
      for (size_t j : tit->second) {
        double total = base + q.d + bs[j].frac * bs[j].edge.length_m();
        if ((*out)[j] < 0 || total < (*out)[j]) (*out)[j] = total;
      }
      targets.erase(tit);
      --remaining;
    }
    const Tile* t = view.tile_at(q.lat, q.lon);
    if (!t) continue;
    const fb::Node* n = t->find_node(q.node);
    if (!n) continue;
    const auto* edges = t->root()->edges();
    for (uint32_t i = n->first_edge(), end = n->first_edge() + n->edge_count(); i < end; ++i) {
      const fb::Edge* e = edges->Get(i);
      double nd = q.d + e->length_m();
      if (base + nd > limit_m) continue;
      auto it = dist.find(e->to_node());
      if (it != dist.end() && it->second <= nd) continue;
      dist[e->to_node()] = nd;
      pq.push({nd, e->to_node(), e->to_lat(), e->to_lon()});
    }
  }
}

std::vector<RoadPosition> MapQueries::match_trace(MapView& view, const std::vector<GpsPoint>& trace,
                                                  const MatchParams& p) const {
  const size_t n = trace.size();
  std::vector<std::vector<RoadPosition>> cands(n);
  std::vector<std::vector<double>> score(n);
  std::vector<std::vector<int>> back(n);
  std::vector<int> prev_of(n, -1);  // previous point index that had candidates
  std::vector<double> rd;

  int prev = -1;
  for (size_t t = 0; t < n; ++t) {
    cands[t] = candidates(view, trace[t].lat, trace[t].lon, p.search_radius_m, p.max_candidates);
    const size_t k = cands[t].size();
    if (k == 0) continue;
    score[t].assign(k, kNegInf);
    back[t].assign(k, -1);
    prev_of[t] = prev;

    std::vector<double> emission(k);
    for (size_t j = 0; j < k; ++j) {
      double z = cands[t][j].dist_m / p.gps_sigma_m;
      emission[j] = -0.5 * z * z;
    }

    bool connected = false;
    if (prev >= 0) {
      const double gc = haversine_m(trace[prev].lat, trace[prev].lon, trace[t].lat, trace[t].lon);
      const double limit = std::min(3.0 * gc + 200.0, 5000.0);
      for (size_t i = 0; i < cands[prev].size(); ++i) {
        if (score[prev][i] == kNegInf) continue;
        route_distances(view, cands[prev][i], cands[t], limit, &rd);
        for (size_t j = 0; j < k; ++j) {
          if (rd[j] < 0) continue;
          double s = score[prev][i] - std::fabs(rd[j] - gc) / p.beta_m + emission[j];
          if (s > score[t][j]) {
            score[t][j] = s;
            back[t][j] = static_cast<int>(i);
            connected = true;
          }
        }
      }
    }
    if (!connected) {  // first point or HMM break: start a new segment here
      for (size_t j = 0; j < k; ++j) {
        score[t][j] = emission[j];
        back[t][j] = -1;
      }
    }
    prev = static_cast<int>(t);
  }

  // Viterbi backtrack; each segment ends at its best-scoring state.
  std::vector<RoadPosition> out(n);
  auto argmax = [&](int t) {
    return static_cast<int>(std::max_element(score[t].begin(), score[t].end()) - score[t].begin());
  };
  int t = prev;
  int j = t >= 0 ? argmax(t) : -1;
  while (t >= 0) {
    out[t] = cands[t][j];
    int i = back[t][j];
    t = prev_of[t];
    if (t >= 0) j = i >= 0 ? i : argmax(t);
  }
  return out;
}

std::vector<HorizonEdge> MapQueries::horizon(MapView& view, const RoadPosition& pos, double length_m) const {
  std::vector<HorizonEdge> out;
  if (!pos.found) return out;

  fb::Edge cur = pos.edge;
  double reach = -pos.offset_m();
  out.push_back({cur, reach, reach + cur.length_m()});
  reach += cur.length_m();

  std::unordered_set<std::pair<int64_t, int64_t>, EdgeKeyHash> seen;
  seen.insert({cur.from_node(), cur.to_node()});

  while (reach < length_m && out.size() < 4096) {
    const Tile* t = view.tile_at(cur.to_lat(), cur.to_lon());
    if (!t) break;
    const fb::Node* node = t->find_node(cur.to_node());
    if (!node || node->edge_count() == 0) break;

    const double in_bearing = bearing_deg(cur.from_lat(), cur.from_lon(), cur.to_lat(), cur.to_lon());
    const auto* edges = t->root()->edges();
    const fb::Edge* best = nullptr;
    double best_cost = std::numeric_limits<double>::max();
    for (uint32_t i = node->first_edge(), end = node->first_edge() + node->edge_count(); i < end; ++i) {
      const fb::Edge* e = edges->Get(i);
      double cost = angle_diff_deg(in_bearing, bearing_deg(e->from_lat(), e->from_lon(), e->to_lat(), e->to_lon()));
      if (e->way_id() != cur.way_id()) cost += 30.0;      // prefer staying on the same way
      if (e->to_node() == cur.from_node()) cost += 1000;  // U-turn only at dead ends
      if (cost < best_cost) {
        best_cost = cost;
        best = e;
      }
    }
    if (!best || !seen.insert({best->from_node(), best->to_node()}).second) break;  // loop
    cur = *best;
    out.push_back({cur, reach, reach + cur.length_m()});
    reach += cur.length_m();
  }
  return out;
}

}  // namespace sdmap
