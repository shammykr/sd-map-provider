// Nearest-road latency benchmark: N random lookups over the loaded map,
// single process, no gRPC. Each lookup takes a fresh MapView (snapshot
// acquire) exactly like a request handler does.
//
// Two query distributions are measured:
//   road  points within 0-100 m of a uniformly chosen road edge, so they are
//         weighted towards the dense street network (the realistic case)
//   bbox  points uniform over the bounding box of the road data (includes
//         fields and forest with no road in range)
//
//   nearest_road_bench data/tiles [--n 100000] [--seed 1] [--radius 200]

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <vector>

#include "sdmap/map_queries.h"

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: nearest_road_bench TILES_DIR [--n N] [--seed S] [--radius M]\n");
    return 2;
  }
  std::string dir = argv[1];
  size_t n = 100000;
  unsigned seed = 1;
  double radius = 200.0;
  for (int i = 2; i + 1 < argc; i += 2) {
    if (!std::strcmp(argv[i], "--n")) n = std::strtoul(argv[i + 1], nullptr, 10);
    else if (!std::strcmp(argv[i], "--seed")) seed = std::strtoul(argv[i + 1], nullptr, 10);
    else if (!std::strcmp(argv[i], "--radius")) radius = std::atof(argv[i + 1]);
  }

  sdmap::TileCache cache(dir, 1 << 20);
  std::string err;
  if (!cache.init(&err)) {
    std::fprintf(stderr, "error: %s\n", err.c_str());
    return 1;
  }
  auto t0 = std::chrono::steady_clock::now();
  cache.preload_all();
  double load_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

  const auto& m = cache.manifest();
  size_t bytes = 0;
  for (auto& kv : cache.snapshot()->tiles) bytes += kv.second->bytes();
  std::printf("map:    %s  tiles=%zu nodes=%llu edges=%llu size=%.1f MB (loaded in %.1f ms)\n", m.source.c_str(),
              cache.snapshot()->tiles.size(), (unsigned long long)m.nodes, (unsigned long long)m.edges,
              bytes / 1e6, load_ms);
  std::printf("bbox:   %.4f,%.4f .. %.4f,%.4f\n", m.min_lat, m.min_lon, m.max_lat, m.max_lon);

  // Every owned edge once, to sample "near road" points.
  std::vector<const sdmap::fb::Edge*> edges;
  for (auto& kv : cache.snapshot()->tiles) {
    const auto* es = kv.second->root()->edges();
    for (uint32_t i = 0; i < kv.second->root()->owned_edge_count(); ++i) edges.push_back(es->Get(i));
  }

  std::mt19937_64 rng(seed);
  std::uniform_real_distribution<double> u01(0.0, 1.0);
  std::vector<std::pair<double, double>> road_pts(n), bbox_pts(n);
  for (auto& p : road_pts) {
    const auto* e = edges[rng() % edges.size()];
    double f = u01(rng), d = 100.0 * u01(rng), th = 2 * M_PI * u01(rng);
    double la = e->from_lat() + f * (e->to_lat() - e->from_lat());
    double lo = e->from_lon() + f * (e->to_lon() - e->from_lon());
    sdmap::LocalProj lp(la, lo);
    p = {la + d * std::sin(th) / lp.my, lo + d * std::cos(th) / lp.mx};
  }
  for (auto& p : bbox_pts)
    p = {m.min_lat + u01(rng) * (m.max_lat - m.min_lat), m.min_lon + u01(rng) * (m.max_lon - m.min_lon)};

  sdmap::MapQueries q(cache);
  auto run = [&](const char* name, const std::vector<std::pair<double, double>>& pts) {
    // Warm-up pass (pages in the mmapped tiles).
    for (size_t i = 0; i < std::min<size_t>(n, 10000); ++i) {
      sdmap::MapView v(cache);
      q.nearest_road(v, pts[i].first, pts[i].second, radius);
    }
    std::vector<double> us(n);
    size_t found = 0;
    double dist_sum = 0;
    for (size_t i = 0; i < n; ++i) {
      auto a = std::chrono::steady_clock::now();
      sdmap::MapView v(cache);
      sdmap::RoadPosition r = q.nearest_road(v, pts[i].first, pts[i].second, radius);
      auto b = std::chrono::steady_clock::now();
      us[i] = std::chrono::duration<double, std::micro>(b - a).count();
      if (r.found) ++found, dist_sum += r.dist_m;
    }
    std::vector<double> sorted = us;
    std::sort(sorted.begin(), sorted.end());
    auto pct = [&](double p) { return sorted[std::min(n - 1, static_cast<size_t>(p * (n - 1) + 0.5))]; };
    double mean = 0;
    for (double x : us) mean += x;
    mean /= n;
    std::printf("\n[%s] %zu lookups, radius %.0f m: %zu found (%.1f%%), mean road distance %.1f m\n", name, n,
                radius, found, 100.0 * found / n, found ? dist_sum / found : 0.0);
    std::printf("  latency (us): mean=%.2f p50=%.2f p90=%.2f p99=%.2f p99.9=%.2f max=%.2f\n", mean, pct(0.50),
                pct(0.90), pct(0.99), pct(0.999), sorted.back());
  };
  run("road", road_pts);
  run("bbox", bbox_pts);
  return 0;
}
