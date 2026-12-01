#include "sdmap/tile_cache.h"

#include <dirent.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>

namespace sdmap {

namespace {
constexpr size_t kRecentLoads = 256;
}

bool Manifest::load(const std::string& dir, Manifest* out, std::string* err) {
  std::ifstream in(dir + "/manifest.txt");
  if (!in) {
    if (err) *err = dir + "/manifest.txt not found (run tools/osm_to_tiles.py first)";
    return false;
  }
  std::string line;
  while (std::getline(in, line)) {
    auto eq = line.find('=');
    if (eq == std::string::npos) continue;
    std::string k = line.substr(0, eq), v = line.substr(eq + 1);
    if (k == "source") out->source = v;
    else if (k == "created_unix") out->created_unix = std::stoull(v);
    else if (k == "tile_size_deg") out->tile_size_deg = std::stod(v);
    else if (k == "grid_dim") out->grid_dim = std::stoi(v);
    else if (k == "tiles") out->tiles = std::stoull(v);
    else if (k == "nodes") out->nodes = std::stoull(v);
    else if (k == "edges") out->edges = std::stoull(v);
    else if (k == "ways") out->ways = std::stoull(v);
    else if (k == "bbox")
      std::sscanf(v.c_str(), "%lf,%lf,%lf,%lf", &out->min_lat, &out->min_lon, &out->max_lat, &out->max_lon);
  }
  return true;
}

TileCache::TileCache(std::string dir, size_t capacity)
    : dir_(std::move(dir)), capacity_(std::max<size_t>(capacity, 1)) {
  std::atomic_store(&snap_, std::shared_ptr<const Snapshot>(std::make_shared<Snapshot>()));
}

TileCache::~TileCache() {
  {
    std::lock_guard<std::mutex> lk(q_mu_);
    stop_ = true;
  }
  q_cv_.notify_all();
  if (loader_.joinable()) loader_.join();
}

bool TileCache::init(std::string* err) {
  if (!Manifest::load(dir_, &manifest_, err)) return false;
  grid_.tile_size_deg = manifest_.tile_size_deg;
  grid_.grid_dim = manifest_.grid_dim;

  DIR* d = ::opendir(dir_.c_str());
  if (!d) {
    if (err) *err = "cannot open " + dir_;
    return false;
  }
  while (dirent* e = ::readdir(d)) {
    unsigned id;
    char tail;
    if (std::sscanf(e->d_name, "tile_%u.bi%c", &id, &tail) == 2 && tail == 'n') available_.insert(id);
  }
  ::closedir(d);
  {
    std::lock_guard<std::mutex> lk(stats_mu_);
    stats_.available = available_.size();
  }
  loader_ = std::thread(&TileCache::loader_loop, this);
  return true;
}

std::string TileCache::tile_path(uint32_t tile_id) const {
  return dir_ + "/tile_" + std::to_string(tile_id) + ".bin";
}

TileCache::TileFuture TileCache::request(uint32_t tile_id) {
  std::lock_guard<std::mutex> lk(q_mu_);
  auto it = pending_.find(tile_id);
  if (it != pending_.end()) return it->second->future;
  auto p = std::make_shared<Pending>();
  p->future = p->promise.get_future().share();
  pending_.emplace(tile_id, p);
  queue_.push_back(tile_id);
  q_cv_.notify_one();
  return p->future;
}

std::shared_ptr<const Tile> TileCache::get_blocking(uint32_t tile_id) {
  if (!has_tile(tile_id)) return nullptr;
  auto snap = snapshot();
  auto it = snap->tiles.find(tile_id);
  if (it != snap->tiles.end()) return it->second;
  return request(tile_id).get();
}

void TileCache::prefetch(uint32_t tile_id) {
  if (!has_tile(tile_id) || snapshot()->tiles.count(tile_id)) return;
  request(tile_id);
}

void TileCache::preload_all() {
  std::vector<uint32_t> ids(available_.begin(), available_.end());
  std::sort(ids.begin(), ids.end());
  if (ids.size() > capacity_) ids.resize(capacity_);
  std::vector<TileFuture> futures;
  for (uint32_t id : ids) futures.push_back(request(id));
  for (auto& f : futures) f.wait();
}

void TileCache::loader_loop() {
  for (;;) {
    std::vector<uint32_t> batch;
    {
      std::unique_lock<std::mutex> lk(q_mu_);
      q_cv_.wait(lk, [&] { return stop_ || !queue_.empty(); });
      if (stop_) return;
      batch.assign(queue_.begin(), queue_.end());
      queue_.clear();
    }

    // Load everything in the batch that is not already cached.
    auto cur = snapshot();
    std::vector<std::pair<uint32_t, std::shared_ptr<const Tile>>> results;
    std::vector<std::pair<uint32_t, std::shared_ptr<const Tile>>> loaded;
    std::vector<double> load_ms;
    uint64_t failures = 0;
    for (uint32_t id : batch) {
      auto it = cur->tiles.find(id);
      if (it != cur->tiles.end()) {
        results.emplace_back(id, it->second);
        continue;
      }
      auto t0 = std::chrono::steady_clock::now();
      std::string err;
      std::shared_ptr<Tile> t = Tile::open(tile_path(id), &err);
      double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
      if (!t) {
        ++failures;
        std::fprintf(stderr, "[tile-cache] load failed: %s\n", err.c_str());
      } else {
        t->last_used.store(tick(), std::memory_order_relaxed);
        load_ms.push_back(ms);
        loaded.emplace_back(id, t);
      }
      results.emplace_back(id, t);
    }

    // Build and publish the next snapshot, evicting LRU tiles over capacity.
    uint64_t evicted = 0;
    size_t cached = cur->tiles.size();
    uint64_t version = cur->version;
    if (!loaded.empty()) {
      auto next = std::make_shared<Snapshot>();
      next->version = cur->version + 1;
      next->tiles = cur->tiles;
      std::unordered_set<uint32_t> fresh;
      for (auto& [id, t] : loaded) {
        next->tiles[id] = t;
        fresh.insert(id);
      }
      if (next->tiles.size() > capacity_) {
        std::vector<std::pair<uint64_t, uint32_t>> lru;
        for (auto& [id, t] : next->tiles)
          if (!fresh.count(id)) lru.emplace_back(t->last_used.load(std::memory_order_relaxed), id);
        std::sort(lru.begin(), lru.end());
        for (size_t i = 0; i < lru.size() && next->tiles.size() > capacity_; ++i) {
          next->tiles.erase(lru[i].second);
          ++evicted;
        }
      }
      cached = next->tiles.size();
      version = next->version;
      std::atomic_store(&snap_, std::shared_ptr<const Snapshot>(std::move(next)));
    }

    {
      std::lock_guard<std::mutex> lk(stats_mu_);
      stats_.cached = cached;
      stats_.snapshot_version = version;
      stats_.loads += loaded.size();
      stats_.evictions += evicted;
      stats_.load_failures += failures;
      for (double ms : load_ms) {
        stats_.last_load_ms = ms;
        recent_ms_.push_back(ms);
        if (recent_ms_.size() > kRecentLoads) recent_ms_.pop_front();
      }
    }

    // Wake up waiters only after the snapshot containing their tile is live.
    std::lock_guard<std::mutex> lk(q_mu_);
    for (auto& [id, t] : results) {
      auto it = pending_.find(id);
      if (it == pending_.end()) continue;
      it->second->promise.set_value(t);
      pending_.erase(it);
    }
  }
}

CacheStats TileCache::stats() const {
  std::lock_guard<std::mutex> lk(stats_mu_);
  CacheStats s = stats_;
  s.recent_load_ms.assign(recent_ms_.begin(), recent_ms_.end());
  return s;
}

}  // namespace sdmap
