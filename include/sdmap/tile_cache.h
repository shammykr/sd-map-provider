// Thread-safe LRU tile cache with snapshot swaps.
//
// Readers grab an immutable Snapshot (a shared_ptr to a tile_id -> Tile map)
// with a single atomic load and never take a lock on the hit path. Misses are
// queued to one background loader thread, which mmaps the new tiles, builds a
// new Snapshot (evicting least-recently-used tiles beyond capacity) and
// atomically swaps it in. Readers still holding an old snapshot keep their
// tiles alive through shared_ptr until they drop it.
#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "sdmap/geo.h"
#include "sdmap/tile.h"

namespace sdmap {

// Contents of manifest.txt written by tools/osm_to_tiles.py.
struct Manifest {
  std::string source;
  uint64_t created_unix = 0;
  double tile_size_deg = 0.05;
  int grid_dim = 64;
  uint64_t tiles = 0, nodes = 0, edges = 0, ways = 0;
  double min_lat = 0, min_lon = 0, max_lat = 0, max_lon = 0;  // road data bounds

  static bool load(const std::string& dir, Manifest* out, std::string* err);
};

struct Snapshot {
  uint64_t version = 0;
  std::unordered_map<uint32_t, std::shared_ptr<const Tile>> tiles;
};

struct CacheStats {
  size_t cached = 0;
  size_t available = 0;
  uint64_t snapshot_version = 0;
  uint64_t loads = 0;
  uint64_t evictions = 0;
  uint64_t load_failures = 0;
  double last_load_ms = 0;
  std::vector<double> recent_load_ms;  // most recent loads, oldest first
};

class TileCache {
 public:
  TileCache(std::string dir, size_t capacity);
  ~TileCache();

  // Reads the manifest, indexes the tile files and starts the loader thread.
  bool init(std::string* err);

  std::shared_ptr<const Snapshot> snapshot() const { return std::atomic_load(&snap_); }

  // Returns the tile, loading it on the background thread if needed (blocks).
  // nullptr if no such tile exists in the data set.
  std::shared_ptr<const Tile> get_blocking(uint32_t tile_id);
  // Queues a tile load without waiting.
  void prefetch(uint32_t tile_id);
  // Loads every available tile (up to capacity) and waits for completion.
  void preload_all();

  bool has_tile(uint32_t tile_id) const { return available_.count(tile_id) != 0; }
  const Manifest& manifest() const { return manifest_; }
  const TileGrid& grid() const { return grid_; }
  size_t capacity() const { return capacity_; }
  uint64_t tick() const { return clock_.fetch_add(1, std::memory_order_relaxed); }
  CacheStats stats() const;

 private:
  using TileFuture = std::shared_future<std::shared_ptr<const Tile>>;
  struct Pending {
    std::promise<std::shared_ptr<const Tile>> promise;
    TileFuture future;
  };

  TileFuture request(uint32_t tile_id);
  void loader_loop();
  std::string tile_path(uint32_t tile_id) const;

  std::string dir_;
  size_t capacity_;
  Manifest manifest_;
  TileGrid grid_;
  std::unordered_set<uint32_t> available_;

  std::shared_ptr<const Snapshot> snap_;  // accessed via std::atomic_load/store
  mutable std::atomic<uint64_t> clock_{1};

  std::mutex q_mu_;
  std::condition_variable q_cv_;
  std::deque<uint32_t> queue_;
  std::unordered_map<uint32_t, std::shared_ptr<Pending>> pending_;
  bool stop_ = false;
  std::thread loader_;

  mutable std::mutex stats_mu_;
  CacheStats stats_;
  std::deque<double> recent_ms_;
};

// A reader's consistent view of the map for the duration of one query.
// Holds one snapshot; tiles missing from it are fetched through the cache and
// pinned for the lifetime of the view.
class MapView {
 public:
  explicit MapView(TileCache& cache) : cache_(&cache), snap_(cache.snapshot()) {}

  const Tile* tile(uint32_t tile_id) {
    if (tile_id == last_id_) return last_;
    const Tile* t = nullptr;
    auto it = snap_->tiles.find(tile_id);
    if (it != snap_->tiles.end()) {
      t = it->second.get();
    } else if (cache_->has_tile(tile_id)) {
      auto loaded = cache_->get_blocking(tile_id);
      t = loaded.get();
      if (loaded) pinned_.push_back(std::move(loaded));
    }
    if (t) t->last_used.store(cache_->tick(), std::memory_order_relaxed);
    last_id_ = tile_id;
    last_ = t;
    return t;
  }
  const Tile* tile_at(double lat, double lon) { return tile(cache_->grid().tile_of(lat, lon)); }
  TileCache& cache() { return *cache_; }
  const TileGrid& grid() const { return cache_->grid(); }

 private:
  TileCache* cache_;
  std::shared_ptr<const Snapshot> snap_;
  std::vector<std::shared_ptr<const Tile>> pinned_;
  uint32_t last_id_ = UINT32_MAX;
  const Tile* last_ = nullptr;
};

}  // namespace sdmap
