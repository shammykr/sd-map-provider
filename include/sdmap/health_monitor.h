// Background health monitor: periodically checks whether the map data is
// loaded, fresh (tile set younger than max_data_age_s) and fast (p99 tile
// load latency under max_load_ms), logs a line and keeps the latest report
// for the gRPC Health RPC.
#pragma once

#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

#include "sdmap/tile_cache.h"

namespace sdmap {

struct HealthConfig {
  double interval_s = 10.0;
  double max_data_age_s = 30 * 24 * 3600.0;  // 30 days
  double max_load_ms = 20.0;
};

struct HealthReport {
  enum class Status { kNotLoaded, kServing, kDegraded };
  Status status = Status::kNotLoaded;
  bool loaded = false, fresh = false, fast = false;
  size_t tiles_cached = 0, tiles_available = 0;
  double load_p50_ms = 0, load_p99_ms = 0, load_max_ms = 0, last_load_ms = 0;
  double data_age_s = 0;
  uint64_t snapshot_version = 0, tiles_loaded = 0, tiles_evicted = 0, load_failures = 0;
  std::string message;
};

const char* status_name(HealthReport::Status s);

class HealthMonitor {
 public:
  HealthMonitor(TileCache& cache, HealthConfig cfg) : cache_(cache), cfg_(cfg) {}
  ~HealthMonitor() { stop(); }

  void start();
  void stop();
  HealthReport check() const;   // compute a fresh report now
  HealthReport latest() const;  // last report from the monitor thread

 private:
  void run();

  TileCache& cache_;
  HealthConfig cfg_;
  mutable std::mutex mu_;
  std::condition_variable cv_;
  bool stop_ = false;
  HealthReport latest_;
  std::thread thread_;
};

}  // namespace sdmap
