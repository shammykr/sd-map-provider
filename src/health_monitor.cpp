#include "sdmap/health_monitor.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <ctime>

namespace sdmap {

namespace {
double percentile(std::vector<double> v, double p) {
  if (v.empty()) return 0;
  std::sort(v.begin(), v.end());
  size_t idx = static_cast<size_t>(p * (v.size() - 1) + 0.5);
  return v[std::min(idx, v.size() - 1)];
}
}  // namespace

const char* status_name(HealthReport::Status s) {
  switch (s) {
    case HealthReport::Status::kServing: return "SERVING";
    case HealthReport::Status::kDegraded: return "DEGRADED";
    default: return "NOT_LOADED";
  }
}

HealthReport HealthMonitor::check() const {
  CacheStats s = cache_.stats();
  HealthReport r;
  r.tiles_cached = s.cached;
  r.tiles_available = s.available;
  r.snapshot_version = s.snapshot_version;
  r.tiles_loaded = s.loads;
  r.tiles_evicted = s.evictions;
  r.load_failures = s.load_failures;
  r.last_load_ms = s.last_load_ms;
  r.load_p50_ms = percentile(s.recent_load_ms, 0.50);
  r.load_p99_ms = percentile(s.recent_load_ms, 0.99);
  r.load_max_ms = s.recent_load_ms.empty() ? 0 : *std::max_element(s.recent_load_ms.begin(), s.recent_load_ms.end());
  r.data_age_s = std::difftime(std::time(nullptr), static_cast<std::time_t>(cache_.manifest().created_unix));

  r.loaded = r.tiles_cached > 0;
  r.fresh = r.data_age_s <= cfg_.max_data_age_s;
  r.fast = r.load_p99_ms <= cfg_.max_load_ms;
  if (!r.loaded) {
    r.status = HealthReport::Status::kNotLoaded;
    r.message = r.tiles_available ? "no tiles loaded yet" : "no tiles available";
  } else if (!r.fresh || !r.fast) {
    r.status = HealthReport::Status::kDegraded;
    r.message = !r.fresh ? "map data is stale" : "tile loads are slow";
  } else {
    r.status = HealthReport::Status::kServing;
    r.message = "ok";
  }
  return r;
}

HealthReport HealthMonitor::latest() const {
  std::lock_guard<std::mutex> lk(mu_);
  return latest_;
}

void HealthMonitor::start() {
  {
    std::lock_guard<std::mutex> lk(mu_);
    latest_ = check();
    stop_ = false;
  }
  thread_ = std::thread(&HealthMonitor::run, this);
}

void HealthMonitor::stop() {
  {
    std::lock_guard<std::mutex> lk(mu_);
    stop_ = true;
  }
  cv_.notify_all();
  if (thread_.joinable()) thread_.join();
}

void HealthMonitor::run() {
  const auto interval = std::chrono::duration<double>(cfg_.interval_s);
  std::unique_lock<std::mutex> lk(mu_);
  while (!stop_) {
    lk.unlock();
    HealthReport r = check();
    std::printf(
        "[health] status=%s tiles=%zu/%zu snapshot=v%llu load_ms p50=%.2f p99=%.2f last=%.2f "
        "loads=%llu evictions=%llu failures=%llu data_age=%.1fh (%s)\n",
        status_name(r.status), r.tiles_cached, r.tiles_available, (unsigned long long)r.snapshot_version,
        r.load_p50_ms, r.load_p99_ms, r.last_load_ms, (unsigned long long)r.tiles_loaded,
        (unsigned long long)r.tiles_evicted, (unsigned long long)r.load_failures, r.data_age_s / 3600.0,
        r.message.c_str());
    std::fflush(stdout);
    lk.lock();
    latest_ = std::move(r);
    cv_.wait_for(lk, interval, [&] { return stop_; });
  }
}

}  // namespace sdmap
