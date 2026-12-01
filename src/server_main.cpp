// sd_map_server: serves map queries over gRPC from a directory of tiles.
//
//   sd_map_server --tiles data/tiles [--port 50051] [--cache-tiles 128] [--preload]
//                 [--health-interval-s 10] [--max-data-age-h 720] [--max-load-ms 20]

#include <grpcpp/grpcpp.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "sdmap/map_service.h"

namespace {

void usage() {
  std::fprintf(stderr,
               "usage: sd_map_server --tiles DIR [--port N] [--cache-tiles N] [--preload]\n"
               "                     [--health-interval-s S] [--max-data-age-h H] [--max-load-ms MS]\n");
  std::exit(2);
}

}  // namespace

int main(int argc, char** argv) {
  std::string tiles_dir;
  int port = 50051;
  size_t cache_tiles = 128;
  bool preload = false;
  sdmap::HealthConfig health_cfg;
  for (int i = 1; i < argc; ++i) {
    auto arg = [&](const char* name) { return std::strcmp(argv[i], name) == 0 && i + 1 < argc; };
    if (arg("--tiles")) tiles_dir = argv[++i];
    else if (arg("--port")) port = std::atoi(argv[++i]);
    else if (arg("--cache-tiles")) cache_tiles = std::strtoul(argv[++i], nullptr, 10);
    else if (arg("--health-interval-s")) health_cfg.interval_s = std::atof(argv[++i]);
    else if (arg("--max-data-age-h")) health_cfg.max_data_age_s = std::atof(argv[++i]) * 3600.0;
    else if (arg("--max-load-ms")) health_cfg.max_load_ms = std::atof(argv[++i]);
    else if (std::strcmp(argv[i], "--preload") == 0) preload = true;
    else usage();
  }
  if (tiles_dir.empty()) usage();

  sdmap::TileCache cache(tiles_dir, cache_tiles);
  std::string err;
  if (!cache.init(&err)) {
    std::fprintf(stderr, "error: %s\n", err.c_str());
    return 1;
  }
  const auto& m = cache.manifest();
  std::printf("map: %s, %llu tiles, %llu nodes, %llu edges (cache capacity %zu)\n", m.source.c_str(),
              (unsigned long long)m.tiles, (unsigned long long)m.nodes, (unsigned long long)m.edges,
              cache.capacity());
  if (preload) {
    cache.preload_all();
    std::printf("preloaded %zu tiles\n", cache.stats().cached);
  }

  sdmap::HealthMonitor health(cache, health_cfg);
  health.start();

  sdmap::MapService service(cache, health);
  std::string addr = "0.0.0.0:" + std::to_string(port);
  grpc::ServerBuilder builder;
  builder.AddListeningPort(addr, grpc::InsecureServerCredentials());
  builder.RegisterService(&service);
  std::unique_ptr<grpc::Server> server = builder.BuildAndStart();
  if (!server) {
    std::fprintf(stderr, "error: could not listen on %s\n", addr.c_str());
    return 1;
  }
  std::printf("sd_map_server listening on %s\n", addr.c_str());
  std::fflush(stdout);
  server->Wait();
  return 0;
}
