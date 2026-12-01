// sd_map_server: serves map queries over gRPC from a directory of tiles.
//
//   sd_map_server --tiles data/tiles [--port 50051] [--cache-tiles 64] [--preload]

#include <grpcpp/grpcpp.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "sdmap/map_service.h"

namespace {

void usage() {
  std::fprintf(stderr,
               "usage: sd_map_server --tiles DIR [--port N] [--cache-tiles N] [--preload]\n");
  std::exit(2);
}

}  // namespace

int main(int argc, char** argv) {
  std::string tiles_dir;
  int port = 50051;
  size_t cache_tiles = 64;
  bool preload = false;
  for (int i = 1; i < argc; ++i) {
    auto arg = [&](const char* name) { return std::strcmp(argv[i], name) == 0 && i + 1 < argc; };
    if (arg("--tiles")) tiles_dir = argv[++i];
    else if (arg("--port")) port = std::atoi(argv[++i]);
    else if (arg("--cache-tiles")) cache_tiles = std::strtoul(argv[++i], nullptr, 10);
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

  sdmap::MapService service(cache);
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
