// sd_map_client: small demo consumer of the map provider.
//
//   sd_map_client [--server localhost:50051] [--trace tools/sample_trace.csv]
//
// Calls NearestRoad for the first trace point, MatchTrace for the whole trace
// then consumes the Horizon stream for the trace positions and finally asks
// for the service's Health report.

#include <grpcpp/grpcpp.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>

#include "map_provider.grpc.pb.h"

using sdmap::v1::MapProvider;

namespace {

bool load_trace(const std::string& path, google::protobuf::RepeatedPtrField<sdmap::v1::GpsPoint>* out) {
  std::ifstream in(path);
  if (!in) return false;
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#' || line.rfind("lat", 0) == 0) continue;
    std::stringstream ss(line);
    double lat, lon;
    long long ts = 0;
    char c;
    if (!(ss >> lat >> c >> lon)) continue;
    ss >> c >> ts;
    auto* p = out->Add();
    p->set_lat(lat);
    p->set_lon(lon);
    p->set_timestamp_ms(ts);
  }
  return !out->empty();
}

std::string road_class_name(int c) {
  return std::string(sdmap::v1::RoadClass_Name(static_cast<sdmap::v1::RoadClass>(c)));
}

}  // namespace

int main(int argc, char** argv) {
  std::string server = "localhost:50051", trace_path = "tools/sample_trace.csv";
  for (int i = 1; i + 1 < argc; i += 2) {
    if (!std::strcmp(argv[i], "--server")) server = argv[i + 1];
    else if (!std::strcmp(argv[i], "--trace")) trace_path = argv[i + 1];
  }

  sdmap::v1::MatchTraceRequest match_req;
  if (!load_trace(trace_path, match_req.mutable_points())) {
    std::fprintf(stderr, "cannot read trace %s\n", trace_path.c_str());
    return 1;
  }
  auto stub = MapProvider::NewStub(grpc::CreateChannel(server, grpc::InsecureChannelCredentials()));

  // NearestRoad
  {
    grpc::ClientContext ctx;
    sdmap::v1::NearestRoadRequest req;
    req.mutable_position()->set_lat(match_req.points(0).lat());
    req.mutable_position()->set_lon(match_req.points(0).lon());
    sdmap::v1::NearestRoadResponse resp;
    grpc::Status s = stub->NearestRoad(&ctx, req, &resp);
    if (!s.ok()) {
      std::fprintf(stderr, "NearestRoad failed: %s\n", s.error_message().c_str());
      return 1;
    }
    const auto& r = resp.road();
    std::printf("NearestRoad: found=%d way=%lld class=%s speed=%u km/h distance=%.1f m\n", r.found(),
                (long long)r.edge().way_id(), road_class_name(r.edge().road_class()).c_str(),
                r.edge().speed_limit_kph(), r.distance_m());
  }

  // MatchTrace
  {
    grpc::ClientContext ctx;
    sdmap::v1::MatchTraceResponse resp;
    grpc::Status s = stub->MatchTrace(&ctx, match_req, &resp);
    if (!s.ok()) {
      std::fprintf(stderr, "MatchTrace failed: %s\n", s.error_message().c_str());
      return 1;
    }
    double sum = 0;
    long long last_way = -1;
    int ways = 0;
    for (const auto& p : resp.points()) {
      if (!p.found()) continue;
      sum += p.distance_m();
      if (p.edge().way_id() != last_way) ++ways, last_way = p.edge().way_id();
    }
    std::printf("MatchTrace: %u/%d points matched, mean GPS offset %.1f m, %d way changes\n",
                resp.matched_count(), resp.points_size(), resp.matched_count() ? sum / resp.matched_count() : 0.0,
                ways);
  }

  // Horizon (server streaming)
  {
    grpc::ClientContext ctx;
    sdmap::v1::HorizonRequest req;
    *req.mutable_positions() = match_req.points();
    req.set_horizon_m(1000);
    auto reader = stub->Horizon(&ctx, req);
    sdmap::v1::HorizonUpdate u;
    int n = 0;
    while (reader->Read(&u)) {
      if (n++ % 10 == 0)
        std::printf("Horizon[%3u]: way=%lld %d edges ahead, %.0f m, next speed limits:", u.position_index(),
                    (long long)u.position().edge().way_id(), u.edges_size(), u.horizon_length_m());
      if ((n - 1) % 10 == 0) {
        uint32_t last = 0;
        int shown = 0;
        for (const auto& e : u.edges()) {
          if (e.edge().speed_limit_kph() != last && shown < 4) {
            std::printf(" %u@%.0fm", e.edge().speed_limit_kph(), std::max(0.0, e.start_m()));
            last = e.edge().speed_limit_kph();
            ++shown;
          }
        }
        std::printf("\n");
      }
    }
    grpc::Status s = reader->Finish();
    std::printf("Horizon: received %d updates (%s)\n", n, s.ok() ? "ok" : s.error_message().c_str());
  }

  // Health
  {
    grpc::ClientContext ctx;
    sdmap::v1::HealthResponse h;
    grpc::Status s = stub->Health(&ctx, sdmap::v1::HealthRequest(), &h);
    if (!s.ok()) {
      std::fprintf(stderr, "Health failed: %s\n", s.error_message().c_str());
      return 1;
    }
    std::printf("Health: %s loaded=%d fresh=%d fast=%d tiles=%u/%u load p50=%.2f ms p99=%.2f ms "
                "data age=%.1f h (%s)\n",
                std::string(sdmap::v1::HealthResponse::Status_Name(h.status())).c_str(), h.loaded(), h.fresh(), h.fast(),
                h.tiles_cached(), h.tiles_available(), h.tile_load_p50_ms(), h.tile_load_p99_ms(),
                h.data_age_s() / 3600.0, h.message().c_str());
  }
  return 0;
}
