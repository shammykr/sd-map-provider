// gRPC front end for MapQueries.
#pragma once

#include "map_provider.grpc.pb.h"
#include "sdmap/health_monitor.h"
#include "sdmap/map_queries.h"

namespace sdmap {

class MapService final : public v1::MapProvider::Service {
 public:
  MapService(TileCache& cache, const HealthMonitor& health) : queries_(cache), health_(health) {}

  grpc::Status NearestRoad(grpc::ServerContext*, const v1::NearestRoadRequest*,
                           v1::NearestRoadResponse*) override;
  grpc::Status MatchTrace(grpc::ServerContext*, const v1::MatchTraceRequest*,
                          v1::MatchTraceResponse*) override;
  grpc::Status Horizon(grpc::ServerContext*, const v1::HorizonRequest*,
                       grpc::ServerWriter<v1::HorizonUpdate>*) override;
  grpc::Status Health(grpc::ServerContext*, const v1::HealthRequest*, v1::HealthResponse*) override;

 private:
  MapQueries queries_;
  const HealthMonitor& health_;
};

}  // namespace sdmap
