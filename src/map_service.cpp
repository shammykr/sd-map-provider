#include "sdmap/map_service.h"

#include <algorithm>

namespace sdmap {

namespace {

constexpr size_t kHorizonMatchWindow = 8;  // GPS points used to match each horizon position

void to_proto(const fb::Edge& e, v1::Edge* out) {
  out->set_way_id(e.way_id());
  out->set_from_node(e.from_node());
  out->set_to_node(e.to_node());
  out->mutable_from()->set_lat(e.from_lat());
  out->mutable_from()->set_lon(e.from_lon());
  out->mutable_to()->set_lat(e.to_lat());
  out->mutable_to()->set_lon(e.to_lon());
  out->set_length_m(e.length_m());
  out->set_speed_limit_kph(e.speed_kph());
  out->set_road_class(static_cast<v1::RoadClass>(e.road_class()));
}

void to_proto(const RoadPosition& p, v1::RoadPosition* out) {
  out->set_found(p.found);
  if (!p.found) return;
  to_proto(p.edge, out->mutable_edge());
  out->mutable_snapped()->set_lat(p.lat);
  out->mutable_snapped()->set_lon(p.lon);
  out->set_distance_m(p.dist_m);
  out->set_offset_m(p.offset_m());
}

std::vector<GpsPoint> from_proto(const google::protobuf::RepeatedPtrField<v1::GpsPoint>& pts) {
  std::vector<GpsPoint> out;
  out.reserve(pts.size());
  for (const auto& p : pts) out.push_back({p.lat(), p.lon(), p.timestamp_ms()});
  return out;
}

}  // namespace

grpc::Status MapService::NearestRoad(grpc::ServerContext*, const v1::NearestRoadRequest* req,
                                     v1::NearestRoadResponse* resp) {
  double radius = req->max_radius_m() > 0 ? req->max_radius_m() : 200.0;
  MapView view(queries_.cache());
  RoadPosition p = queries_.nearest_road(view, req->position().lat(), req->position().lon(), radius);
  to_proto(p, resp->mutable_road());
  return grpc::Status::OK;
}

grpc::Status MapService::MatchTrace(grpc::ServerContext*, const v1::MatchTraceRequest* req,
                                    v1::MatchTraceResponse* resp) {
  MatchParams params;
  if (req->gps_sigma_m() > 0) params.gps_sigma_m = req->gps_sigma_m();
  if (req->search_radius_m() > 0) params.search_radius_m = req->search_radius_m();
  MapView view(queries_.cache());
  auto matched = queries_.match_trace(view, from_proto(req->points()), params);
  uint32_t count = 0;
  for (const auto& m : matched) {
    to_proto(m, resp->add_points());
    count += m.found;
  }
  resp->set_matched_count(count);
  return grpc::Status::OK;
}

grpc::Status MapService::Horizon(grpc::ServerContext* ctx, const v1::HorizonRequest* req,
                                 grpc::ServerWriter<v1::HorizonUpdate>* writer) {
  const double length = req->horizon_m() > 0 ? req->horizon_m() : 1000.0;
  const auto trace = from_proto(req->positions());
  for (size_t i = 0; i < trace.size(); ++i) {
    if (ctx->IsCancelled()) return grpc::Status::CANCELLED;
    // Match a sliding window ending at this position so the vehicle's
    // direction of travel is taken into account, then expand ahead of it.
    MapView view(queries_.cache());
    size_t first = i + 1 > kHorizonMatchWindow ? i + 1 - kHorizonMatchWindow : 0;
    std::vector<GpsPoint> window(trace.begin() + first, trace.begin() + i + 1);
    RoadPosition pos = queries_.match_trace(view, window).back();

    v1::HorizonUpdate update;
    update.set_position_index(static_cast<uint32_t>(i));
    to_proto(pos, update.mutable_position());
    double reach = 0;
    for (const auto& he : queries_.horizon(view, pos, length)) {
      auto* out = update.add_edges();
      to_proto(he.edge, out->mutable_edge());
      out->set_start_m(he.start_m);
      out->set_end_m(he.end_m);
      reach = he.end_m;
    }
    update.set_horizon_length_m(std::min(reach, length));
    if (!writer->Write(update)) break;
  }
  return grpc::Status::OK;
}

grpc::Status MapService::Health(grpc::ServerContext*, const v1::HealthRequest*, v1::HealthResponse* resp) {
  HealthReport r = health_.check();
  switch (r.status) {
    case HealthReport::Status::kServing: resp->set_status(v1::HealthResponse::SERVING); break;
    case HealthReport::Status::kDegraded: resp->set_status(v1::HealthResponse::DEGRADED); break;
    default: resp->set_status(v1::HealthResponse::NOT_LOADED);
  }
  resp->set_loaded(r.loaded);
  resp->set_fresh(r.fresh);
  resp->set_fast(r.fast);
  resp->set_tiles_cached(static_cast<uint32_t>(r.tiles_cached));
  resp->set_tiles_available(static_cast<uint32_t>(r.tiles_available));
  resp->set_tile_load_p50_ms(r.load_p50_ms);
  resp->set_tile_load_p99_ms(r.load_p99_ms);
  resp->set_tile_load_max_ms(r.load_max_ms);
  resp->set_last_tile_load_ms(r.last_load_ms);
  resp->set_data_age_s(r.data_age_s);
  resp->set_snapshot_version(r.snapshot_version);
  resp->set_tiles_loaded_total(r.tiles_loaded);
  resp->set_tiles_evicted_total(r.tiles_evicted);
  resp->set_load_failures_total(r.load_failures);
  resp->set_message(r.message);
  return grpc::Status::OK;
}

}  // namespace sdmap
