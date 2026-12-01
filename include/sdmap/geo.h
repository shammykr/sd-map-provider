// Small geodesy helpers: haversine, a local equirectangular projection and
// point-to-segment projection. Accurate to well under a metre at city scale.
#pragma once

#include <cmath>
#include <cstdint>

namespace sdmap {

constexpr double kEarthRadiusM = 6371008.8;
constexpr double kDegToRad = M_PI / 180.0;

inline double haversine_m(double lat1, double lon1, double lat2, double lon2) {
  double p1 = lat1 * kDegToRad, p2 = lat2 * kDegToRad;
  double dp = p2 - p1, dl = (lon2 - lon1) * kDegToRad;
  double a = std::sin(dp / 2) * std::sin(dp / 2) +
             std::cos(p1) * std::cos(p2) * std::sin(dl / 2) * std::sin(dl / 2);
  return 2 * kEarthRadiusM * std::asin(std::sqrt(a));
}

// Initial bearing in degrees [0, 360).
inline double bearing_deg(double lat1, double lon1, double lat2, double lon2) {
  double p1 = lat1 * kDegToRad, p2 = lat2 * kDegToRad, dl = (lon2 - lon1) * kDegToRad;
  double y = std::sin(dl) * std::cos(p2);
  double x = std::cos(p1) * std::sin(p2) - std::sin(p1) * std::cos(p2) * std::cos(dl);
  double b = std::atan2(y, x) / kDegToRad;
  return b < 0 ? b + 360.0 : b;
}

inline double angle_diff_deg(double a, double b) {
  double d = std::fabs(a - b);
  return d > 180.0 ? 360.0 - d : d;
}

// Equirectangular projection centred on (lat0, lon0), metres.
struct LocalProj {
  double lat0, lon0, mx, my;
  LocalProj(double lat, double lon)
      : lat0(lat), lon0(lon), mx(kEarthRadiusM * kDegToRad * std::cos(lat * kDegToRad)),
        my(kEarthRadiusM * kDegToRad) {}
  double x(double lon) const { return (lon - lon0) * mx; }
  double y(double lat) const { return (lat - lat0) * my; }
};

struct SegmentProjection {
  double dist_m;  // distance from the projection origin to the segment
  double frac;    // position of the closest point along the segment, 0..1
};

// Projects the origin of `p` onto segment a->b.
inline SegmentProjection project_origin(const LocalProj& p, double alat, double alon,
                                        double blat, double blon) {
  double ax = p.x(alon), ay = p.y(alat);
  double dx = p.x(blon) - ax, dy = p.y(blat) - ay;
  double len2 = dx * dx + dy * dy;
  double t = len2 > 0 ? -(ax * dx + ay * dy) / len2 : 0.0;
  t = t < 0 ? 0 : (t > 1 ? 1 : t);
  double cx = ax + t * dx, cy = ay + t * dy;
  return {std::sqrt(cx * cx + cy * cy), t};
}

// Fixed world grid of square tiles, each split into grid_dim^2 index cells.
struct TileGrid {
  double tile_size_deg = 0.05;
  int grid_dim = 64;

  uint32_t cols() const { return static_cast<uint32_t>(std::lround(360.0 / tile_size_deg)); }
  double cell_deg() const { return tile_size_deg / grid_dim; }
  uint32_t tile_id(uint32_t row, uint32_t col) const { return row * cols() + col; }
  uint32_t tile_of(double lat, double lon) const {
    return tile_id(static_cast<uint32_t>(std::floor((lat + 90.0) / tile_size_deg)),
                   static_cast<uint32_t>(std::floor((lon + 180.0) / tile_size_deg)));
  }
};

}  // namespace sdmap
