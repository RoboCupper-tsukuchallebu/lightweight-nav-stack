#pragma once

#include <Eigen/Geometry>
#include <limits>
#include <map>
#include <optional>
#include <utility>
#include <vector>

#include "lightnav_obstacle_monitor/obstacle_grid.hpp"

namespace lightnav
{
// World-quantized cells. Directly observed ground clears a cell at once. A cell that the current
// frame cannot confirm (blind radius, no ground and no obstacle returns) is dropped once it has not
// been seen occupied for unobservedMaxAgeSeconds. Infinity keeps such cells until they are observed.
class ObstacleMemory
{
public:
  ObstacleMemory(const GridGeometry & geometry, double blindRadiusMeters, double maxAgeSeconds,
    double jumpDistanceMeters, double jumpAngleRadians, double maxRangeMeters = 10.0,
    double unobservedMaxAgeSeconds = std::numeric_limits<double>::infinity());
  bool update(const std::vector<std::uint8_t> & occupied, const std::vector<std::uint8_t> & ground,
    const Eigen::Isometry3d & worldFromBase, const Eigen::Vector3d & sensorInBase, double nowSeconds);
  std::vector<std::uint8_t> cells(const Eigen::Isometry3d & worldFromBase, double nowSeconds);
  void updateSafetyParameters(double blindRadiusMeters, double maxAgeSeconds,
    double unobservedMaxAgeSeconds);
  // Forgets every cell. The previous pose is kept, so TF jump detection keeps working.
  void clear() {cells_.clear();}
  std::size_t size() const {return cells_.size();}
private:
  using Key = std::pair<long long, long long>;
  Key key(double x, double y) const;
  GridGeometry geometry_;
  double blindRadiusMeters_, maxAgeSeconds_, jumpDistanceMeters_, jumpAngleRadians_, maxRangeMeters_;
  double unobservedMaxAgeSeconds_;
  std::map<Key, double> cells_;
  std::optional<Eigen::Isometry3d> previousPose_;
};
}  // namespace lightnav
