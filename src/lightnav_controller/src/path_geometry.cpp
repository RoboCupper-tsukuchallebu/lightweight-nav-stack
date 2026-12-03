#include "lightnav_controller/path_geometry.hpp"

#include <algorithm>
#include <cmath>

namespace lightnav_controller {

double distanceBetween(const Point2D& first, const Point2D& second) {
  return std::hypot(first.x_m - second.x_m, first.y_m - second.y_m);
}

Point2D toBody(const Pose2D& pose, const Point2D& point_in_map) {
  const double delta_x_m = point_in_map.x_m - pose.x_m;
  const double delta_y_m = point_in_map.y_m - pose.y_m;
  return Point2D{std::cos(pose.yaw_rad) * delta_x_m + std::sin(pose.yaw_rad) * delta_y_m,
                 -std::sin(pose.yaw_rad) * delta_x_m + std::cos(pose.yaw_rad) * delta_y_m};
}

Point2D toWorld(const Pose2D& pose, const Point2D& point_in_body) {
  return Point2D{
      pose.x_m + std::cos(pose.yaw_rad) * point_in_body.x_m - std::sin(pose.yaw_rad) * point_in_body.y_m,
      pose.y_m + std::sin(pose.yaw_rad) * point_in_body.x_m + std::cos(pose.yaw_rad) * point_in_body.y_m};
}

double distanceToSegment(const Point2D& point, const Point2D& start, const Point2D& end) {
  const double segment_x_m = end.x_m - start.x_m;
  const double segment_y_m = end.y_m - start.y_m;
  const double squared_length_m2 = segment_x_m * segment_x_m + segment_y_m * segment_y_m;
  if (squared_length_m2 <= 0.0) {
    return distanceBetween(point, start);
  }
  const double ratio = std::clamp(((point.x_m - start.x_m) * segment_x_m +
                                   (point.y_m - start.y_m) * segment_y_m) / squared_length_m2,
                                  0.0, 1.0);
  return distanceBetween(point, Point2D{start.x_m + ratio * segment_x_m, start.y_m + ratio * segment_y_m});
}

double distanceToPath(const Point2D& point, const std::vector<Point2D>& path_points,
                      std::size_t first, std::size_t last) {
  double nearest_m = distanceBetween(point, path_points[first]);
  for (std::size_t index = first + 1; index <= last; ++index) {
    nearest_m = std::min(nearest_m, distanceToSegment(point, path_points[index - 1], path_points[index]));
  }
  return nearest_m;
}

std::size_t windowEnd(const std::vector<Point2D>& path_points, std::size_t first, double distance_m) {
  std::size_t index = first;
  double travelled_m = 0.0;
  while (index + 1 < path_points.size() && travelled_m < distance_m) {
    travelled_m += distanceBetween(path_points[index], path_points[index + 1]);
    ++index;
  }
  return index;
}

}  // namespace lightnav_controller
