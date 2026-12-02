#include "lightnav_controller/local_goal.hpp"

#include <algorithm>
#include <cmath>

namespace lightnav_controller {

namespace {

constexpr double kPi = 3.14159265358979323846;
// Absorbs the floating point error of summed segment lengths so that a point
// exactly goal_distance_m away is picked.
constexpr double kArcLengthToleranceM = 1e-6;
constexpr double kZeroLengthSegmentM = 1e-9;
constexpr double kGridEdgeMarginCells = 1.0;

bool isFinitePositive(double value) { return std::isfinite(value) && value > 0.0; }

bool areParametersValid(const LocalGoalParameters& parameters) {
  return isFinitePositive(parameters.goal_distance_m) && std::isfinite(parameters.search_ahead_m) &&
         parameters.search_ahead_m >= 0.0 && std::isfinite(parameters.max_heading_difference_rad) &&
         parameters.max_heading_difference_rad >= 0.0 &&
         std::isfinite(parameters.reversal_release_m) && parameters.reversal_release_m >= 0.0;
}

bool isGridUsable(const LocalGrid& grid) {
  return grid.width_cells > 0 && grid.height_cells > 0 && isFinitePositive(grid.resolution_m) &&
         grid.cells.size() >= grid.width_cells * grid.height_cells;
}

double distanceBetween(const Point2D& first, const Point2D& second) {
  return std::hypot(second.x_m - first.x_m, second.y_m - first.y_m);
}

Point2D toBody(const Pose2D& pose, const Point2D& point_in_map) {
  const double delta_x_m = point_in_map.x_m - pose.x_m;
  const double delta_y_m = point_in_map.y_m - pose.y_m;
  return Point2D{std::cos(pose.yaw_rad) * delta_x_m + std::sin(pose.yaw_rad) * delta_y_m,
                 -std::sin(pose.yaw_rad) * delta_x_m + std::cos(pose.yaw_rad) * delta_y_m};
}

bool isInsideGridWithMargin(const LocalGrid& grid, const Pose2D& pose, const Point2D& point_in_map) {
  const Point2D body = toBody(pose, point_in_map);
  const double column = std::floor((body.x_m - grid.origin_x_m) / grid.resolution_m);
  const double row = std::floor((body.y_m - grid.origin_y_m) / grid.resolution_m);
  return column >= kGridEdgeMarginCells && row >= kGridEdgeMarginCells &&
         column <= static_cast<double>(grid.width_cells) - 1.0 - kGridEdgeMarginCells &&
         row <= static_cast<double>(grid.height_cells) - 1.0 - kGridEdgeMarginCells;
}

bool isFreeCell(const LocalGrid& grid, const Pose2D& pose, const Point2D& point_in_map) {
  const Point2D body = toBody(pose, point_in_map);
  return !grid.isOccupiedInBody(body.x_m, body.y_m);
}

// Direction of the segment index -> index + 1. Empty for a zero length segment
// and for the last point.
std::optional<double> segmentHeading(const std::vector<Point2D>& path_points, std::size_t index) {
  if (index + 1 >= path_points.size() ||
      distanceBetween(path_points[index], path_points[index + 1]) < kZeroLengthSegmentM) {
    return std::nullopt;
  }
  return std::atan2(path_points[index + 1].y_m - path_points[index].y_m,
                    path_points[index + 1].x_m - path_points[index].x_m);
}

double absoluteHeadingDifferenceRad(double first_rad, double second_rad) {
  double difference_rad = std::fmod(first_rad - second_rad, 2.0 * kPi);
  if (difference_rad > kPi) {
    difference_rad -= 2.0 * kPi;
  } else if (difference_rad < -kPi) {
    difference_rad += 2.0 * kPi;
  }
  return std::fabs(difference_rad);
}

// First point at or after first_index whose outgoing direction differs from the
// direction at first_index (the first segment with a direction) by more than
// max_difference_rad.
std::optional<std::size_t> findReversalIndex(const std::vector<Point2D>& path_points,
                                             std::size_t first_index, double max_difference_rad) {
  std::optional<double> reference_heading_rad;
  for (std::size_t index = first_index; index + 1 < path_points.size(); ++index) {
    const std::optional<double> heading_rad = segmentHeading(path_points, index);
    if (!heading_rad) {
      continue;
    }
    if (!reference_heading_rad) {
      reference_heading_rad = heading_rad;
      continue;
    }
    if (absoluteHeadingDifferenceRad(*heading_rad, *reference_heading_rad) > max_difference_rad) {
      return index;
    }
  }
  return std::nullopt;
}

// arc_length_m[index] is the path length from first_index to index (0 before).
std::vector<double> arcLengthsFrom(const std::vector<Point2D>& path_points, std::size_t first_index) {
  std::vector<double> arc_length_m(path_points.size(), 0.0);
  for (std::size_t index = first_index + 1; index < path_points.size(); ++index) {
    arc_length_m[index] =
        arc_length_m[index - 1] + distanceBetween(path_points[index - 1], path_points[index]);
  }
  return arc_length_m;
}

std::size_t firstIndexAtDistance(const std::vector<double>& arc_length_m, std::size_t first_index,
                                 double distance_m) {
  for (std::size_t index = first_index; index < arc_length_m.size(); ++index) {
    if (arc_length_m[index] + kArcLengthToleranceM >= distance_m) {
      return index;
    }
  }
  return arc_length_m.size() - 1;
}

}  // namespace

std::optional<LocalGoal> selectLocalGoal(const std::vector<Point2D>& path_points,
                                         std::size_t closest_index, const Pose2D& pose,
                                         const LocalGrid& grid,
                                         const LocalGoalParameters& parameters) {
  if (path_points.empty() || !areParametersValid(parameters) || !isGridUsable(grid)) {
    return std::nullopt;
  }
  const std::size_t first_index = std::min(closest_index, path_points.size() - 1);
  const std::vector<double> arc_length_m = arcLengthsFrom(path_points, first_index);

  // Rules 1 to 3: the base goal.
  std::size_t goal_index = firstIndexAtDistance(arc_length_m, first_index, parameters.goal_distance_m);
  const std::optional<std::size_t> reversal_index =
      findReversalIndex(path_points, first_index, parameters.max_heading_difference_rad);
  if (reversal_index &&
      arc_length_m[*reversal_index] - arc_length_m[first_index] >= parameters.reversal_release_m) {
    goal_index = std::min(goal_index, *reversal_index);
  }

  // Rule 4: keep the goal inside the grid by moving back toward closest_index.
  while (!isInsideGridWithMargin(grid, pose, path_points[goal_index])) {
    if (goal_index == first_index) {
      return std::nullopt;
    }
    --goal_index;
  }
  if (isFreeCell(grid, pose, path_points[goal_index])) {
    return LocalGoal{goal_index, path_points[goal_index]};
  }

  // Rules 5 and 6: an occupied goal moves forward to the first free point in the grid.
  for (std::size_t index = goal_index + 1; index < path_points.size(); ++index) {
    if (arc_length_m[index] - arc_length_m[goal_index] > parameters.search_ahead_m + kArcLengthToleranceM) {
      break;
    }
    if (isInsideGridWithMargin(grid, pose, path_points[index]) &&
        isFreeCell(grid, pose, path_points[index])) {
      return LocalGoal{index, path_points[index]};
    }
  }
  return std::nullopt;
}

}  // namespace lightnav_controller
