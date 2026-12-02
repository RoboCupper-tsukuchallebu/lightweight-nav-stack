#include "lightnav_controller/local_goal.hpp"

#include <algorithm>
#include <cmath>

namespace lightnav_controller {

namespace {

constexpr double kPi = 3.14159265358979323846;
// Absorbs the floating point error of summed segment lengths so that a point
// exactly goal_distance_m away is picked.
constexpr double kArcLengthToleranceM = 1e-6;
// Shorter segments (nearly repeated waypoints) have a noisy direction and could
// look like a reversal. 1 mm is far below the 0.1 m path spacing.
constexpr double kZeroLengthSegmentM = 1e-3;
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

struct Reversal {
  std::size_t index{0};
  double arc_length_m{0.0};  // path length from the first point to the reversal point
};

// First point in [first_index, end_index) whose outgoing direction differs from
// the direction at first_index (the first segment with a direction) by more than
// max_difference_rad. Stops at end_index so the cost does not grow with the path.
std::optional<Reversal> findReversal(const std::vector<Point2D>& path_points, std::size_t first_index,
                                     std::size_t end_index, double max_difference_rad) {
  std::optional<double> reference_heading_rad;
  double arc_length_m = 0.0;
  for (std::size_t index = first_index; index < end_index && index + 1 < path_points.size(); ++index) {
    const std::optional<double> heading_rad = segmentHeading(path_points, index);
    if (heading_rad) {
      if (!reference_heading_rad) {
        reference_heading_rad = heading_rad;
      } else if (absoluteHeadingDifferenceRad(*heading_rad, *reference_heading_rad) >
                 max_difference_rad) {
        return Reversal{index, arc_length_m};
      }
    }
    arc_length_m += distanceBetween(path_points[index], path_points[index + 1]);
  }
  return std::nullopt;
}

// First point at least distance_m of arc length after first_index, or the last
// point when the path is shorter. Stops there, so it never reads further.
std::size_t firstIndexAtDistance(const std::vector<Point2D>& path_points, std::size_t first_index,
                                 double distance_m) {
  double arc_length_m = 0.0;
  for (std::size_t index = first_index; index + 1 < path_points.size(); ++index) {
    if (arc_length_m + kArcLengthToleranceM >= distance_m) {
      return index;
    }
    arc_length_m += distanceBetween(path_points[index], path_points[index + 1]);
  }
  return path_points.size() - 1;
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

  // Rules 1 to 3: the base goal. Only the path up to the base goal is read: a
  // reversal beyond it cannot lower the goal.
  std::size_t goal_index = firstIndexAtDistance(path_points, first_index, parameters.goal_distance_m);
  const std::optional<Reversal> reversal =
      findReversal(path_points, first_index, goal_index, parameters.max_heading_difference_rad);
  // A reversal closer than the release distance is no limit (within the tolerance
  // the limit stays, so the result does not flip on floating point noise).
  if (reversal && reversal->arc_length_m + kArcLengthToleranceM >= parameters.reversal_release_m) {
    goal_index = std::min(goal_index, reversal->index);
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

  // Rules 5 and 6: an occupied goal moves forward to the first free point in the
  // grid, measured from this (possibly moved back) goal. Points outside the grid
  // are skipped.
  double searched_length_m = 0.0;
  for (std::size_t index = goal_index + 1; index < path_points.size(); ++index) {
    searched_length_m += distanceBetween(path_points[index - 1], path_points[index]);
    if (searched_length_m > parameters.search_ahead_m + kArcLengthToleranceM) {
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
