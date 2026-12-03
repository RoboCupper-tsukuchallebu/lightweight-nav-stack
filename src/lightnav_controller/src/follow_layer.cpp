#include "lightnav_controller/follow_layer.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "lightnav_controller/pure_pursuit.hpp"

namespace lightnav_controller {

namespace {

double distanceBetween(const Point2D& first, const Point2D& second) {
  return std::hypot(first.x_m - second.x_m, first.y_m - second.y_m);
}

// Segments shorter than this (1 mm) have no usable direction (duplicated waypoints).
constexpr double kMinimumSegmentLengthM = 1e-3;

double normalizeAngleRad(double angle_rad) { return std::atan2(std::sin(angle_rad), std::cos(angle_rad)); }

// Direction of the path at each point: the direction of the segment starting at the point. A
// duplicated point takes the direction of the next real segment, and the last point (and trailing
// duplicates) take the direction of the last real segment. NaN when the path has no real segment.
std::vector<double> computePathHeadings(const std::vector<Point2D>& path_points) {
  std::vector<double> headings_rad(path_points.size(), std::numeric_limits<double>::quiet_NaN());
  double following_heading_rad = std::numeric_limits<double>::quiet_NaN();
  // The last real segment gives the heading of the trailing points.
  for (std::size_t index = path_points.size(); index-- > 1;) {
    if (distanceBetween(path_points[index - 1], path_points[index]) >= kMinimumSegmentLengthM) {
      following_heading_rad = std::atan2(path_points[index].y_m - path_points[index - 1].y_m,
                                         path_points[index].x_m - path_points[index - 1].x_m);
      break;
    }
  }
  for (std::size_t index = path_points.size(); index-- > 0;) {
    if (index + 1 < path_points.size() &&
        distanceBetween(path_points[index], path_points[index + 1]) >= kMinimumSegmentLengthM) {
      following_heading_rad = std::atan2(path_points[index + 1].y_m - path_points[index].y_m,
                                         path_points[index + 1].x_m - path_points[index].x_m);
    }
    headings_rad[index] = following_heading_rad;
  }
  return headings_rad;
}

FollowResult makeStopResult(StopReason reason) {
  FollowResult result;
  result.output.reason = reason;
  return result;
}

}  // namespace

FollowLayer::FollowLayer(const FollowParameters& parameters) : parameters_(parameters) {}

bool FollowLayer::tryAcceptPath(std::uint32_t session_id, std::uint32_t path_id,
                                std::vector<Point2D> path_points) {
  if (session_id == 0) {
    return false;
  }
  const bool is_new_session = session_id != session_id_;
  if (!is_new_session && path_id < path_id_) {
    return false;
  }
  session_id_ = session_id;
  path_id_ = path_id;
  path_points_ = std::move(path_points);
  cumulative_length_m_.assign(path_points_.size(), 0.0);
  for (std::size_t index = 1; index < path_points_.size(); ++index) {
    cumulative_length_m_[index] =
        cumulative_length_m_[index - 1] + distanceBetween(path_points_[index - 1], path_points_[index]);
  }
  path_heading_rad_ = computePathHeadings(path_points_);
  closest_index_ = 0;
  is_aligning_ = false;
  return true;
}

bool FollowLayer::isOpposedToHeading(std::size_t index, double vehicle_yaw_rad) const {
  const double path_heading_rad = path_heading_rad_[index];
  if (std::isnan(path_heading_rad)) {
    return false;
  }
  const double difference_rad = std::fabs(normalizeAngleRad(path_heading_rad - vehicle_yaw_rad));
  return difference_rad > parameters_.nearest_max_heading_difference_rad;
}

FollowResult FollowLayer::compute(const Pose2D& pose, const FollowInputs& inputs) {
  if (path_id_ == 0 || path_points_.empty()) {
    return makeStopResult(StopReason::kNoPath);
  }

  // Nearest point: search forward from the previous index within search_window_m. Points whose
  // path direction is nearly opposite to the vehicle heading are skipped, so that a return leg
  // over the same ground is not taken for the outbound leg (Issue #113). The previous index is
  // always a candidate, whatever its direction: the index never goes back and is never lost.
  const Point2D body{pose.x_m, pose.y_m};
  double nearest_distance_m = std::numeric_limits<double>::infinity();
  std::size_t nearest_index = closest_index_;
  for (std::size_t index = closest_index_; index < path_points_.size(); ++index) {
    if (cumulative_length_m_[index] - cumulative_length_m_[closest_index_] >
        parameters_.search_window_m) {
      break;
    }
    if (index != closest_index_ && isOpposedToHeading(index, pose.yaw_rad)) {
      continue;
    }
    const double distance_m = distanceBetween(body, path_points_[index]);
    if (distance_m < nearest_distance_m) {
      nearest_distance_m = distance_m;
      nearest_index = index;
    }
  }
  closest_index_ = nearest_index;

  FollowResult result;
  result.closest_index = nearest_index;
  result.path_deviation_m = nearest_distance_m;
  result.remaining_distance_m = cumulative_length_m_.back() - cumulative_length_m_[nearest_index];

  if (!inputs.is_obstacle_status_fresh) {
    result.output.reason = StopReason::kObstacleStale;
    return result;
  }
  if (result.remaining_distance_m < parameters_.goal_tolerance_m) {
    result.output.reason = StopReason::kAtPathEnd;
    return result;
  }

  // Lookahead target: first point at least lookahead_m of arc length ahead.
  std::size_t target_index = nearest_index;
  while (target_index + 1 < path_points_.size() &&
         cumulative_length_m_[target_index] - cumulative_length_m_[nearest_index] <
             parameters_.lookahead_m) {
    ++target_index;
  }
  const Point2D& target = path_points_[target_index];
  PurePursuitParameters pursuit_parameters;
  pursuit_parameters.v_max_mps = parameters_.v_max_mps;
  pursuit_parameters.v_min_mps = parameters_.v_min_mps;
  pursuit_parameters.v_slow_mps = parameters_.v_slow_mps;
  pursuit_parameters.w_max_rps = parameters_.w_max_rps;
  pursuit_parameters.w_rotate_rps = parameters_.w_rotate_rps;
  pursuit_parameters.k_end_per_s = parameters_.k_end_per_s;
  pursuit_parameters.rotate_in_place_heading_rad = parameters_.rotate_in_place_heading_rad;
  const PurePursuitResult pursuit = computePurePursuit(
      pose, target, result.remaining_distance_m, is_aligning_, inputs.is_stop_zone_occupied,
      inputs.is_slow_zone_occupied, pursuit_parameters);
  is_aligning_ = pursuit.is_aligning;
  result.output = pursuit.output;
  return result;
}

}  // namespace lightnav_controller
