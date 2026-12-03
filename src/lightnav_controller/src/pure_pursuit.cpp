#include "lightnav_controller/pure_pursuit.hpp"

#include <algorithm>
#include <cmath>

namespace lightnav_controller {

namespace {

constexpr double kMinimumCurvature = 1e-3;
constexpr double kAligningReleaseRatio = 0.8;

}  // namespace

PurePursuitResult computePurePursuit(const Pose2D& pose, const Point2D& target,
                                     double remaining_distance_m, bool was_aligning,
                                     bool is_stop_zone_occupied, bool is_slow_zone_occupied,
                                     const PurePursuitParameters& parameters) {
  const double delta_x_m = target.x_m - pose.x_m;
  const double delta_y_m = target.y_m - pose.y_m;
  const double forward_m = std::cos(pose.yaw_rad) * delta_x_m + std::sin(pose.yaw_rad) * delta_y_m;
  const double lateral_m = -std::sin(pose.yaw_rad) * delta_x_m + std::cos(pose.yaw_rad) * delta_y_m;
  const double squared_distance_m2 = delta_x_m * delta_x_m + delta_y_m * delta_y_m;
  const double heading_error_rad = std::atan2(lateral_m, forward_m);

  PurePursuitResult result;
  result.output.is_asserted = true;
  result.output.reason = StopReason::kOk;

  const double rotate_threshold_rad = was_aligning
                                          ? parameters.rotate_in_place_heading_rad * kAligningReleaseRatio
                                          : parameters.rotate_in_place_heading_rad;
  if (std::fabs(heading_error_rad) > rotate_threshold_rad) {
    result.is_aligning = true;
    const double turn_sign = lateral_m >= 0.0 ? 1.0 : -1.0;
    result.output.twist = Twist2D{0.0, turn_sign * parameters.w_rotate_rps};
    return result;
  }
  result.is_aligning = false;
  if (is_stop_zone_occupied || squared_distance_m2 < kMinimumCurvature * kMinimumCurvature) {
    result.output.is_asserted = false;
    result.output.reason = StopReason::kBlocked;
    return result;
  }

  const double curvature_per_m = 2.0 * lateral_m / squared_distance_m2;
  const double curve_limit_mps =
      std::min(parameters.v_max_mps,
               parameters.w_max_rps / std::max(std::fabs(curvature_per_m), kMinimumCurvature));
  // The v_min floor does not apply near the end, where k_end must reach 0.
  double linear_mps = std::min(std::max(curve_limit_mps, parameters.v_min_mps),
                               parameters.k_end_per_s * remaining_distance_m);
  if (is_slow_zone_occupied) {
    linear_mps = std::min(linear_mps, parameters.v_slow_mps);
  }
  const double angular_rps =
      std::clamp(linear_mps * curvature_per_m, -parameters.w_max_rps, parameters.w_max_rps);
  result.output.twist = Twist2D{linear_mps, angular_rps};
  return result;
}

}  // namespace lightnav_controller
