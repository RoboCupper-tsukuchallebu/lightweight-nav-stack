#include "lightnav_controller/align_layer.hpp"

#include <algorithm>
#include <cmath>

namespace lightnav_controller {

namespace {

double normalizeAngleRad(double angle_rad) { return std::atan2(std::sin(angle_rad), std::cos(angle_rad)); }

LayerOutput makeHold(StopReason reason) {
  LayerOutput output;
  output.reason = reason;
  return output;
}

}  // namespace

void HeadingAlignLayer::start(std::optional<double> target_yaw_rad) {
  is_active_ = true;
  is_aligned_ = false;
  target_yaw_rad_ = target_yaw_rad;
}

void HeadingAlignLayer::clear() {
  is_active_ = false;
  is_aligned_ = false;
  target_yaw_rad_.reset();
}

LayerOutput HeadingAlignLayer::compute(double yaw_rad, const AlignInputs& inputs) {
  if (!target_yaw_rad_.has_value() || !std::isfinite(*target_yaw_rad_) || !std::isfinite(yaw_rad)) {
    return makeHold(StopReason::kNoPath);
  }
  if (!inputs.is_obstacle_status_fresh) {
    return makeHold(StopReason::kObstacleStale);
  }
  const double heading_error_rad = normalizeAngleRad(*target_yaw_rad_ - yaw_rad);
  if (is_aligned_ || std::fabs(heading_error_rad) <= parameters_.heading_tolerance_rad) {
    is_aligned_ = true;
    return makeHold(StopReason::kAtPathEnd);
  }
  // The follow layer's in-place rotation ignores the stop zone and relies on safety_gate. This
  // mode holds by itself as well, so that a blocked turn is reported as BLOCKED.
  if (inputs.is_stop_zone_occupied) {
    return makeHold(StopReason::kBlocked);
  }
  const double turn_speed_rps = std::min(parameters_.w_rotate_rps, parameters_.w_max_rps);
  const double turn_sign = heading_error_rad >= 0.0 ? 1.0 : -1.0;
  LayerOutput output;
  output.is_asserted = true;
  output.reason = StopReason::kOk;
  output.twist = Twist2D{0.0, turn_sign * turn_speed_rps};
  return output;
}

}  // namespace lightnav_controller
