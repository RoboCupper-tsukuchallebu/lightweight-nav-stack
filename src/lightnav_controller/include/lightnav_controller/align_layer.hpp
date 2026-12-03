#pragma once

#include <optional>

#include "lightnav_controller/types.hpp"

namespace lightnav_controller {

struct AlignParameters {
  double w_max_rps{0.4};
  double w_rotate_rps{0.3};
  // The vehicle counts as aligned when the heading error is within this.
  double heading_tolerance_rad{0.1};
};

struct AlignInputs {
  bool is_obstacle_status_fresh{false};  // received, not timed out, not is_input_stale
  bool is_stop_zone_occupied{false};
};

// Turns the vehicle in place to a target heading and stops (Issue #108, "align_heading").
// It never commands translation. The angular speed is min(w_rotate, w_max) in the direction of
// the shorter turn. Once aligned it reports AT_PATH_END until start() or clear() is called, so
// that a jitter of the pose estimate does not start another turn for the same path.
class HeadingAlignLayer {
 public:
  explicit HeadingAlignLayer(const AlignParameters& parameters) : parameters_(parameters) {}
  void updateParameters(const AlignParameters& parameters) { parameters_ = parameters; }

  // Starts a turn to target_yaw_rad (map frame). A missing target (an invalid quaternion in the
  // path) keeps the layer active but never turns: it reports NO_PATH.
  void start(std::optional<double> target_yaw_rad);
  void clear();
  bool isActive() const { return is_active_; }

  LayerOutput compute(double yaw_rad, const AlignInputs& inputs);

 private:
  AlignParameters parameters_;
  bool is_active_{false};
  bool is_aligned_{false};
  std::optional<double> target_yaw_rad_;
};

}  // namespace lightnav_controller
