#pragma once

#include "lightnav_controller/types.hpp"

namespace lightnav_controller {

struct PurePursuitParameters {
  double v_max_mps{0.6};
  double v_min_mps{0.1};  // floor of the curve limit; does not apply near the end (k_end)
  double v_slow_mps{0.25};
  double w_max_rps{0.4};
  double w_rotate_rps{0.3};
  double k_end_per_s{0.5};
  double rotate_in_place_heading_rad{1.2};
};

struct PurePursuitResult {
  LayerOutput output;
  bool is_aligning{false};  // pass back as was_aligning in the next call
};

// One pure pursuit step towards target (map frame). Shared by the follow layer and the local plan
// layer. The in-place rotation has a hysteresis: it starts above rotate_in_place_heading_rad and
// ends below 0.8 times that. The rotation does not look at the stop zone (Issue #1 decision of
// 2026-11-09); the forward motion does. Always asserts reason kOk unless the forward motion is
// blocked (stop zone occupied or target on the body), then kBlocked and not asserted.
PurePursuitResult computePurePursuit(const Pose2D& pose, const Point2D& target,
                                     double remaining_distance_m, bool was_aligning,
                                     bool is_stop_zone_occupied, bool is_slow_zone_occupied,
                                     const PurePursuitParameters& parameters);

}  // namespace lightnav_controller
