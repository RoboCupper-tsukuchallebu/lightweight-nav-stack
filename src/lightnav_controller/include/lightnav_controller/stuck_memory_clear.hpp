#pragma once

#include <optional>

namespace lightnav_controller {

// Decides when the controller asks obstacle_monitor to forget its remembered cells.
// At most one request per STUCK episode (an unbroken run of STUCK cycles), and at least
// min_interval_s between two requests. A request that cannot be sent (service not ready)
// is retried on a later cycle of the same episode.
class StuckMemoryClearPolicy {
 public:
  explicit StuckMemoryClearPolicy(double min_interval_s) : min_interval_s_(min_interval_s) {}

  // Called once per control cycle. Returns true when the request should be sent now;
  // the caller must send it when true is returned.
  bool shouldRequest(bool is_stuck, double now_s, bool can_send);

  bool hasRequestedInEpisode() const { return has_requested_in_episode_; }

 private:
  double min_interval_s_;
  bool has_requested_in_episode_{false};
  std::optional<double> last_request_s_;
};

}  // namespace lightnav_controller
