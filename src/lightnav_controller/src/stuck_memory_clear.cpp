#include "lightnav_controller/stuck_memory_clear.hpp"

namespace lightnav_controller {

bool StuckMemoryClearPolicy::shouldRequest(bool is_stuck, double now_s, bool can_send) {
  if (!is_stuck) {
    has_requested_in_episode_ = false;
    return false;
  }
  if (has_requested_in_episode_ || !can_send) {
    return false;
  }
  // A clock that went backwards also waits (now_s - last < min_interval_s_).
  const bool is_within_interval =
      last_request_s_.has_value() && !(now_s - *last_request_s_ >= min_interval_s_);
  if (is_within_interval) {
    return false;
  }
  has_requested_in_episode_ = true;
  last_request_s_ = now_s;
  return true;
}

}  // namespace lightnav_controller
