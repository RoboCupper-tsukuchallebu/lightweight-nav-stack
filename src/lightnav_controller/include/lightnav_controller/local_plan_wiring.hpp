#pragma once

#include <cstdint>
#include <cstdio>
#include <optional>
#include <string>

#include "lightnav_controller/arbitrate.hpp"
#include "lightnav_controller/avoid_layer.hpp"
#include "lightnav_controller/follow_layer.hpp"
#include "lightnav_controller/local_plan_layer.hpp"

namespace lightnav_controller {

// The parts of the controller_node wiring of the local plan that need no ROS, so that the node and
// the closed loop tests run the same code (issue #113, E-3, E-7, E-8).

// The local plan layer is not called, and is reset, when the pose is stale.
inline void resetLocalPlanOnStalePose(LocalPlanLayer* layer) {
  if (layer != nullptr) {
    layer->reset();
  }
}

// nullopt when the layer is disabled (nullptr), a premise of the node is missing, or the layer
// gives no command. The premises the node checks: a global path is held, the grid is fresh
// (fresh_grid != nullptr) and the pose at the time of the grid is known. When one is missing the
// held local path is dropped.
inline std::optional<Twist2D> computeLocalPlanCommand(
    LocalPlanLayer* layer, const FollowLayer& follow_layer, const FollowResult& follow_result,
    const FollowInputs& follow_inputs, const Pose2D& pose, const LocalGrid* fresh_grid,
    const std::optional<Pose2D>& pose_at_grid, double now_s) {
  if (layer == nullptr) {
    return std::nullopt;
  }
  const bool has_path = follow_layer.pathId() != 0 && !follow_layer.pathPoints().empty();
  if (!has_path || fresh_grid == nullptr || !pose_at_grid.has_value()) {
    layer->reset();
    return std::nullopt;
  }
  return layer->compute(LocalPlanContext{
      pose, *pose_at_grid, follow_layer.pathPoints(), follow_layer.sessionId(), follow_layer.pathId(),
      follow_result.closest_index, follow_result.remaining_distance_m, fresh_grid, now_s,
      follow_inputs.is_obstacle_status_fresh, follow_inputs.is_stop_zone_occupied,
      follow_inputs.is_slow_zone_occupied});
}

// The command of the local plan is the avoid layer's output while avoiding, otherwise the follow
// layer's (issue #113, 3.4). arbitrate is unchanged.
inline void applyLocalPlanCommand(const std::optional<Twist2D>& command, bool is_avoiding,
                                  ArbitrationInput& arbitration_input) {
  if (!command.has_value()) {
    return;
  }
  LayerOutput output;
  output.is_asserted = true;
  output.twist = *command;
  output.reason = StopReason::kOk;
  (is_avoiding ? arbitration_input.avoid : arbitration_input.follow) = output;
}

// Counts which layer moved the robot and makes the INFO line for a change of the A* state (E-7).
// Counting the lines of a rosbag tells how often the arcs were needed.
class LocalPlanLogTracker {
 public:
  struct Counters {
    std::uint64_t local_plan_cycles{0};
    std::uint64_t arc_cycles{0};
    std::uint64_t follow_cycles{0};
  };

  // Call once per cycle after the layers ran. Returns a line when the state changed.
  std::optional<std::string> update(const LocalPlanDiagnostics& diagnostics, bool did_use_local_plan,
                                    const ArbitrationInput& arbitration_input) {
    if (did_use_local_plan) {
      ++counters_.local_plan_cycles;
    } else if (arbitration_input.avoid.is_asserted && arbitration_input.avoid.reason == StopReason::kOk) {
      ++counters_.arc_cycles;
    } else if (arbitration_input.follow.is_asserted) {
      ++counters_.follow_cycles;
    }
    if (diagnostics.state == logged_state_) {
      return std::nullopt;
    }
    char buffer[200];
    std::snprintf(buffer, sizeof(buffer),
                  "local plan %s -> %s (searches=%llu succeeded=%llu local_plan_cycles=%llu "
                  "arc_cycles=%llu follow_cycles=%llu)",
                  toString(logged_state_), toString(diagnostics.state),
                  static_cast<unsigned long long>(diagnostics.search_count),
                  static_cast<unsigned long long>(diagnostics.search_success_count),
                  static_cast<unsigned long long>(counters_.local_plan_cycles),
                  static_cast<unsigned long long>(counters_.arc_cycles),
                  static_cast<unsigned long long>(counters_.follow_cycles));
    logged_state_ = diagnostics.state;
    return std::string(buffer);
  }

  const Counters& counters() const { return counters_; }

 private:
  Counters counters_;
  LocalPlanState logged_state_{LocalPlanState::kIdle};
};

}  // namespace lightnav_controller
