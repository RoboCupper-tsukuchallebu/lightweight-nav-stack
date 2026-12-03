#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

#include "lightnav_controller/avoid_layer.hpp"
#include "lightnav_controller/grid_path_search.hpp"
#include "lightnav_controller/local_goal.hpp"
#include "lightnav_controller/types.hpp"

namespace lightnav_controller {

struct LocalPlanParameters {
  LocalGoalParameters goal;         // the node fills local_goal_* and lookahead_m
  GridPathSearchParameters search;  // the node fills local_plan_clearance_*, min_clearance, max_expanded_cells
  double max_path_deviation_m{0.0};  // the node must set it; there is no default
  double local_lookahead_m{0.6};
  double command_check_m{0.5};
  double arc_step_m{0.1};
  double replan_period_s{1.0};
  // Speed of the local plan (K14 was withdrawn, user decision 2026-12-02): v_avoid_mps at the
  // hard clearance and closer, v_max_mps from full_speed_clearance_m on, linear in between. The
  // clearance is the smallest one on the held path within speed_check_m ahead.
  double v_avoid_mps{0.25};
  double v_max_mps{0.6};
  double full_speed_clearance_m{0.8};
  double speed_check_m{1.0};
  double v_slow_mps{0.25};
  double w_max_rps{0.4};
  double w_rotate_rps{0.3};
  double k_end_per_s{0.5};
  double goal_tolerance_m{0.3};
  double rotate_in_place_heading_rad{1.2};
};

enum class LocalPlanState : std::uint8_t {
  kIdle,
  kFollowing,
  kNoGoal,
  kStartBlocked,
  kGoalBlocked,
  kNoPath,
  kExpansionLimit,
  kCommandBlocked,
};

const char* toString(LocalPlanState state);

// Speed limit from the clearance d to the nearest occupied cell: low_speed at d <=
// min_clearance_m, high_speed at d >= full_speed_clearance_m, linear in between (monotone). A
// full_speed_clearance_m not above min_clearance_m makes it a step at min_clearance_m. low_speed
// is capped by high_speed.
double speedLimitFromClearance(double clearance_m, double min_clearance_m,
                               double full_speed_clearance_m, double low_speed_mps,
                               double high_speed_mps);

struct LocalPlanContext {
  Pose2D pose;                              // current pose (map frame)
  Pose2D pose_at_grid;                      // pose when the grid was received
  const std::vector<Point2D>& path_points;  // global path
  std::uint32_t session_id{0};
  std::uint32_t path_id{0};
  std::size_t closest_index{0};
  double remaining_distance_m{0.0};
  const LocalGrid* grid{nullptr};  // nullptr when not fresh or pose_at_grid is unknown
  double now_s{0.0};
  bool is_obstacle_status_fresh{false};
  bool is_stop_zone_occupied{false};
  bool is_slow_zone_occupied{false};
};

struct LocalPlanDiagnostics {
  LocalPlanState state{LocalPlanState::kIdle};
  std::vector<Point2D> path_points_in_map;  // rest of the held local path
  std::optional<Point2D> goal_in_map;
  double speed_limit_mps{0.0};  // limit from the clearance in the last command cycle
  double last_search_ms{0.0};
  std::size_t last_expanded_cell_count{0};
  std::uint64_t search_count{0};
  std::uint64_t search_success_count{0};
};

// Local path layer (issue #113, 3.4): plans with A* on the local grid from the pose at the grid
// to a local goal on the global path, thins the result, and follows it with pure pursuit.
// The grid is taken to be in the body frame of context.pose_at_grid; every conversion between
// the grid and the map uses that pose, not the current one.
//
// The node checks that the pose, the global path and the grid are fresh; when one is missing it
// calls reset() and does not call compute(). The remaining premises (ObstacleStatus fresh, before
// the path end, stop zone free) are checked in compute().
class LocalPlanLayer {
 public:
  explicit LocalPlanLayer(const LocalPlanParameters& parameters);
  void updateParameters(const LocalPlanParameters& parameters);

  // nullopt: no command from this layer in this cycle.
  std::optional<Twist2D> compute(const LocalPlanContext& context);
  // Drops the held path and the in-place rotation state. The counters are kept.
  void reset();

  const LocalPlanDiagnostics& diagnostics() const { return diagnostics_; }

 private:
  void discardHeldPath();
  bool isHeldPathBlocked(const LocalPlanContext& context) const;
  bool isHeldPathConsumed() const;
  double clearanceAheadM(const LocalPlanContext& context);
  LocalPlanState commandBlockedState() const;
  void trimHeldPathToProjection(const Point2D& position);
  void tryReplan(const LocalPlanContext& context);
  std::vector<Point2D> thinPath(const LocalGrid& grid, const std::vector<Point2D>& path_points_in_body) const;
  bool isLineClear(const LocalGrid& grid, const Point2D& from, const Point2D& to) const;
  bool isCommandFeasible(const LocalPlanContext& context, const Twist2D& command) const;

  LocalPlanParameters parameters_;
  LocalPlanDiagnostics diagnostics_;
  GridPathSearch search_;
  std::vector<std::uint8_t> forbidden_cells_;
  std::vector<float> speed_distance_cells_;
  std::vector<Point2D> held_path_in_map_;
  std::uint32_t held_session_id_{0};
  std::uint32_t held_path_id_{0};
  double next_attempt_s_{-std::numeric_limits<double>::infinity()};
  bool is_aligning_{false};
  LocalPlanState last_search_state_{LocalPlanState::kIdle};
};

}  // namespace lightnav_controller
