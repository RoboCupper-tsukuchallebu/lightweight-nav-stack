#include "lightnav_controller/local_plan_layer.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

#include "lightnav_controller/grid_line.hpp"
#include "lightnav_controller/occupancy_threshold.hpp"
#include "lightnav_controller/path_geometry.hpp"
#include "lightnav_controller/pure_pursuit.hpp"

namespace lightnav_controller {

namespace {

constexpr double kMinimumCommandLinearMps = 1e-6;
constexpr double kConsumedPathLengthM = 0.05;

LocalPlanState stateFromSearchStatus(GridPathSearchStatus status) {
  switch (status) {
    case GridPathSearchStatus::kFound:
      return LocalPlanState::kFollowing;
    case GridPathSearchStatus::kStartBlocked:
      return LocalPlanState::kStartBlocked;
    case GridPathSearchStatus::kGoalBlocked:
    case GridPathSearchStatus::kGoalOutsideGrid:
      return LocalPlanState::kGoalBlocked;
    case GridPathSearchStatus::kExpansionLimit:
      return LocalPlanState::kExpansionLimit;
    case GridPathSearchStatus::kNoPath:
      break;
  }
  return LocalPlanState::kNoPath;
}

PurePursuitParameters makePursuitParameters(const LocalPlanParameters& parameters) {
  PurePursuitParameters pursuit;
  pursuit.v_max_mps = parameters.v_max_mps;  // the caller lowers it by the clearance
  pursuit.v_min_mps = 0.0;
  pursuit.v_slow_mps = parameters.v_slow_mps;
  pursuit.w_max_rps = parameters.w_max_rps;
  pursuit.w_rotate_rps = parameters.w_rotate_rps;
  pursuit.k_end_per_s = parameters.k_end_per_s;
  pursuit.rotate_in_place_heading_rad = parameters.rotate_in_place_heading_rad;
  return pursuit;
}

}  // namespace

double speedLimitFromClearance(double clearance_m, double min_clearance_m,
                               double full_speed_clearance_m, double low_speed_mps,
                               double high_speed_mps) {
  const double low_mps = std::min(low_speed_mps, high_speed_mps);
  if (!(clearance_m > min_clearance_m)) {
    return low_mps;
  }
  if (!(full_speed_clearance_m > min_clearance_m) || clearance_m >= full_speed_clearance_m) {
    return high_speed_mps;
  }
  const double ratio = (clearance_m - min_clearance_m) / (full_speed_clearance_m - min_clearance_m);
  return low_mps + ratio * (high_speed_mps - low_mps);
}

const char* toString(LocalPlanState state) {
  switch (state) {
    case LocalPlanState::kIdle:
      return "IDLE";
    case LocalPlanState::kFollowing:
      return "FOLLOWING";
    case LocalPlanState::kNoGoal:
      return "NO_GOAL";
    case LocalPlanState::kStartBlocked:
      return "START_BLOCKED";
    case LocalPlanState::kGoalBlocked:
      return "GOAL_BLOCKED";
    case LocalPlanState::kNoPath:
      return "NO_PATH";
    case LocalPlanState::kExpansionLimit:
      return "EXPANSION_LIMIT";
    case LocalPlanState::kCommandBlocked:
      return "COMMAND_BLOCKED";
  }
  return "UNKNOWN";
}

LocalPlanLayer::LocalPlanLayer(const LocalPlanParameters& parameters) : parameters_(parameters) {}

void LocalPlanLayer::updateParameters(const LocalPlanParameters& parameters) {
  // The held path was planned with the old hard clearance, and the safety parameter only grows, so a
  // changed clearance drops it: the next cycle plans again with the new value.
  const bool is_clearance_changed = parameters.search.min_clearance_m != parameters_.search.min_clearance_m;
  parameters_ = parameters;
  if (is_clearance_changed) {
    discardHeldPath();
  }
}

void LocalPlanLayer::discardHeldPath() {
  const bool had_path = !held_path_in_map_.empty();
  held_path_in_map_.clear();
  diagnostics_.path_points_in_map.clear();
  diagnostics_.goal_in_map.reset();
  is_aligning_ = false;
  if (had_path) {
    // The next attempt after a lost path does not wait.
    next_attempt_s_ = -std::numeric_limits<double>::infinity();
  }
}

void LocalPlanLayer::reset() {
  discardHeldPath();
  held_session_id_ = 0;
  held_path_id_ = 0;
  next_attempt_s_ = -std::numeric_limits<double>::infinity();
  diagnostics_.state = LocalPlanState::kIdle;
  last_search_state_ = LocalPlanState::kIdle;
}

// Every cell that a segment of the held path touches must be free (supercover traversal): a thinned
// path has long segments, and a grazed cell corner must not be missed.
bool LocalPlanLayer::isHeldPathBlocked(const LocalPlanContext& context) const {
  const LocalGrid& grid = *context.grid;
  const auto isOccupiedCell = [&grid](std::size_t column, std::size_t row) {
    return grid.cells[row * grid.width_cells + column] >= kOccupiedCellThreshold;
  };
  for (std::size_t index = 0; index < held_path_in_map_.size(); ++index) {
    const Point2D end = toBody(context.pose_at_grid, held_path_in_map_[index]);
    const Point2D start =
        index == 0 ? end : toBody(context.pose_at_grid, held_path_in_map_[index - 1]);
    if (isAnyCellOnSegmentBlocked(grid, start, end, /*outside_blocks=*/false, isOccupiedCell)) {
      return true;
    }
  }
  return false;
}

// When the last search failed and the held path cannot be followed either, the state shows why
// the search failed (NO_PATH, ...); otherwise COMMAND_BLOCKED.
LocalPlanState LocalPlanLayer::commandBlockedState() const {
  const bool did_last_search_fail = last_search_state_ != LocalPlanState::kFollowing &&
                                    last_search_state_ != LocalPlanState::kIdle;
  return did_last_search_fail ? last_search_state_ : LocalPlanState::kCommandBlocked;
}

// The smallest distance to an occupied cell (chamfer distance of the current grid) on the held path
// from the robot up to speed_check_m ahead. Infinite when nothing is occupied there.
double LocalPlanLayer::clearanceAheadM(const LocalPlanContext& context) {
  const LocalGrid& grid = *context.grid;
  computeDistanceToOccupiedCells(grid, speed_distance_cells_);
  const double step_m = grid.resolution_m * 0.5;
  double smallest_m = std::numeric_limits<double>::infinity();
  double travelled_m = 0.0;
  for (std::size_t index = 1; index < held_path_in_map_.size() && travelled_m <= parameters_.speed_check_m;
       ++index) {
    const Point2D& start = held_path_in_map_[index - 1];
    const Point2D& end = held_path_in_map_[index];
    const double length_m = distanceBetween(start, end);
    const int sample_count = std::max(1, static_cast<int>(std::ceil(length_m / step_m)));
    for (int sample = index == 1 ? 0 : 1; sample <= sample_count; ++sample) {
      const double sample_distance_m =
          travelled_m + length_m * static_cast<double>(sample) / static_cast<double>(sample_count);
      if (sample_distance_m > parameters_.speed_check_m) {
        break;
      }
      const double ratio = static_cast<double>(sample) / static_cast<double>(sample_count);
      const Point2D point_in_grid = toBody(
          context.pose_at_grid, Point2D{start.x_m + ratio * (end.x_m - start.x_m),
                                        start.y_m + ratio * (end.y_m - start.y_m)});
      const double column = std::floor((point_in_grid.x_m - grid.origin_x_m) / grid.resolution_m);
      const double row = std::floor((point_in_grid.y_m - grid.origin_y_m) / grid.resolution_m);
      if (!(column >= 0.0 && row >= 0.0 && column < static_cast<double>(grid.width_cells) &&
            row < static_cast<double>(grid.height_cells))) {
        continue;  // nothing is known outside the grid
      }
      const std::size_t cell_index =
          static_cast<std::size_t>(row) * grid.width_cells + static_cast<std::size_t>(column);
      smallest_m = std::min(smallest_m, static_cast<double>(speed_distance_cells_[cell_index]) * grid.resolution_m);
    }
    travelled_m += length_m;
  }
  return smallest_m;
}

// The rest of the held path is too short to steer by (the robot reached its end).
bool LocalPlanLayer::isHeldPathConsumed() const {
  double length_m = 0.0;
  for (std::size_t index = 1; index < held_path_in_map_.size(); ++index) {
    length_m += distanceBetween(held_path_in_map_[index - 1], held_path_in_map_[index]);
  }
  return length_m < kConsumedPathLengthM;
}

// The held path becomes the projection of the position onto it followed by the vertices ahead.
void LocalPlanLayer::trimHeldPathToProjection(const Point2D& position) {
  if (held_path_in_map_.size() < 2) {
    return;
  }
  std::size_t nearest_segment = 0;
  double nearest_distance_m = std::numeric_limits<double>::infinity();
  for (std::size_t index = 1; index < held_path_in_map_.size(); ++index) {
    const double distance_m =
        distanceToSegment(position, held_path_in_map_[index - 1], held_path_in_map_[index]);
    if (distance_m < nearest_distance_m) {
      nearest_distance_m = distance_m;
      nearest_segment = index;
    }
  }
  const Point2D& start = held_path_in_map_[nearest_segment - 1];
  const Point2D& end = held_path_in_map_[nearest_segment];
  const double segment_x_m = end.x_m - start.x_m;
  const double segment_y_m = end.y_m - start.y_m;
  const double squared_length_m2 = segment_x_m * segment_x_m + segment_y_m * segment_y_m;
  const double ratio =
      squared_length_m2 <= 0.0
          ? 0.0
          : std::clamp(((position.x_m - start.x_m) * segment_x_m + (position.y_m - start.y_m) * segment_y_m) /
                           squared_length_m2,
                       0.0, 1.0);
  const Point2D projection{start.x_m + ratio * segment_x_m, start.y_m + ratio * segment_y_m};
  held_path_in_map_.erase(held_path_in_map_.begin(),
                          held_path_in_map_.begin() + static_cast<std::ptrdiff_t>(nearest_segment));
  held_path_in_map_.insert(held_path_in_map_.begin(), projection);
}

// Passable means passable in the last search: not occupied, not forbidden, not inside the hard
// clearance. Cells outside the grid are not passable.
bool LocalPlanLayer::isLineClear(const LocalGrid& grid, const Point2D& from, const Point2D& to) const {
  return !isAnyCellOnSegmentBlocked(
      grid, from, to, /*outside_blocks=*/true, [&](std::size_t column, std::size_t row) {
        const Point2D center{grid.origin_x_m + (static_cast<double>(column) + 0.5) * grid.resolution_m,
                             grid.origin_y_m + (static_cast<double>(row) + 0.5) * grid.resolution_m};
        return !search_.wasPassableInLastSearch(grid, center);
      });
}

// K17: the 8-direction polyline of A* is cut short where the straight line is passable. The
// first point of the input is the start (the body origin); the result starts after it.
std::vector<Point2D> LocalPlanLayer::thinPath(const LocalGrid& grid,
                                              const std::vector<Point2D>& path_points_in_body) const {
  std::vector<Point2D> points;
  points.reserve(path_points_in_body.size() + 1);
  points.push_back(Point2D{0.0, 0.0});
  points.insert(points.end(), path_points_in_body.begin(), path_points_in_body.end());
  std::vector<Point2D> thinned;
  std::size_t anchor = 0;
  while (anchor + 1 < points.size()) {
    std::size_t farthest = anchor + 1;
    for (std::size_t candidate = points.size() - 1; candidate > anchor + 1; --candidate) {
      if (isLineClear(grid, points[anchor], points[candidate])) {
        farthest = candidate;
        break;
      }
    }
    thinned.push_back(points[farthest]);
    anchor = farthest;
  }
  return thinned;
}

void LocalPlanLayer::tryReplan(const LocalPlanContext& context) {
  next_attempt_s_ = context.now_s + parameters_.replan_period_s;
  const LocalGrid& grid = *context.grid;
  // last_search_ms covers the whole attempt: the local goal, the corridor, A* and the thinning.
  const auto attempt_started = std::chrono::steady_clock::now();
  const auto recordElapsed = [&]() {
    diagnostics_.last_search_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - attempt_started)
            .count();
  };

  const std::optional<LocalGoal> goal =
      selectLocalGoal(context.path_points, context.closest_index, context.pose_at_grid, grid,
                      parameters_.goal);
  if (!goal.has_value()) {
    recordElapsed();
    last_search_state_ = LocalPlanState::kNoGoal;
    diagnostics_.state = last_search_state_;
    return;
  }

  // Corridor: cells farther than max_path_deviation_m from the window of the global path are
  // forbidden. The window is the same one the command check uses.
  const std::size_t first_index = std::min(context.closest_index, context.path_points.size() - 1);
  const std::size_t last_index = windowEnd(
      context.path_points, first_index,
      parameters_.goal.goal_distance_m + parameters_.goal.search_ahead_m +
          2.0 * parameters_.max_path_deviation_m);
  forbidden_cells_.assign(grid.cells.size(), 0);
  for (std::size_t row = 0; row < grid.height_cells; ++row) {
    for (std::size_t column = 0; column < grid.width_cells; ++column) {
      const Point2D center_in_body{
          grid.origin_x_m + (static_cast<double>(column) + 0.5) * grid.resolution_m,
          grid.origin_y_m + (static_cast<double>(row) + 0.5) * grid.resolution_m};
      const Point2D center_in_map = toWorld(context.pose_at_grid, center_in_body);
      if (distanceToPath(center_in_map, context.path_points, first_index, last_index) >
          parameters_.max_path_deviation_m) {
        forbidden_cells_[row * grid.width_cells + column] = 1;
      }
    }
  }

  const GridPathSearchResult result = search_.search(
      grid, toBody(context.pose_at_grid, goal->point_in_map), forbidden_cells_, parameters_.search);
  diagnostics_.last_expanded_cell_count = result.expanded_cell_count;
  ++diagnostics_.search_count;
  if (result.status != GridPathSearchStatus::kFound) {
    recordElapsed();
    // K8: a failed search keeps the held path if it is still valid, otherwise there is none.
    last_search_state_ = stateFromSearchStatus(result.status);
    diagnostics_.state = last_search_state_;
    return;
  }
  ++diagnostics_.search_success_count;
  const std::vector<Point2D> thinned = thinPath(grid, result.path_points_in_body);
  recordElapsed();
  held_path_in_map_.clear();
  // The held path starts where the grid was taken, so that every segment has a start.
  held_path_in_map_.push_back(Point2D{context.pose_at_grid.x_m, context.pose_at_grid.y_m});
  for (const Point2D& point_in_body : thinned) {
    held_path_in_map_.push_back(toWorld(context.pose_at_grid, point_in_body));
  }
  held_session_id_ = context.session_id;
  held_path_id_ = context.path_id;
  diagnostics_.goal_in_map = goal->point_in_map;
  last_search_state_ = LocalPlanState::kFollowing;
  diagnostics_.state = LocalPlanState::kFollowing;
}

// The same checks as for an arc, but a straight segment between consecutive arc samples is checked
// cell by cell (supercover), so no cell between two samples is skipped. Points are taken from the
// current pose and converted to the grid frame. Cells outside the grid count as free, like an arc.
bool LocalPlanLayer::isCommandFeasible(const LocalPlanContext& context, const Twist2D& command) const {
  const LocalGrid& grid = *context.grid;
  const double curvature_per_m = command.angular_rps / command.linear_mps;
  const std::size_t first_index = std::min(context.closest_index, context.path_points.size() - 1);
  const std::size_t last_index = windowEnd(
      context.path_points, first_index,
      parameters_.goal.goal_distance_m + parameters_.goal.search_ahead_m +
          2.0 * parameters_.max_path_deviation_m);
  const auto isOccupiedCell = [&grid](std::size_t column, std::size_t row) {
    return grid.cells[row * grid.width_cells + column] >= kOccupiedCellThreshold;
  };
  Point2D previous_in_grid = toBody(context.pose_at_grid, Point2D{context.pose.x_m, context.pose.y_m});
  for (double travelled_m = parameters_.arc_step_m;
       travelled_m <= parameters_.command_check_m + 1e-9; travelled_m += parameters_.arc_step_m) {
    const Point2D point_in_map = toWorld(context.pose, arcPointInBody(curvature_per_m, travelled_m));
    const Point2D point_in_grid = toBody(context.pose_at_grid, point_in_map);
    if (isAnyCellOnSegmentBlocked(grid, previous_in_grid, point_in_grid, /*outside_blocks=*/false,
                                  isOccupiedCell)) {
      return false;
    }
    if (distanceToPath(point_in_map, context.path_points, first_index, last_index) >
        parameters_.max_path_deviation_m) {
      return false;
    }
    previous_in_grid = point_in_grid;
  }
  return true;
}

std::optional<Twist2D> LocalPlanLayer::compute(const LocalPlanContext& context) {
  const bool is_premise_missing = !context.is_obstacle_status_fresh || context.grid == nullptr ||
                                  context.path_points.empty() ||
                                  context.remaining_distance_m < parameters_.goal_tolerance_m;
  if (is_premise_missing) {
    discardHeldPath();
    diagnostics_.state = LocalPlanState::kIdle;
    return std::nullopt;
  }
  if (!held_path_in_map_.empty() &&
      (held_session_id_ != context.session_id || held_path_id_ != context.path_id)) {
    discardHeldPath();
  }
  if (context.is_stop_zone_occupied) {
    return std::nullopt;  // the held path is kept, no command is given
  }

  const Point2D position{context.pose.x_m, context.pose.y_m};
  if (!held_path_in_map_.empty()) {
    trimHeldPathToProjection(position);
    if (isHeldPathBlocked(context) || isHeldPathConsumed()) {
      discardHeldPath();  // blocked, or the robot is at its end: plan again at once
    }
  }
  const bool is_replan_due = context.now_s >= next_attempt_s_;
  if (is_replan_due) {
    tryReplan(context);
    if (!held_path_in_map_.empty()) {
      trimHeldPathToProjection(position);
    }
  }
  if (held_path_in_map_.empty()) {
    if (diagnostics_.state == LocalPlanState::kFollowing) {
      diagnostics_.state = LocalPlanState::kNoPath;  // waiting for the next attempt
    }
    diagnostics_.path_points_in_map.clear();
    return std::nullopt;
  }
  diagnostics_.path_points_in_map = held_path_in_map_;

  // Pure pursuit target: the point local_lookahead_m of arc length ahead on the held path (the
  // path starts at the projection of the position, see trimHeldPathToProjection).
  Point2D target = held_path_in_map_.back();
  double remaining_lookahead_m = parameters_.local_lookahead_m;
  for (std::size_t index = 1; index < held_path_in_map_.size(); ++index) {
    const Point2D& start = held_path_in_map_[index - 1];
    const Point2D& end = held_path_in_map_[index];
    const double length_m = distanceBetween(start, end);
    if (length_m >= remaining_lookahead_m && length_m > 0.0) {
      const double ratio = remaining_lookahead_m / length_m;
      target = Point2D{start.x_m + ratio * (end.x_m - start.x_m), start.y_m + ratio * (end.y_m - start.y_m)};
      break;
    }
    remaining_lookahead_m -= length_m;
  }
  PurePursuitParameters pursuit_parameters = makePursuitParameters(parameters_);
  pursuit_parameters.v_max_mps = speedLimitFromClearance(
      clearanceAheadM(context), parameters_.search.min_clearance_m, parameters_.full_speed_clearance_m,
      parameters_.v_avoid_mps, parameters_.v_max_mps);
  diagnostics_.speed_limit_mps = pursuit_parameters.v_max_mps;
  const PurePursuitResult pursuit = computePurePursuit(
      context.pose, target, context.remaining_distance_m, is_aligning_,
      /*is_stop_zone_occupied=*/false, context.is_slow_zone_occupied, pursuit_parameters);
  is_aligning_ = pursuit.is_aligning;
  if (!pursuit.output.is_asserted) {
    diagnostics_.state = commandBlockedState();
    return std::nullopt;
  }
  const Twist2D command = pursuit.output.twist;
  if (command.linear_mps > kMinimumCommandLinearMps && !isCommandFeasible(context, command)) {
    diagnostics_.state = commandBlockedState();
    return std::nullopt;
  }
  diagnostics_.state = LocalPlanState::kFollowing;
  return command;
}

}  // namespace lightnav_controller
