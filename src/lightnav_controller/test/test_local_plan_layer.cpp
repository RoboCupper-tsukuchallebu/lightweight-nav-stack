#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <optional>
#include <vector>

#include "lightnav_controller/arbitrate.hpp"
#include "lightnav_controller/avoid_layer.hpp"
#include "lightnav_controller/follow_layer.hpp"
#include "lightnav_controller/grid_line.hpp"
#include "lightnav_controller/local_plan_layer.hpp"
#include "lightnav_controller/local_plan_wiring.hpp"
#include "lightnav_controller/path_geometry.hpp"

namespace lightnav_controller {
namespace {

constexpr double kTimeStepS = 0.05;        // control cycle, 20 Hz
constexpr int kGridUpdateEveryCycles = 2;  // local grid, 10 Hz
constexpr double kInflationM = 0.2;
constexpr double kStopZoneForwardM = 0.3;
constexpr double kDefaultStopZoneHalfWidthM = 0.25;
constexpr double kMaxPathDeviationM = 2.5;
constexpr double kVelocityAvoidMps = 0.25;
constexpr double kVelocityMaxMps = 0.6;  // K14 was withdrawn: the local plan may reach v_max
constexpr int kGateOccupiedMinFrames = 2;
constexpr double kGateClearHoldS = 1.0;

struct Rectangle {
  double min_x_m;
  double max_x_m;
  double min_y_m;
  double max_y_m;

  double distanceTo(double x_m, double y_m) const {
    const double delta_x_m = std::max({min_x_m - x_m, 0.0, x_m - max_x_m});
    const double delta_y_m = std::max({min_y_m - y_m, 0.0, y_m - max_y_m});
    return std::hypot(delta_x_m, delta_y_m);
  }
};

LocalGrid makeEmptyGrid() {
  LocalGrid grid;
  grid.width_cells = 80;
  grid.height_cells = 80;
  grid.resolution_m = 0.1;
  grid.origin_x_m = -2.0;
  grid.origin_y_m = -4.0;
  grid.cells.assign(grid.width_cells * grid.height_cells, 0);
  return grid;
}

void fillRectangle(LocalGrid& grid, const Rectangle& rectangle) {
  for (std::size_t row = 0; row < grid.height_cells; ++row) {
    for (std::size_t column = 0; column < grid.width_cells; ++column) {
      const double x_m = grid.origin_x_m + (static_cast<double>(column) + 0.5) * grid.resolution_m;
      const double y_m = grid.origin_y_m + (static_cast<double>(row) + 0.5) * grid.resolution_m;
      if (rectangle.distanceTo(x_m, y_m) <= 0.0) {
        grid.cells[row * grid.width_cells + column] = 100;
      }
    }
  }
}

std::vector<Point2D> makeStraightPath(double length_m) {
  std::vector<Point2D> points;
  for (double x_m = 0.0; x_m <= length_m + 1e-9; x_m += 0.2) {
    points.push_back(Point2D{x_m, 0.0});
  }
  return points;
}

// (0,0) -> (10,0) -> (10,5), every 0.2 m.
std::vector<Point2D> makeCornerPath() {
  std::vector<Point2D> points = makeStraightPath(10.0);
  for (double y_m = 0.2; y_m <= 5.0 + 1e-9; y_m += 0.2) {
    points.push_back(Point2D{10.0, y_m});
  }
  return points;
}

LocalPlanParameters makeLocalPlanParameters(double min_clearance_m = 0.25) {
  LocalPlanParameters parameters;
  parameters.max_path_deviation_m = kMaxPathDeviationM;
  parameters.search.min_clearance_m = min_clearance_m;
  parameters.search.clearance_m = 0.5;
  return parameters;
}

AvoidParameters makeAvoidParameters() {
  AvoidParameters parameters;
  parameters.max_path_deviation_m = kMaxPathDeviationM;
  parameters.arc_length_m = 0.8;
  return parameters;
}

// The gate of safety_gate: at least 2 raw cells in the stop zone for 2 cycles in a row make it
// occupied, and it is released 1.0 s after the zone became empty (clear_hold_s).
class GateModel {
 public:
  bool update(bool has_enough_raw_cells, double now_s) {
    consecutive_frames_ = has_enough_raw_cells ? consecutive_frames_ + 1 : 0;
    if (consecutive_frames_ >= kGateOccupiedMinFrames) {
      is_occupied_ = true;
      clear_since_s_.reset();
    } else if (is_occupied_ && !has_enough_raw_cells) {
      if (!clear_since_s_.has_value()) {
        clear_since_s_ = now_s;
      }
      if (now_s - *clear_since_s_ >= kGateClearHoldS) {
        is_occupied_ = false;
      }
    } else if (is_occupied_) {
      clear_since_s_.reset();
    }
    return is_occupied_;
  }

 private:
  int consecutive_frames_{0};
  bool is_occupied_{false};
  std::optional<double> clear_since_s_;
};

// Raw obstacles in the map frame are seen as an inflated grid in the body frame of the pose.
struct World {
  std::vector<Rectangle> rectangles;
  double stop_zone_half_width_m{kDefaultStopZoneHalfWidthM};

  bool isRawOccupied(double x_m, double y_m) const {
    return std::any_of(rectangles.begin(), rectangles.end(),
                       [&](const Rectangle& rectangle) { return rectangle.distanceTo(x_m, y_m) <= 0.0; });
  }
  bool isInflatedOccupied(double x_m, double y_m) const {
    return std::any_of(rectangles.begin(), rectangles.end(), [&](const Rectangle& rectangle) {
      return rectangle.distanceTo(x_m, y_m) <= kInflationM;
    });
  }

  LocalGrid makeGrid(const Pose2D& pose) const {
    LocalGrid grid = makeEmptyGrid();
    for (std::size_t row = 0; row < grid.height_cells; ++row) {
      for (std::size_t column = 0; column < grid.width_cells; ++column) {
        const Point2D center_in_body{grid.origin_x_m + (static_cast<double>(column) + 0.5) * grid.resolution_m,
                                     grid.origin_y_m + (static_cast<double>(row) + 0.5) * grid.resolution_m};
        const Point2D center_in_map = toWorld(pose, center_in_body);
        if (isInflatedOccupied(center_in_map.x_m, center_in_map.y_m)) {
          grid.cells[row * grid.width_cells + column] = 100;
        }
      }
    }
    return grid;
  }

  bool hasEnoughRawCellsInStopZone(const Pose2D& pose) const {
    int raw_cell_count = 0;
    for (double body_x_m = 0.05; body_x_m <= kStopZoneForwardM; body_x_m += 0.1) {
      for (double body_y_m = -stop_zone_half_width_m + 0.05; body_y_m < stop_zone_half_width_m;
           body_y_m += 0.1) {
        const Point2D point_in_map = toWorld(pose, Point2D{body_x_m, body_y_m});
        if (isRawOccupied(point_in_map.x_m, point_in_map.y_m)) {
          ++raw_cell_count;
        }
      }
    }
    return raw_cell_count >= 2;
  }
};

struct Scenario {
  World world;
  std::vector<Point2D> path;
  Pose2D start_pose;
  bool is_local_plan_enabled{true};
  double min_clearance_m{0.25};
  double duration_s{120.0};
};

struct ClosedLoopResult {
  bool did_reach_end{false};
  bool did_enter_stop_zone{false};
  bool did_report_stuck{false};
  bool did_violate_invariant{false};
  bool did_use_avoid_layer_for_local_plan{false};
  double max_local_plan_speed_mps{0.0};
  bool did_see_search_failure{false};
  bool did_see_no_path{false};
  int local_plan_cycle_count{0};
  std::uint64_t search_success_count{0};
  double max_deviation_m{0.0};
  double max_lateral_offset_before_corner_m{0.0};
  double max_cycle_ms{0.0};
  Pose2D final_pose;
};

// The closed loop runs the wiring functions of controller_node (local_plan_wiring.hpp) and the real
// follow, local plan and avoid layers and arbitrate, with a unicycle at 20 Hz.
ClosedLoopResult runClosedLoop(const Scenario& scenario) {
  const World& world = scenario.world;
  FollowParameters follow_parameters;
  follow_parameters.v_max_mps = kVelocityMaxMps;
  FollowLayer follow_layer{follow_parameters};
  follow_layer.tryAcceptPath(1, 1, scenario.path);
  ArcAvoidLayer avoid_layer{makeAvoidParameters()};
  LocalPlanLayer local_plan_layer{makeLocalPlanParameters(scenario.min_clearance_m)};
  LocalPlanLayer* layer = scenario.is_local_plan_enabled ? &local_plan_layer : nullptr;
  GateModel gate;
  ClosedLoopResult result;
  Pose2D pose = scenario.start_pose;
  LocalGrid grid;
  Pose2D pose_at_grid = pose;
  for (int step = 0; step < static_cast<int>(scenario.duration_s / kTimeStepS); ++step) {
    if (step % kGridUpdateEveryCycles == 0) {
      grid = world.makeGrid(pose);
      pose_at_grid = pose;
    }
    const double now_s = kTimeStepS * step;
    const auto cycle_started = std::chrono::steady_clock::now();
    const bool is_stop_zone_occupied = gate.update(world.hasEnoughRawCellsInStopZone(pose), now_s);
    FollowInputs follow_inputs;
    follow_inputs.is_obstacle_status_fresh = true;
    follow_inputs.is_stop_zone_occupied = is_stop_zone_occupied;
    const FollowResult follow_result = follow_layer.compute(pose, follow_inputs);

    const std::optional<Twist2D> local_plan_command = computeLocalPlanCommand(
        layer, follow_layer, follow_result, follow_inputs, pose, &grid, pose_at_grid, now_s);
    AvoidContext avoid_context{pose, follow_layer.pathPoints(), follow_result.closest_index, true,
                               &grid, now_s, follow_result.remaining_distance_m,
                               is_stop_zone_occupied, true};
    avoid_context.has_primary_command = local_plan_command.has_value();
    ArbitrationInput arbitration;
    arbitration.follow = follow_result.output;
    arbitration.avoid = avoid_layer.compute(avoid_context);
    applyLocalPlanCommand(local_plan_command, avoid_layer.isAvoiding(), arbitration);
    arbitration.is_pose_fresh = true;
    arbitration.is_grid_fresh = true;
    const ArbitrationResult command = arbitrate(arbitration);
    result.max_cycle_ms = std::max(
        result.max_cycle_ms, std::chrono::duration<double, std::milli>(
                                 std::chrono::steady_clock::now() - cycle_started).count());

    if (layer != nullptr) {
      const LocalPlanState state = layer->diagnostics().state;      result.did_see_no_path = result.did_see_no_path || state == LocalPlanState::kNoPath;
      result.did_see_search_failure =
          result.did_see_search_failure || state == LocalPlanState::kNoPath ||
          state == LocalPlanState::kNoGoal || state == LocalPlanState::kGoalBlocked ||
          state == LocalPlanState::kStartBlocked;
    }
    if (local_plan_command.has_value()) {
      ++result.local_plan_cycle_count;
      result.max_local_plan_speed_mps =
          std::max(result.max_local_plan_speed_mps, command.twist.linear_mps);
      result.did_use_avoid_layer_for_local_plan =
          result.did_use_avoid_layer_for_local_plan || command.source_layer == Layer::kAvoid;
      result.did_violate_invariant =
          result.did_violate_invariant || command.twist.linear_mps > kVelocityMaxMps + 1e-9 ||
          command.twist.linear_mps < 0.0 || std::fabs(command.twist.angular_rps) > 0.4 + 1e-9;
    }
    result.did_enter_stop_zone = result.did_enter_stop_zone || is_stop_zone_occupied;
    result.did_report_stuck = result.did_report_stuck || command.reason == StopReason::kStuck;
    if (command.reason == StopReason::kAtPathEnd) {
      result.did_reach_end = true;
      break;
    }
    const Twist2D twist = is_stop_zone_occupied ? Twist2D{} : command.twist;
    pose.yaw_rad += twist.angular_rps * kTimeStepS;
    pose.x_m += std::cos(pose.yaw_rad) * twist.linear_mps * kTimeStepS;
    pose.y_m += std::sin(pose.yaw_rad) * twist.linear_mps * kTimeStepS;
    result.max_deviation_m = std::max(result.max_deviation_m, follow_result.path_deviation_m);
    if (pose.x_m <= 7.0) {
      result.max_lateral_offset_before_corner_m =
          std::max(result.max_lateral_offset_before_corner_m, std::fabs(pose.y_m));
    }
    result.did_violate_invariant =
        result.did_violate_invariant || world.isInflatedOccupied(pose.x_m, pose.y_m);
  }
  if (layer != nullptr) {
    result.search_success_count = layer->diagnostics().search_success_count;
    // A failed search with a valid held path keeps the path (K8), so the state can stay FOLLOWING.
    result.did_see_search_failure =
        result.did_see_search_failure || layer->diagnostics().search_count > result.search_success_count;
  }
  result.final_pose = pose;
  return result;
}

LocalPlanContext makeContext(const std::vector<Point2D>& path, const LocalGrid* grid, double now_s) {
  return LocalPlanContext{Pose2D{}, Pose2D{}, path, 1, 1, 0, 8.0, grid, now_s, true, false, false};
}

World makeWallWithOpening(double opening_min_y_m, double opening_max_y_m) {
  World world;
  world.rectangles = {Rectangle{3.0, 3.2, -4.0, opening_min_y_m},
                      Rectangle{3.0, 3.2, opening_max_y_m, 4.0}};
  return world;
}

}  // namespace

// D-15: with no obstacle, on a path with a corner, the local plan is used and the layer stays follow.
TEST(LocalPlanClosedLoop, FollowsOpenFloorWithCornerAtOrBelowAvoidSpeed) {
  Scenario scenario;
  scenario.path = makeCornerPath();
  const ClosedLoopResult result = runClosedLoop(scenario);
  EXPECT_TRUE(result.did_reach_end);
  EXPECT_GT(result.local_plan_cycle_count, 0);
  EXPECT_FALSE(result.did_use_avoid_layer_for_local_plan);
  EXPECT_FALSE(result.did_violate_invariant);
  EXPECT_LE(result.max_lateral_offset_before_corner_m, 0.15);
  EXPECT_LT(result.max_cycle_ms, 100.0);
  EXPECT_GE(result.max_local_plan_speed_mps, 0.5);  // an open floor is driven near v_max, not at v_avoid
  std::cout << "[ MEASURED ] max cycle with A* (open floor, corner): " << result.max_cycle_ms << " ms\n";
}

// D-3: a wall with a 1.4 m opening beside the path.
TEST(LocalPlanClosedLoop, PassesThroughWideOpeningBesidePath) {
  Scenario scenario;
  scenario.world = makeWallWithOpening(0.8, 2.2);
  scenario.path = makeStraightPath(8.0);
  const ClosedLoopResult result = runClosedLoop(scenario);
  EXPECT_TRUE(result.did_reach_end);
  EXPECT_FALSE(result.did_enter_stop_zone);
  EXPECT_FALSE(result.did_report_stuck);
  EXPECT_FALSE(result.did_violate_invariant);
  EXPECT_GT(result.local_plan_cycle_count, 0);
  EXPECT_GT(result.search_success_count, 0u);
  EXPECT_LE(result.max_deviation_m, kMaxPathDeviationM + 0.1);
  std::cout << "[ MEASURED ] max cycle with A* (opening): " << result.max_cycle_ms << " ms\n";
}

// D-12: a 1.0 m opening is wide enough for the hard clearance and for the gate.
TEST(LocalPlanClosedLoop, PassesThroughOneMeterOpening) {
  Scenario scenario;
  scenario.world = makeWallWithOpening(0.8, 1.8);
  scenario.path = makeStraightPath(8.0);
  const ClosedLoopResult result = runClosedLoop(scenario);
  EXPECT_TRUE(result.did_reach_end);
  EXPECT_FALSE(result.did_enter_stop_zone);
  EXPECT_FALSE(result.did_report_stuck);
  EXPECT_FALSE(result.did_violate_invariant);
  EXPECT_GT(result.local_plan_cycle_count, 0);
  EXPECT_LE(result.max_deviation_m, kMaxPathDeviationM + 0.1);
}

// D-13: a 0.7 m opening is narrower than the hard clearance allows: A* reports NO_PATH. What the
// arcs do afterwards is not decided, but the body never enters an inflated cell.
TEST(LocalPlanClosedLoop, AStarDoesNotRouteThroughSevenTenthsMeterOpening) {
  Scenario scenario;
  scenario.world = makeWallWithOpening(0.8, 1.5);
  scenario.path = makeStraightPath(8.0);
  scenario.duration_s = 60.0;
  const ClosedLoopResult result = runClosedLoop(scenario);
  EXPECT_TRUE(result.did_see_no_path);
  EXPECT_FALSE(result.did_violate_invariant);
}

// D-1: a U shape opening towards the robot, centred on the path.
TEST(LocalPlanClosedLoop, GoesAroundUShapeFromOutside) {
  Scenario scenario;
  scenario.world.rectangles = {Rectangle{3.0, 3.2, -0.8, 0.8}, Rectangle{2.0, 3.0, 0.8, 1.0},
                               Rectangle{2.0, 3.0, -1.0, -0.8}};
  scenario.path = makeStraightPath(8.0);
  const ClosedLoopResult result = runClosedLoop(scenario);
  EXPECT_TRUE(result.did_reach_end);
  EXPECT_FALSE(result.did_enter_stop_zone);
  EXPECT_FALSE(result.did_report_stuck);
  EXPECT_FALSE(result.did_violate_invariant);
  EXPECT_GT(result.local_plan_cycle_count, 0);
  EXPECT_GT(result.search_success_count, 0u);
  EXPECT_LE(result.max_deviation_m, kMaxPathDeviationM + 0.1);
}

// D-4: a closed wall. The robot stops before it and reports STUCK; it never crosses the wall.
TEST(LocalPlanClosedLoop, StopsAtClosedWallAndReportsStuck) {
  Scenario scenario;
  scenario.world.rectangles = {Rectangle{3.0, 3.2, -4.0, 4.0}};
  scenario.path = makeStraightPath(8.0);
  scenario.duration_s = 60.0;
  const ClosedLoopResult result = runClosedLoop(scenario);
  EXPECT_FALSE(result.did_reach_end);
  EXPECT_TRUE(result.did_report_stuck);
  EXPECT_FALSE(result.did_violate_invariant);
  EXPECT_TRUE(result.did_see_search_failure);
  EXPECT_GT(result.local_plan_cycle_count, 0);  // A* was used on the way to the wall
  EXPECT_LT(result.final_pose.x_m, 3.0);
}

// D-16: a box beside the path, with a wide gate zone and a matching hard clearance. Without A* the
// gate stops the robot; with A* it passes at a distance.
TEST(LocalPlanClosedLoop, KeepsOutOfWideStopZoneBesideBox) {
  Scenario scenario;
  scenario.world.stop_zone_half_width_m = 0.4;
  scenario.world.rectangles = {Rectangle{3.0, 3.4, 0.3, 0.7}};
  scenario.path = makeStraightPath(8.0);
  scenario.min_clearance_m = 0.4;
  scenario.duration_s = 60.0;

  Scenario without_local_plan = scenario;
  without_local_plan.is_local_plan_enabled = false;
  const ClosedLoopResult without = runClosedLoop(without_local_plan);
  EXPECT_TRUE(without.did_enter_stop_zone);
  EXPECT_FALSE(without.did_reach_end);

  const ClosedLoopResult with = runClosedLoop(scenario);
  EXPECT_FALSE(with.did_enter_stop_zone);
  EXPECT_TRUE(with.did_reach_end);
  EXPECT_FALSE(with.did_violate_invariant);
}

TEST(LocalPlanClosedLoop, DisabledLayerLeavesTheClosedLoopToFollowAndAvoid) {
  Scenario scenario;
  scenario.path = makeStraightPath(8.0);
  scenario.is_local_plan_enabled = false;
  const ClosedLoopResult result = runClosedLoop(scenario);
  EXPECT_TRUE(result.did_reach_end);
  EXPECT_EQ(result.local_plan_cycle_count, 0);
}

// D-17: with an empty grid the thinned path is a straight line (start and goal).
TEST(LocalPlanLayer, ThinsPathToStraightLineOnEmptyGrid) {
  const std::vector<Point2D> path = {Point2D{0.0, 0.0}, Point2D{2.3, 1.0}};
  const LocalGrid grid = makeEmptyGrid();
  LocalPlanParameters parameters = makeLocalPlanParameters();
  parameters.goal.goal_distance_m = 2.0;
  LocalPlanLayer layer{parameters};
  LocalPlanContext context = makeContext(path, &grid, 0.0);
  context.remaining_distance_m = 2.5;
  ASSERT_TRUE(layer.compute(context).has_value());
  ASSERT_EQ(layer.diagnostics().path_points_in_map.size(), 2u);
}

// D-17: a thinned segment touches no blocked cell, also with the hard clearance off, where the
// segment may run along the inflated cells.
TEST(LocalPlanLayer, ThinnedPathNeverTouchesBlockedCellWithoutHardClearance) {
  const std::vector<Point2D> path = makeStraightPath(8.0);
  LocalGrid grid = makeEmptyGrid();
  fillRectangle(grid, Rectangle{1.0, 1.4, -0.4, 0.2});  // a box on the path, 0.2 m above the axis
  fillRectangle(grid, Rectangle{1.0, 1.1, 0.8, 1.3});   // a second box that invites corner cutting
  LocalPlanLayer layer{makeLocalPlanParameters(/*min_clearance_m=*/0.0)};
  ASSERT_TRUE(layer.compute(makeContext(path, &grid, 0.0)).has_value());
  const std::vector<Point2D>& held = layer.diagnostics().path_points_in_map;
  ASSERT_GE(held.size(), 2u);
  for (std::size_t index = 1; index < held.size(); ++index) {
    EXPECT_FALSE(isAnyCellOnSegmentBlocked(
        grid, held[index - 1], held[index], true, [&grid](std::size_t column, std::size_t row) {
          return grid.cells[row * grid.width_cells + column] >= 50;
        })) << "segment " << index;
  }
}

// D-17: the supercover walk sees a cell that the segment only touches at a corner.
TEST(GridLine, ReportsBlockedCellTouchedOnlyAtCorner) {
  LocalGrid grid = makeEmptyGrid();
  // The cell x [1.0, 1.1), y [0.3, 0.4) touches the line y = 0.4 x at the point (1.0, 0.4).
  grid.cells[static_cast<std::size_t>((0.3 + 4.0) / 0.1 + 1e-6) * grid.width_cells +
             static_cast<std::size_t>((1.0 + 2.0) / 0.1 + 1e-6)] = 100;
  const auto isOccupied = [&grid](std::size_t column, std::size_t row) {
    return grid.cells[row * grid.width_cells + column] >= 50;
  };
  EXPECT_TRUE(isAnyCellOnSegmentBlocked(grid, Point2D{0.0, 0.0}, Point2D{2.0, 0.8}, false, isOccupied));
  EXPECT_FALSE(isAnyCellOnSegmentBlocked(grid, Point2D{0.0, 0.0}, Point2D{2.0, 0.2}, false, isOccupied));
  // Outside the grid: skipped or blocking, as asked.
  EXPECT_FALSE(isAnyCellOnSegmentBlocked(grid, Point2D{5.0, 0.0}, Point2D{6.0, 0.0}, false, isOccupied));
  EXPECT_TRUE(isAnyCellOnSegmentBlocked(grid, Point2D{5.0, 0.0}, Point2D{6.0, 0.0}, true, isOccupied));
  EXPECT_TRUE(isAnyCellOnSegmentBlocked(grid, Point2D{0.0, 0.0}, Point2D{std::nan(""), 0.0}, false, isOccupied));
}

// Speed by clearance (K14 withdrawn): v_avoid at the hard clearance, v_max from the full speed
// clearance, linear and monotone in between.
TEST(LocalPlanSpeed, LimitFromClearanceHasTheBoundariesAndIsMonotone) {
  constexpr double kMinimum = 0.25;
  constexpr double kFull = 0.8;
  EXPECT_DOUBLE_EQ(speedLimitFromClearance(0.0, kMinimum, kFull, 0.25, 0.6), 0.25);
  EXPECT_DOUBLE_EQ(speedLimitFromClearance(kMinimum, kMinimum, kFull, 0.25, 0.6), 0.25);
  EXPECT_DOUBLE_EQ(speedLimitFromClearance(kFull, kMinimum, kFull, 0.25, 0.6), 0.6);
  EXPECT_DOUBLE_EQ(speedLimitFromClearance(5.0, kMinimum, kFull, 0.25, 0.6), 0.6);
  EXPECT_DOUBLE_EQ(speedLimitFromClearance(std::numeric_limits<double>::infinity(), kMinimum, kFull, 0.25, 0.6),
                   0.6);
  EXPECT_NEAR(speedLimitFromClearance(0.525, kMinimum, kFull, 0.25, 0.6), 0.425, 1e-12);
  double previous_mps = 0.0;
  for (double clearance_m = 0.0; clearance_m <= 1.2; clearance_m += 0.01) {
    const double limit_mps = speedLimitFromClearance(clearance_m, kMinimum, kFull, 0.25, 0.6);
    EXPECT_GE(limit_mps, previous_mps - 1e-12);
    EXPECT_GE(limit_mps, 0.25 - 1e-12);
    EXPECT_LE(limit_mps, 0.6 + 1e-12);
    previous_mps = limit_mps;
  }
  // Degenerate settings: a full speed clearance not above the minimum is a step; v_max below v_avoid
  // caps the low speed.
  EXPECT_DOUBLE_EQ(speedLimitFromClearance(0.3, 0.25, 0.25, 0.25, 0.6), 0.6);
  EXPECT_DOUBLE_EQ(speedLimitFromClearance(0.1, 0.25, 0.8, 0.25, 0.2), 0.2);
}

// A box beside a straight path: the nearer it is, the slower the layer drives; far away it drives at
// v_max, close to the hard clearance at v_avoid. The path is the shortest one (weight 0), so the
// clearance on it is the distance of the box.
TEST(LocalPlanSpeed, CommandSpeedFallsAsTheBoxGetsCloser) {
  const std::vector<Point2D> path = makeStraightPath(8.0);
  double previous_mps = 0.0;
  double nearest_mps = 0.0;
  double farthest_mps = 0.0;
  for (const double box_edge_y_m : {0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0}) {
    LocalGrid grid = makeEmptyGrid();
    fillRectangle(grid, Rectangle{0.4, 0.7, box_edge_y_m, box_edge_y_m + 0.4});
    LocalPlanParameters parameters = makeLocalPlanParameters();
    parameters.search.clearance_weight = 0.0;
    LocalPlanLayer layer{parameters};
    const std::optional<Twist2D> command = layer.compute(makeContext(path, &grid, 0.0));
    ASSERT_TRUE(command.has_value()) << box_edge_y_m;
    EXPECT_GE(command->linear_mps, previous_mps - 1e-9) << box_edge_y_m;
    EXPECT_GE(command->linear_mps, kVelocityAvoidMps - 1e-9) << box_edge_y_m;
    EXPECT_LE(command->linear_mps, kVelocityMaxMps + 1e-9) << box_edge_y_m;
    if (box_edge_y_m == 0.3) {
      nearest_mps = command->linear_mps;
    }
    farthest_mps = command->linear_mps;
    previous_mps = command->linear_mps;
  }
  EXPECT_NEAR(nearest_mps, kVelocityAvoidMps, 0.1);  // d = 0.3 is just outside the hard clearance
  EXPECT_NEAR(farthest_mps, kVelocityMaxMps, 1e-9);  // d = 1.0 is beyond the full speed clearance
}

// The open floor is driven at v_max; the slow zone still limits to v_slow.
TEST(LocalPlanSpeed, OpenFloorReachesVMaxAndSlowZoneStillLimits) {
  const std::vector<Point2D> path = makeStraightPath(8.0);
  const LocalGrid grid = makeEmptyGrid();
  LocalPlanLayer layer{makeLocalPlanParameters()};
  const std::optional<Twist2D> open_command = layer.compute(makeContext(path, &grid, 0.0));
  ASSERT_TRUE(open_command.has_value());
  EXPECT_NEAR(open_command->linear_mps, kVelocityMaxMps, 1e-9);
  EXPECT_NEAR(layer.diagnostics().speed_limit_mps, kVelocityMaxMps, 1e-9);

  LocalPlanContext slow_context = makeContext(path, &grid, 0.05);
  slow_context.is_slow_zone_occupied = true;
  const std::optional<Twist2D> slow_command = layer.compute(slow_context);
  ASSERT_TRUE(slow_command.has_value());
  EXPECT_LE(slow_command->linear_mps, 0.25 + 1e-9);  // v_slow
}

// The full speed clearance beyond the check distance is not seen: an obstacle farther than
// speed_check_m along the path does not slow the layer down.
TEST(LocalPlanSpeed, ObstacleBeyondSpeedCheckDistanceDoesNotSlowDown) {
  const std::vector<Point2D> path = makeStraightPath(8.0);
  LocalGrid grid = makeEmptyGrid();
  fillRectangle(grid, Rectangle{2.4, 2.7, 0.3, 0.7});  // more than speed_check_m + full clearance ahead
  LocalPlanParameters parameters = makeLocalPlanParameters();
  parameters.search.clearance_weight = 0.0;
  LocalPlanLayer layer{parameters};
  const std::optional<Twist2D> command = layer.compute(makeContext(path, &grid, 0.0));
  ASSERT_TRUE(command.has_value());
  EXPECT_NEAR(command->linear_mps, kVelocityMaxMps, 1e-9);
}

// D-8: the premises.
TEST(LocalPlanLayer, PremisesDiscardOrKeepTheHeldPath) {
  const std::vector<Point2D> path = makeStraightPath(8.0);
  const LocalGrid grid = makeEmptyGrid();
  LocalPlanLayer layer{makeLocalPlanParameters()};

  ASSERT_TRUE(layer.compute(makeContext(path, &grid, 0.0)).has_value());
  EXPECT_EQ(layer.diagnostics().state, LocalPlanState::kFollowing);
  EXPECT_FALSE(layer.diagnostics().path_points_in_map.empty());

  // The stop zone is occupied: no command, the path is kept.
  LocalPlanContext stop_zone_context = makeContext(path, &grid, 0.05);
  stop_zone_context.is_stop_zone_occupied = true;
  EXPECT_FALSE(layer.compute(stop_zone_context).has_value());
  EXPECT_FALSE(layer.diagnostics().path_points_in_map.empty());

  // A new path_id, a stale grid, a stale obstacle status or the path end drop the path.
  LocalPlanContext new_path_context = makeContext(path, &grid, 0.1);
  new_path_context.path_id = 2;
  ASSERT_TRUE(layer.compute(new_path_context).has_value());
  EXPECT_FALSE(layer.compute(makeContext(path, nullptr, 0.15)).has_value());
  EXPECT_TRUE(layer.diagnostics().path_points_in_map.empty());
  EXPECT_EQ(layer.diagnostics().state, LocalPlanState::kIdle);

  ASSERT_TRUE(layer.compute(makeContext(path, &grid, 0.2)).has_value());
  LocalPlanContext stale_status_context = makeContext(path, &grid, 0.25);
  stale_status_context.is_obstacle_status_fresh = false;
  EXPECT_FALSE(layer.compute(stale_status_context).has_value());
  EXPECT_TRUE(layer.diagnostics().path_points_in_map.empty());

  ASSERT_TRUE(layer.compute(makeContext(path, &grid, 0.3)).has_value());
  LocalPlanContext at_end_context = makeContext(path, &grid, 0.35);
  at_end_context.remaining_distance_m = 0.1;
  EXPECT_FALSE(layer.compute(at_end_context).has_value());
  EXPECT_TRUE(layer.diagnostics().path_points_in_map.empty());
}

// D-7: an obstacle that appears on the held path stops the command along that path.
TEST(LocalPlanLayer, ObstacleOnHeldPathIsNotFollowed) {
  const std::vector<Point2D> path = makeStraightPath(8.0);
  LocalPlanLayer layer{makeLocalPlanParameters()};
  const LocalGrid free_grid = makeEmptyGrid();
  ASSERT_TRUE(layer.compute(makeContext(path, &free_grid, 0.0)).has_value());

  LocalGrid blocked_grid = makeEmptyGrid();
  fillRectangle(blocked_grid, Rectangle{1.0, 1.3, -4.0, 4.0});  // a wall across the grid
  EXPECT_FALSE(layer.compute(makeContext(path, &blocked_grid, 0.05)).has_value());
}

// The command check: the command of the layer is dropped when its arc leaves the corridor of the
// global path (max_path_deviation_m), and the state says so.
TEST(LocalPlanLayer, CommandOutsideCorridorIsRejected) {
  const std::vector<Point2D> path = makeStraightPath(8.0);
  const LocalGrid grid = makeEmptyGrid();
  LocalPlanParameters parameters = makeLocalPlanParameters();
  parameters.max_path_deviation_m = 0.5;
  LocalPlanLayer layer{parameters};
  ASSERT_TRUE(layer.compute(makeContext(path, &grid, 0.0)).has_value());

  LocalPlanContext moved_context = makeContext(path, &grid, 0.05);
  moved_context.pose = Pose2D{0.5, 1.0, 0.0};  // the robot is 1.0 m beside the path, grid pose unchanged
  EXPECT_FALSE(layer.compute(moved_context).has_value());
  EXPECT_EQ(layer.diagnostics().state, LocalPlanState::kCommandBlocked);
}

// The command check: an occupied cell on the arc of the command rejects it, although the held path
// itself is free. The grid is taken at the origin; the robot has since moved sideways.
TEST(LocalPlanLayer, CommandThroughOccupiedCellIsRejected) {
  const std::vector<Point2D> path = makeStraightPath(8.0);
  LocalGrid grid = makeEmptyGrid();
  fillRectangle(grid, Rectangle{0.85, 1.0, 0.3, 0.5});
  LocalPlanLayer layer{makeLocalPlanParameters()};
  ASSERT_TRUE(layer.compute(makeContext(path, &grid, 0.0)).has_value());

  LocalPlanContext moved_context = makeContext(path, &grid, 0.05);
  moved_context.pose = Pose2D{0.5, 0.6, 0.0};
  EXPECT_FALSE(layer.compute(moved_context).has_value());
  EXPECT_EQ(layer.diagnostics().state, LocalPlanState::kCommandBlocked);
}

// A changed hard clearance drops the held path (safety parameter, L3 of the review).
TEST(LocalPlanLayer, ChangedMinClearanceDropsHeldPath) {
  const std::vector<Point2D> path = makeStraightPath(8.0);
  const LocalGrid grid = makeEmptyGrid();
  LocalPlanLayer layer{makeLocalPlanParameters(0.25)};
  ASSERT_TRUE(layer.compute(makeContext(path, &grid, 0.0)).has_value());
  EXPECT_FALSE(layer.diagnostics().path_points_in_map.empty());
  layer.updateParameters(makeLocalPlanParameters(0.25));
  EXPECT_FALSE(layer.diagnostics().path_points_in_map.empty());
  layer.updateParameters(makeLocalPlanParameters(0.4));
  EXPECT_TRUE(layer.diagnostics().path_points_in_map.empty());
}

// E-8 and the stale pose: the node functions drop the held path when a premise of the node is
// missing, and the layer is not called.
TEST(LocalPlanWiring, MissingPoseAtGridOrStalePoseResetsTheLayer) {
  const std::vector<Point2D> path = makeStraightPath(8.0);
  const LocalGrid grid = makeEmptyGrid();
  FollowLayer follow_layer{FollowParameters{}};
  follow_layer.tryAcceptPath(1, 1, path);
  FollowInputs follow_inputs;
  follow_inputs.is_obstacle_status_fresh = true;
  const FollowResult follow_result = follow_layer.compute(Pose2D{}, follow_inputs);
  LocalPlanLayer layer{makeLocalPlanParameters()};

  const Pose2D pose{};
  EXPECT_TRUE(computeLocalPlanCommand(&layer, follow_layer, follow_result, follow_inputs, pose, &grid,
                                      pose, 0.0).has_value());
  EXPECT_FALSE(layer.diagnostics().path_points_in_map.empty());
  // No pose at the time of the grid: no A*, the path is dropped.
  EXPECT_FALSE(computeLocalPlanCommand(&layer, follow_layer, follow_result, follow_inputs, pose, &grid,
                                       std::nullopt, 0.05).has_value());
  EXPECT_TRUE(layer.diagnostics().path_points_in_map.empty());

  ASSERT_TRUE(computeLocalPlanCommand(&layer, follow_layer, follow_result, follow_inputs, pose, &grid,
                                      pose, 0.1).has_value());
  // A stale grid (nullptr) drops the path.
  EXPECT_FALSE(computeLocalPlanCommand(&layer, follow_layer, follow_result, follow_inputs, pose, nullptr,
                                       pose, 0.15).has_value());
  EXPECT_TRUE(layer.diagnostics().path_points_in_map.empty());

  ASSERT_TRUE(computeLocalPlanCommand(&layer, follow_layer, follow_result, follow_inputs, pose, &grid,
                                      pose, 0.2).has_value());
  resetLocalPlanOnStalePose(&layer);
  EXPECT_TRUE(layer.diagnostics().path_points_in_map.empty());
  EXPECT_EQ(layer.diagnostics().state, LocalPlanState::kIdle);

  // Disabled (no layer): nothing happens.
  EXPECT_FALSE(computeLocalPlanCommand(nullptr, follow_layer, follow_result, follow_inputs, pose, &grid,
                                       pose, 0.25).has_value());
  resetLocalPlanOnStalePose(nullptr);
}

// E-3: the command goes to the avoid output while avoiding, to the follow output otherwise.
TEST(LocalPlanWiring, CommandGoesToAvoidOrFollowOutput) {
  const Twist2D command{0.2, 0.1};
  ArbitrationInput while_avoiding;
  applyLocalPlanCommand(command, true, while_avoiding);
  EXPECT_TRUE(while_avoiding.avoid.is_asserted);
  EXPECT_DOUBLE_EQ(while_avoiding.avoid.twist.linear_mps, 0.2);
  EXPECT_FALSE(while_avoiding.follow.is_asserted);
  const ArbitrationResult avoid_result = arbitrate([&] {
    ArbitrationInput input = while_avoiding;
    input.is_pose_fresh = true;
    input.is_grid_fresh = true;
    return input;
  }());
  EXPECT_EQ(avoid_result.source_layer, Layer::kAvoid);
  EXPECT_EQ(avoid_result.reason, StopReason::kOk);

  ArbitrationInput not_avoiding;
  applyLocalPlanCommand(command, false, not_avoiding);
  EXPECT_TRUE(not_avoiding.follow.is_asserted);
  EXPECT_FALSE(not_avoiding.avoid.is_asserted);
  not_avoiding.is_pose_fresh = true;
  not_avoiding.is_grid_fresh = true;
  EXPECT_EQ(arbitrate(not_avoiding).source_layer, Layer::kFollow);

  ArbitrationInput untouched;
  applyLocalPlanCommand(std::nullopt, true, untouched);
  EXPECT_FALSE(untouched.avoid.is_asserted);
  EXPECT_FALSE(untouched.follow.is_asserted);
}

// E-7: one line per state change, with the cumulative counts; nothing while the state stays.
TEST(LocalPlanWiring, LogsOnlyWhenTheStateChanges) {
  LocalPlanLogTracker tracker;
  LocalPlanDiagnostics diagnostics;
  ArbitrationInput input;
  EXPECT_FALSE(tracker.update(diagnostics, false, input).has_value());

  diagnostics.state = LocalPlanState::kFollowing;
  diagnostics.search_count = 1;
  diagnostics.search_success_count = 1;
  const auto first = tracker.update(diagnostics, true, input);
  ASSERT_TRUE(first.has_value());
  EXPECT_NE(first->find("IDLE -> FOLLOWING"), std::string::npos);
  EXPECT_NE(first->find("local_plan_cycles=1"), std::string::npos);
  EXPECT_FALSE(tracker.update(diagnostics, true, input).has_value());

  diagnostics.state = LocalPlanState::kNoPath;
  input.avoid.is_asserted = true;
  input.avoid.reason = StopReason::kOk;
  const auto second = tracker.update(diagnostics, false, input);
  ASSERT_TRUE(second.has_value());
  EXPECT_NE(second->find("FOLLOWING -> NO_PATH"), std::string::npos);
  EXPECT_NE(second->find("arc_cycles=1"), std::string::npos);
  EXPECT_EQ(tracker.counters().local_plan_cycles, 2u);
}

// has_primary_command keeps the avoid layer from waiting and from asserting.
TEST(ArcAvoidLayerPrimaryCommand, UpdatesStateOnlyAndClearsWaiting) {
  ArcAvoidLayer layer{makeAvoidParameters()};
  const std::vector<Point2D> path = makeStraightPath(8.0);
  LocalGrid grid = makeEmptyGrid();
  fillRectangle(grid, Rectangle{1.0, 1.3, -4.0, 4.0});
  AvoidContext context{Pose2D{}, path, 0, true, &grid, 0.0, 8.0, false, true};
  // No feasible arc: the layer waits and asserts.
  EXPECT_TRUE(layer.compute(context).is_asserted);
  EXPECT_TRUE(layer.isAvoiding());
  context.now_s = 100.0;
  context.has_primary_command = true;
  const LayerOutput output = layer.compute(context);
  EXPECT_FALSE(output.is_asserted);
  EXPECT_TRUE(layer.isAvoiding());
  EXPECT_TRUE(layer.candidates().empty());
  // The waiting clock was cleared: without the primary command the timeout starts again.
  context.has_primary_command = false;
  EXPECT_NE(layer.compute(context).reason, StopReason::kStuck);
}

}  // namespace lightnav_controller
