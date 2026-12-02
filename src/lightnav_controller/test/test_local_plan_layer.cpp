#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <vector>

#include "lightnav_controller/arbitrate.hpp"
#include "lightnav_controller/avoid_layer.hpp"
#include "lightnav_controller/follow_layer.hpp"
#include "lightnav_controller/local_plan_layer.hpp"

namespace lightnav_controller {
namespace {

constexpr double kTimeStepS = 0.05;  // control cycle, 20 Hz
constexpr int kGridUpdateEveryCycles = 2;  // local grid, 10 Hz
constexpr double kInflationM = 0.2;
constexpr double kStopZoneForwardM = 0.3;
constexpr double kStopZoneHalfWidthM = 0.25;
constexpr double kMaxPathDeviationM = 2.5;
constexpr double kVelocityAvoidMps = 0.25;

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

std::vector<Point2D> makeStraightPath(double length_m) {
  std::vector<Point2D> points;
  for (double x_m = 0.0; x_m <= length_m + 1e-9; x_m += 0.2) {
    points.push_back(Point2D{x_m, 0.0});
  }
  return points;
}

LocalPlanParameters makeLocalPlanParameters() {
  LocalPlanParameters parameters;
  parameters.max_path_deviation_m = kMaxPathDeviationM;
  parameters.search.min_clearance_m = kStopZoneHalfWidthM;
  parameters.search.clearance_m = 0.5;
  return parameters;
}

AvoidParameters makeAvoidParameters() {
  AvoidParameters parameters;
  parameters.max_path_deviation_m = kMaxPathDeviationM;
  parameters.arc_length_m = 0.8;
  return parameters;
}

// Raw obstacles in the map frame are seen as an inflated grid in the body frame of the pose.
struct World {
  std::vector<Rectangle> rectangles;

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
        const Point2D center_in_map = toWorldPoint(pose, center_in_body);
        if (isInflatedOccupied(center_in_map.x_m, center_in_map.y_m)) {
          grid.cells[row * grid.width_cells + column] = 100;
        }
      }
    }
    return grid;
  }

  // The gate model: at least 2 raw cells inside the stop zone (the hold time is not modelled).
  bool isStopZoneOccupied(const Pose2D& pose) const {
    int raw_cell_count = 0;
    for (double body_x_m = 0.05; body_x_m <= kStopZoneForwardM; body_x_m += 0.1) {
      for (double body_y_m = -kStopZoneHalfWidthM + 0.05; body_y_m < kStopZoneHalfWidthM; body_y_m += 0.1) {
        const Point2D point_in_map = toWorldPoint(pose, Point2D{body_x_m, body_y_m});
        if (isRawOccupied(point_in_map.x_m, point_in_map.y_m)) {
          ++raw_cell_count;
        }
      }
    }
    return raw_cell_count >= 2;
  }

  static Point2D toWorldPoint(const Pose2D& pose, const Point2D& point_in_body) {
    return Point2D{
        pose.x_m + std::cos(pose.yaw_rad) * point_in_body.x_m - std::sin(pose.yaw_rad) * point_in_body.y_m,
        pose.y_m + std::sin(pose.yaw_rad) * point_in_body.x_m + std::cos(pose.yaw_rad) * point_in_body.y_m};
  }
};

struct ClosedLoopResult {
  bool did_reach_end{false};
  bool did_enter_stop_zone{false};
  bool did_report_stuck{false};
  bool did_violate_invariant{false};
  bool did_use_local_plan{false};
  Layer layer_of_local_plan_command{Layer::kNone};
  double max_deviation_m{0.0};
  double max_cycle_ms{0.0};
  Pose2D final_pose;
};

ClosedLoopResult runClosedLoop(const World& world, const std::vector<Point2D>& path,
                               const Pose2D& start_pose, bool is_local_plan_enabled,
                               double duration_s = 120.0) {
  FollowParameters follow_parameters;
  follow_parameters.v_max_mps = 0.3;
  FollowLayer follow_layer{follow_parameters};
  follow_layer.tryAcceptPath(1, 1, path);
  ArcAvoidLayer avoid_layer{makeAvoidParameters()};
  LocalPlanLayer local_plan_layer{makeLocalPlanParameters()};
  ClosedLoopResult result;
  Pose2D pose = start_pose;
  LocalGrid grid;
  Pose2D pose_at_grid = pose;
  for (int step = 0; step < static_cast<int>(duration_s / kTimeStepS); ++step) {
    if (step % kGridUpdateEveryCycles == 0) {
      grid = world.makeGrid(pose);
      pose_at_grid = pose;
    }
    const double now_s = kTimeStepS * step;
    const auto cycle_started = std::chrono::steady_clock::now();
    const bool is_stop_zone_occupied = world.isStopZoneOccupied(pose);
    FollowInputs follow_inputs;
    follow_inputs.is_obstacle_status_fresh = true;
    follow_inputs.is_stop_zone_occupied = is_stop_zone_occupied;
    FollowResult follow_result = follow_layer.compute(pose, follow_inputs);

    std::optional<Twist2D> local_plan_command;
    if (is_local_plan_enabled) {
      local_plan_command = local_plan_layer.compute(LocalPlanContext{
          pose, pose_at_grid, follow_layer.pathPoints(), 1, 1, follow_result.closest_index,
          follow_result.remaining_distance_m, &grid, now_s, true, is_stop_zone_occupied, false});
    }
    AvoidContext avoid_context{pose, follow_layer.pathPoints(), follow_result.closest_index, true,
                               &grid, now_s, follow_result.remaining_distance_m,
                               is_stop_zone_occupied, true};
    avoid_context.has_primary_command = local_plan_command.has_value();
    ArbitrationInput arbitration;
    arbitration.follow = follow_result.output;
    arbitration.avoid = avoid_layer.compute(avoid_context);
    if (local_plan_command.has_value()) {
      LayerOutput local_output;
      local_output.is_asserted = true;
      local_output.twist = *local_plan_command;
      (avoid_layer.isAvoiding() ? arbitration.avoid : arbitration.follow) = local_output;
      result.did_use_local_plan = true;
    }
    arbitration.is_pose_fresh = true;
    arbitration.is_grid_fresh = true;
    const ArbitrationResult command = arbitrate(arbitration);
    result.max_cycle_ms = std::max(
        result.max_cycle_ms, std::chrono::duration<double, std::milli>(
                                 std::chrono::steady_clock::now() - cycle_started).count());
    if (local_plan_command.has_value()) {
      result.layer_of_local_plan_command = command.source_layer;
      result.did_violate_invariant =
          result.did_violate_invariant || command.twist.linear_mps > kVelocityAvoidMps + 1e-9 ||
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
    result.did_violate_invariant =
        result.did_violate_invariant || world.isInflatedOccupied(pose.x_m, pose.y_m);
  }
  result.final_pose = pose;
  return result;
}

LocalPlanContext makeContext(const std::vector<Point2D>& path, const LocalGrid* grid, double now_s) {
  return LocalPlanContext{Pose2D{}, Pose2D{}, path, 1, 1, 0, 8.0, grid, now_s, true, false, false};
}

}  // namespace

// D-15: with no obstacle the local plan follows the global path and the layer stays follow.
TEST(LocalPlanClosedLoop, FollowsOpenFloorAtOrBelowAvoidSpeed) {
  const World world;
  const ClosedLoopResult result =
      runClosedLoop(world, makeStraightPath(8.0), Pose2D{}, true);
  EXPECT_TRUE(result.did_reach_end);
  EXPECT_TRUE(result.did_use_local_plan);
  EXPECT_EQ(result.layer_of_local_plan_command, Layer::kFollow);
  EXPECT_FALSE(result.did_violate_invariant);
  EXPECT_LE(result.max_deviation_m, 0.15);
  EXPECT_LT(result.max_cycle_ms, 100.0);
  std::cout << "[ MEASURED ] max cycle with A* (open floor): " << result.max_cycle_ms << " ms\n";
}

// D-3: a wall with a 1.4 m opening beside the path.
TEST(LocalPlanClosedLoop, PassesThroughOpeningBesidePath) {
  World world;
  world.rectangles = {Rectangle{3.0, 3.2, -4.0, 0.8}, Rectangle{3.0, 3.2, 2.2, 4.0}};
  const ClosedLoopResult result =
      runClosedLoop(world, makeStraightPath(8.0), Pose2D{}, true);
  EXPECT_TRUE(result.did_reach_end);
  EXPECT_FALSE(result.did_enter_stop_zone);
  EXPECT_FALSE(result.did_report_stuck);
  EXPECT_FALSE(result.did_violate_invariant);
  EXPECT_LE(result.max_deviation_m, kMaxPathDeviationM + 1e-6);
  std::cout << "[ MEASURED ] max cycle with A* (opening): " << result.max_cycle_ms << " ms\n";
}

// D-1: a U shape opening towards the robot, centred on the path.
TEST(LocalPlanClosedLoop, GoesAroundUShapeFromOutside) {
  World world;
  world.rectangles = {Rectangle{3.0, 3.2, -0.8, 0.8}, Rectangle{2.0, 3.0, 0.8, 1.0},
                      Rectangle{2.0, 3.0, -1.0, -0.8}};
  const ClosedLoopResult result =
      runClosedLoop(world, makeStraightPath(8.0), Pose2D{}, true);
  EXPECT_TRUE(result.did_reach_end);
  EXPECT_FALSE(result.did_enter_stop_zone);
  EXPECT_FALSE(result.did_report_stuck);
  EXPECT_FALSE(result.did_violate_invariant);
}

// D-4: a closed wall. The robot stops before it and reports STUCK; it never crosses the wall.
TEST(LocalPlanClosedLoop, StopsAtClosedWallAndReportsStuck) {
  World world;
  world.rectangles = {Rectangle{3.0, 3.2, -4.0, 4.0}};
  const ClosedLoopResult result =
      runClosedLoop(world, makeStraightPath(8.0), Pose2D{}, true, 60.0);
  EXPECT_FALSE(result.did_reach_end);
  EXPECT_TRUE(result.did_report_stuck);
  EXPECT_FALSE(result.did_violate_invariant);
  EXPECT_LT(result.final_pose.x_m, 3.0);
}

// The disabled layer is simply not called, so the closed loop is the existing follow + avoid one.
TEST(LocalPlanClosedLoop, DisabledLayerLeavesTheClosedLoopToFollowAndAvoid) {
  const World world;
  const ClosedLoopResult result = runClosedLoop(world, makeStraightPath(8.0), Pose2D{}, false);
  EXPECT_TRUE(result.did_reach_end);
  EXPECT_FALSE(result.did_use_local_plan);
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
  LocalPlanContext stale_grid_context = makeContext(path, nullptr, 0.15);
  EXPECT_FALSE(layer.compute(stale_grid_context).has_value());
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
  for (std::size_t row = 0; row < blocked_grid.height_cells; ++row) {
    for (std::size_t column = 0; column < blocked_grid.width_cells; ++column) {
      const double x_m = blocked_grid.origin_x_m + (static_cast<double>(column) + 0.5) * 0.1;
      if (x_m > 1.0 && x_m < 1.3) {
        blocked_grid.cells[row * blocked_grid.width_cells + column] = 100;  // a wall across the grid
      }
    }
  }
  EXPECT_FALSE(layer.compute(makeContext(path, &blocked_grid, 0.05)).has_value());
}

// D-10: has_primary_command keeps the avoid layer from waiting and from asserting.
TEST(ArcAvoidLayerPrimaryCommand, UpdatesStateOnlyAndClearsWaiting) {
  ArcAvoidLayer layer{makeAvoidParameters()};
  const std::vector<Point2D> path = makeStraightPath(8.0);
  LocalGrid grid = makeEmptyGrid();
  for (std::size_t row = 0; row < grid.height_cells; ++row) {
    for (std::size_t column = 0; column < grid.width_cells; ++column) {
      const double x_m = grid.origin_x_m + (static_cast<double>(column) + 0.5) * 0.1;
      if (x_m > 1.0 && x_m < 1.3) {
        grid.cells[row * grid.width_cells + column] = 100;
      }
    }
  }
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
