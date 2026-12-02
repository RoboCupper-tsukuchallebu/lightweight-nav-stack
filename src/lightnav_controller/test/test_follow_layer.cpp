#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <vector>

#include "lightnav_controller/arbitrate.hpp"
#include "lightnav_controller/avoid_layer.hpp"
#include "lightnav_controller/follow_layer.hpp"

using namespace lightnav_controller;

namespace {

std::vector<Point2D> straightPath(double length_m, double step_m = 0.1) {
  std::vector<Point2D> points;
  for (double x_m = 0.0; x_m <= length_m + 1e-9; x_m += step_m) {
    points.push_back(Point2D{x_m, 0.0});
  }
  return points;
}

FollowInputs freshInputs() {
  FollowInputs inputs;
  inputs.is_obstacle_status_fresh = true;
  return inputs;
}

}  // namespace

TEST(PathAcceptance, SameSessionOnlyAcceptsNonDecreasingPathId) {
  FollowLayer layer{FollowParameters{}};
  EXPECT_TRUE(layer.tryAcceptPath(7, 2, straightPath(5.0)));
  EXPECT_FALSE(layer.tryAcceptPath(7, 1, straightPath(5.0)));
  EXPECT_TRUE(layer.tryAcceptPath(7, 2, straightPath(5.0)));
  EXPECT_TRUE(layer.tryAcceptPath(7, 3, straightPath(5.0)));
  EXPECT_EQ(layer.pathId(), 3u);
}

TEST(PathAcceptance, DifferentSessionAlwaysReplaces) {
  FollowLayer layer{FollowParameters{}};
  layer.tryAcceptPath(7, 9, straightPath(5.0));
  EXPECT_TRUE(layer.tryAcceptPath(8, 1, straightPath(5.0)));
  EXPECT_EQ(layer.sessionId(), 8u);
  EXPECT_EQ(layer.pathId(), 1u);
}

TEST(PathAcceptance, ZeroSessionIsRejected) {
  FollowLayer layer{FollowParameters{}};
  EXPECT_FALSE(layer.tryAcceptPath(0, 1, straightPath(5.0)));
}

TEST(FollowLayer, NoPathStops) {
  FollowLayer layer{FollowParameters{}};
  const FollowResult result = layer.compute(Pose2D{}, freshInputs());
  EXPECT_FALSE(result.output.is_asserted);
  EXPECT_EQ(result.output.reason, StopReason::kNoPath);
}

TEST(FollowLayer, EmptyPathMeansStop) {
  FollowLayer layer{FollowParameters{}};
  layer.tryAcceptPath(1, 1, {});
  EXPECT_EQ(layer.compute(Pose2D{}, freshInputs()).output.reason, StopReason::kNoPath);
}

TEST(FollowLayer, StraightPathDrivesAtMaxSpeedWithoutTurning) {
  FollowLayer layer{FollowParameters{}};
  layer.tryAcceptPath(1, 1, straightPath(20.0));
  const FollowResult result = layer.compute(Pose2D{0.0, 0.0, 0.0}, freshInputs());
  ASSERT_TRUE(result.output.is_asserted);
  EXPECT_NEAR(result.output.twist.linear_mps, 0.6, 1e-9);
  EXPECT_NEAR(result.output.twist.angular_rps, 0.0, 1e-9);
}

TEST(FollowLayer, LateralOffsetTurnsTowardPath) {
  FollowLayer layer{FollowParameters{}};
  layer.tryAcceptPath(1, 1, straightPath(20.0));
  // Robot is left of the path (y>0), facing +x: must turn right (negative).
  const FollowResult result = layer.compute(Pose2D{0.0, 0.5, 0.0}, freshInputs());
  ASSERT_TRUE(result.output.is_asserted);
  EXPECT_LT(result.output.twist.angular_rps, 0.0);
  EXPECT_LE(std::fabs(result.output.twist.angular_rps), 0.4 + 1e-9);
}

TEST(FollowLayer, LargeHeadingErrorRotatesInPlace) {
  FollowLayer layer{FollowParameters{}};
  layer.tryAcceptPath(1, 1, straightPath(20.0));
  const FollowResult result = layer.compute(Pose2D{0.0, 0.0, 3.0}, freshInputs());
  ASSERT_TRUE(result.output.is_asserted);
  EXPECT_DOUBLE_EQ(result.output.twist.linear_mps, 0.0);
  EXPECT_DOUBLE_EQ(std::fabs(result.output.twist.angular_rps), 0.3);
}

TEST(FollowLayer, SlowZoneCapsSpeed) {
  FollowLayer layer{FollowParameters{}};
  layer.tryAcceptPath(1, 1, straightPath(20.0));
  FollowInputs inputs = freshInputs();
  inputs.is_slow_zone_occupied = true;
  EXPECT_DOUBLE_EQ(layer.compute(Pose2D{}, inputs).output.twist.linear_mps, 0.25);
}

TEST(FollowLayer, StopZoneAndStaleObstacleStatusStop) {
  FollowLayer layer{FollowParameters{}};
  layer.tryAcceptPath(1, 1, straightPath(20.0));
  FollowInputs blocked = freshInputs();
  blocked.is_stop_zone_occupied = true;
  EXPECT_EQ(layer.compute(Pose2D{}, blocked).output.reason, StopReason::kBlocked);
  EXPECT_EQ(layer.compute(Pose2D{}, FollowInputs{}).output.reason, StopReason::kObstacleStale);
}

TEST(FollowLayer, SlowsNearEndAndStopsWithinGoalTolerance) {
  FollowLayer layer{FollowParameters{}};
  layer.tryAcceptPath(1, 1, straightPath(10.0));
  layer.compute(Pose2D{5.0, 0.0, 0.0}, freshInputs());  // advance within search_window_m
  const FollowResult near_end = layer.compute(Pose2D{9.0, 0.0, 0.0}, freshInputs());
  ASSERT_TRUE(near_end.output.is_asserted);
  EXPECT_NEAR(near_end.output.twist.linear_mps, 0.5 * near_end.remaining_distance_m, 1e-9);
  const FollowResult at_end = layer.compute(Pose2D{9.9, 0.0, 0.0}, freshInputs());
  EXPECT_FALSE(at_end.output.is_asserted);
  EXPECT_EQ(at_end.output.reason, StopReason::kAtPathEnd);
}

TEST(FollowLayer, NearestSearchOnlyMovesForwardWithinWindow) {
  FollowLayer layer{FollowParameters{}};
  layer.tryAcceptPath(1, 1, straightPath(20.0));
  EXPECT_EQ(layer.compute(Pose2D{3.0, 0.0, 0.0}, freshInputs()).closest_index, 30u);
  // Jumping back does not move the index backwards.
  EXPECT_EQ(layer.compute(Pose2D{1.0, 0.0, 0.0}, freshInputs()).closest_index, 30u);
  // A pose beyond search_window_m (5 m) ahead is clamped to the window.
  const std::size_t clamped_index =
      layer.compute(Pose2D{15.0, 0.0, 0.0}, freshInputs()).closest_index;
  EXPECT_GE(clamped_index, 79u);
  EXPECT_LE(clamped_index, 80u);
}

// Straight path along +x (0.25 m steps: exact in binary so the lookahead point is x=1.0), defaults: lookahead 1.0, v_max 0.6, w_max 0.4, w_rotate 0.3.
TEST(PurePursuit, RightOfPathWithPositiveYawTurnsLeftWithExactCurvature) {
  FollowLayer layer{FollowParameters{}};
  layer.tryAcceptPath(1, 1, straightPath(20.0, 0.25));
  // Target (1,0). Body frame: forward=cos(0.3), lateral=-sin(0.3), L^2=1.
  const double expected_curvature = 2.0 * -std::sin(0.3);
  const FollowResult result = layer.compute(Pose2D{0.0, 0.0, 0.3}, freshInputs());
  ASSERT_TRUE(result.output.is_asserted);
  EXPECT_NEAR(result.output.twist.linear_mps, 0.6, 1e-9);
  EXPECT_NEAR(result.output.twist.angular_rps, 0.6 * expected_curvature, 1e-9);
}

TEST(PurePursuit, NegativeYawMirrorsTheSign) {
  FollowLayer layer{FollowParameters{}};
  layer.tryAcceptPath(1, 1, straightPath(20.0, 0.25));
  const FollowResult result = layer.compute(Pose2D{0.0, 0.0, -0.3}, freshInputs());
  ASSERT_TRUE(result.output.is_asserted);
  EXPECT_NEAR(result.output.twist.angular_rps, 0.6 * 2.0 * std::sin(0.3), 1e-9);
}

TEST(PurePursuit, RotateInPlaceTurnsTowardTheTargetSide) {
  FollowLayer layer{FollowParameters{}};
  layer.tryAcceptPath(1, 1, straightPath(20.0, 0.25));
  // Facing +y with the target at +x: target is on the right -> negative.
  const FollowResult facing_left = layer.compute(Pose2D{0.0, 0.0, M_PI / 2.0}, freshInputs());
  EXPECT_DOUBLE_EQ(facing_left.output.twist.linear_mps, 0.0);
  EXPECT_DOUBLE_EQ(facing_left.output.twist.angular_rps, -0.3);
  // Facing -y: target is on the left -> positive.
  const FollowResult facing_right = layer.compute(Pose2D{0.0, 0.0, -M_PI / 2.0}, freshInputs());
  EXPECT_DOUBLE_EQ(facing_right.output.twist.angular_rps, 0.3);
}

TEST(PurePursuit, CurvatureLimitsSpeedAndMatchesFormula) {
  FollowLayer layer{FollowParameters{}};
  layer.tryAcceptPath(1, 1, straightPath(20.0, 0.25));
  // 0.5 m left of the path: target (1,0) -> lateral=-0.5, L^2=1.25, kappa=-0.8.
  const FollowResult result = layer.compute(Pose2D{0.0, 0.5, 0.0}, freshInputs());
  EXPECT_NEAR(result.output.twist.linear_mps, 0.4 / 0.8, 1e-9);  // w_max/|kappa|
  EXPECT_NEAR(result.output.twist.angular_rps, -0.4, 1e-9);
}

TEST(PurePursuit, MinimumSpeedFloorAppliesAndAngularRateIsClamped) {
  FollowParameters parameters;
  parameters.v_min_mps = 0.55;  // above the curvature limit 0.5 for kappa=-0.8
  FollowLayer layer{parameters};
  layer.tryAcceptPath(1, 1, straightPath(20.0, 0.25));
  const FollowResult result = layer.compute(Pose2D{0.0, 0.5, 0.0}, freshInputs());
  EXPECT_NEAR(result.output.twist.linear_mps, 0.55, 1e-9);
  EXPECT_NEAR(result.output.twist.angular_rps, -0.4, 1e-9);  // 0.55*-0.8 = -0.44 clamped
}

TEST(NullAvoidLayer, NeverAsserts) {
  NullAvoidLayer layer;
  const std::vector<Point2D> points = straightPath(5.0);
  EXPECT_FALSE(layer.compute(AvoidContext{Pose2D{}, points, 0, true}).is_asserted);
}

TEST(FollowLayer, OneControlCycleIsFast) {
  FollowLayer layer{FollowParameters{}};
  layer.tryAcceptPath(1, 1, straightPath(200.0));
  NullAvoidLayer avoid_layer;
  constexpr int kIterations = 1000;
  const auto start = std::chrono::steady_clock::now();
  for (int iteration = 0; iteration < kIterations; ++iteration) {
    const FollowResult follow = layer.compute(Pose2D{1.0, 0.2, 0.0}, freshInputs());
    ArbitrationInput input;
    input.follow = follow.output;
    input.avoid = avoid_layer.compute(
        AvoidContext{Pose2D{}, layer.pathPoints(), follow.closest_index, true});
    input.is_pose_fresh = true;
    arbitrate(input);
  }
  const double per_cycle_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count() /
      kIterations;
  std::printf("per cycle: %.4f ms\n", per_cycle_ms);
  EXPECT_LT(per_cycle_ms, 10.0);  // CI threshold; spec target is 2 ms incl. avoid layer (PR4)
}

TEST(FollowLayer, HeadingAlignmentHasHysteresisAndStaleStops) {
  FollowLayer layer{FollowParameters{}};
  layer.tryAcceptPath(1, 1, straightPath(20.0));
  EXPECT_DOUBLE_EQ(layer.compute(Pose2D{0, 0, 1.3}, freshInputs()).output.twist.linear_mps, 0.0);
  EXPECT_DOUBLE_EQ(layer.compute(Pose2D{0, 0, 1.1}, freshInputs()).output.twist.linear_mps, 0.0);
  EXPECT_GT(layer.compute(Pose2D{0, 0, 0.9}, freshInputs()).output.twist.linear_mps, 0.0);
  const auto stale = layer.compute(Pose2D{0, 0, 3.0}, FollowInputs{});
  EXPECT_EQ(stale.output.reason, StopReason::kObstacleStale);
  EXPECT_DOUBLE_EQ(stale.output.twist.angular_rps, 0.0);
}

TEST(FollowLayer, EmptyPausePathStopsAnActiveRotation) {
  FollowLayer layer{FollowParameters{}};
  layer.tryAcceptPath(1, 1, straightPath(20.0));
  ASSERT_NE(layer.compute(Pose2D{0, 0, 3.0}, freshInputs()).output.twist.angular_rps, 0.0);
  ASSERT_TRUE(layer.tryAcceptPath(1, 2, {}));
  const auto stopped = layer.compute(Pose2D{0, 0, 3.0}, freshInputs());
  EXPECT_EQ(stopped.output.reason, StopReason::kNoPath);
  EXPECT_DOUBLE_EQ(stopped.output.twist.angular_rps, 0.0);
}

TEST(FollowLayer, CoincidentLookaheadDoesNotClaimPathEnd) {
  FollowParameters parameters;
  parameters.lookahead_m = 2.0;
  FollowLayer layer{parameters};
  ASSERT_TRUE(layer.tryAcceptPath(1, 1, {{0.0, 0.0}, {1.0, 0.0}, {0.0, 0.0}, {2.0, 0.0}}));
  const auto result = layer.compute(Pose2D{0.0, 0.0, 0.0}, freshInputs());
  EXPECT_GT(result.remaining_distance_m, parameters.goal_tolerance_m);
  EXPECT_EQ(result.output.reason, StopReason::kBlocked);
}

// ---------------------------------------------------------------------------
// Nearest point search with the heading condition (Issue #113, section 3.1).
// ---------------------------------------------------------------------------
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr std::size_t kTurnaroundIndex = 50;  // (10, 0) of outAndBackPath
constexpr std::size_t kPassIndexMargin = 5;   // default pass_index_margin of lightnav_mission

// Outbound (0,0) -> (10,0) and back, sampled every 0.2 m (indices 0..100). The return leg is
// shifted sideways by return_leg_offset_m, as a taught path never retraces itself exactly.
std::vector<Point2D> outAndBackPath(double return_leg_offset_m) {
  std::vector<Point2D> points;
  for (int step = 0; step <= 50; ++step) {
    points.push_back(Point2D{0.2 * step, 0.0});
  }
  for (int step = 49; step >= 0; --step) {
    points.push_back(Point2D{0.2 * step, return_leg_offset_m});
  }
  return points;
}

// Drives the vehicle along the outbound leg with heading 0 (0.05 m per cycle) and records the
// closest index of every cycle. The lateral position cycles through values on both sides of the
// path, so the return leg is nearer than the outbound leg in some cycles.
std::vector<std::size_t> driveOutboundAndCollectIndices(FollowLayer& layer, double from_x_m,
                                                        double to_x_m) {
  const double lateral_positions_m[] = {0.0, 0.05, -0.03};
  std::vector<std::size_t> indices;
  int cycle = 0;
  for (double x_m = from_x_m; x_m <= to_x_m + 1e-9; x_m += 0.05, ++cycle) {
    const double y_m = lateral_positions_m[cycle % 3];
    indices.push_back(layer.compute(Pose2D{x_m, y_m, 0.0}, freshInputs()).closest_index);
  }
  return indices;
}

}  // namespace

// A-1 / A-3: the reproduction of 2026-12-02. Facing away from the return leg, the nearest point
// must not jump over the turnaround, and mission's has_passed must not become true.
TEST(NearestPointHeading, OutboundVehicleDoesNotJumpToReturnLeg) {
  FollowLayer layer{FollowParameters{}};
  layer.tryAcceptPath(1, 1, outAndBackPath(0.06));
  const auto indices = driveOutboundAndCollectIndices(layer, 0.0, 9.8);
  ASSERT_FALSE(indices.empty());
  // A-3 (index <= turnaround + pass_index_margin, so has_passed stays false) follows from this.
  for (const std::size_t index : indices) {
    EXPECT_LE(index, kTurnaroundIndex);
  }
  EXPECT_GE(indices.back(), 47u);  // the index still follows the vehicle along the outbound leg
}

// The same scene with legs that overlap exactly (the literal form of the issue).
TEST(NearestPointHeading, OutboundVehicleOnExactlyOverlappingLegsDoesNotJump) {
  FollowLayer layer{FollowParameters{}};
  layer.tryAcceptPath(1, 1, outAndBackPath(0.0));
  for (const std::size_t index : driveOutboundAndCollectIndices(layer, 0.0, 9.8)) {
    EXPECT_LE(index, kTurnaroundIndex);
  }
}

// A-2: after turning around (heading pi) the index moves on to the return leg.
TEST(NearestPointHeading, IndexAdvancesToReturnLegAfterTurningAround) {
  FollowLayer layer{FollowParameters{}};
  layer.tryAcceptPath(1, 1, outAndBackPath(0.06));
  driveOutboundAndCollectIndices(layer, 0.0, 9.8);
  std::size_t index = 0;
  for (double x_m = 9.5; x_m >= 9.0 - 1e-9; x_m -= 0.05) {
    index = layer.compute(Pose2D{x_m, 0.05, kPi}, freshInputs()).closest_index;
    EXPECT_GT(index, kTurnaroundIndex);
  }
  // x = 9.0 on the return leg is index 55.
  EXPECT_GE(index, 54u);
  EXPECT_LE(index, 56u);
}

// A-4: a limit above pi disables the filter, which restores the previous behaviour (the index jumps).
TEST(NearestPointHeading, LimitAbovePiRestoresPreviousBehavior) {
  FollowParameters parameters;
  parameters.nearest_max_heading_difference_rad = 3.15;
  FollowLayer layer{parameters};
  layer.tryAcceptPath(1, 1, outAndBackPath(0.06));
  const auto indices = driveOutboundAndCollectIndices(layer, 0.0, 9.8);
  EXPECT_GT(*std::max_element(indices.begin(), indices.end()), kTurnaroundIndex + kPassIndexMargin);
}

// A-5: a path whose first segment points straight behind the vehicle (just after a replan).
// The index stays at 0 and the vehicle rotates in place.
TEST(NearestPointHeading, PathStartingBehindVehicleKeepsIndexZeroAndRotates) {
  for (const double vehicle_x_m : {0.0, -0.5}) {
    SCOPED_TRACE(vehicle_x_m);
    FollowLayer layer{FollowParameters{}};
    std::vector<Point2D> backward_path;
    for (int step = 0; step <= 25; ++step) {
      backward_path.push_back(Point2D{-0.2 * step, 0.0});
    }
    layer.tryAcceptPath(1, 1, backward_path);
    const FollowResult result = layer.compute(Pose2D{vehicle_x_m, 0.0, 0.0}, freshInputs());
    EXPECT_EQ(result.closest_index, 0u);
    ASSERT_TRUE(result.output.is_asserted);
    EXPECT_DOUBLE_EQ(result.output.twist.linear_mps, 0.0);
    EXPECT_DOUBLE_EQ(std::fabs(result.output.twist.angular_rps),
                     FollowParameters{}.w_rotate_rps);
  }
}

// Once the vehicle has rotated to face the path, the excluded points become candidates again.
TEST(NearestPointHeading, IndexAdvancesAfterRotatingToFacePath) {
  FollowLayer layer{FollowParameters{}};
  std::vector<Point2D> backward_path;
  for (int step = 0; step <= 25; ++step) {
    backward_path.push_back(Point2D{-0.2 * step, 0.0});
  }
  layer.tryAcceptPath(1, 1, backward_path);
  EXPECT_EQ(layer.compute(Pose2D{-0.6, 0.0, 0.0}, freshInputs()).closest_index, 0u);
  // x = -0.6 on the path is index 3.
  EXPECT_EQ(layer.compute(Pose2D{-0.6, 0.0, kPi}, freshInputs()).closest_index, 3u);
}

// A single right-angle corner must not be excluded (the vehicle follows it with its heading
// changing by pi/2, below the 2.0 rad default).
TEST(NearestPointHeading, SingleRightAngleCornerIsNotExcluded) {
  FollowLayer layer{FollowParameters{}};
  std::vector<Point2D> corner_path;
  for (int step = 0; step <= 25; ++step) {
    corner_path.push_back(Point2D{0.2 * step, 0.0});
  }
  for (int step = 1; step <= 25; ++step) {
    corner_path.push_back(Point2D{5.0, 0.2 * step});
  }
  layer.tryAcceptPath(1, 1, corner_path);
  std::size_t index = 0;
  for (double x_m = 0.0; x_m <= 5.0 + 1e-9; x_m += 0.05) {
    index = layer.compute(Pose2D{x_m, 0.0, 0.0}, freshInputs()).closest_index;
  }
  EXPECT_EQ(index, 25u);  // the corner point itself is reachable while still facing +x
  for (double y_m = 0.05; y_m <= 5.0 + 1e-9; y_m += 0.05) {
    index = layer.compute(Pose2D{5.0, y_m, kPi / 2.0}, freshInputs()).closest_index;
  }
  EXPECT_EQ(index, 50u);
}

// A duplicated point at the turnaround gets the heading of the next real segment, not atan2(0, 0).
TEST(NearestPointHeading, DuplicatedPointUsesHeadingOfNextRealSegment) {
  FollowLayer layer{FollowParameters{}};
  ASSERT_TRUE(layer.tryAcceptPath(1, 1, {{0.0, 0.0}, {1.0, 0.0}, {1.0, 0.0}, {0.0, 0.0}}));
  const FollowResult result = layer.compute(Pose2D{1.0, 0.0, 0.0}, freshInputs());
  EXPECT_EQ(result.closest_index, 0u);
  EXPECT_NEAR(result.path_deviation_m, 1.0, 1e-9);
}

// A path without any real segment has no heading: the filter must not exclude its points.
TEST(NearestPointHeading, PathWithoutRealSegmentIsNotFiltered) {
  FollowLayer layer{FollowParameters{}};
  ASSERT_TRUE(layer.tryAcceptPath(1, 1, {{0.0, 0.0}, {0.0, 0.0}, {0.0, 0.0}}));
  EXPECT_NEAR(layer.compute(Pose2D{0.0, 0.0, kPi}, freshInputs()).path_deviation_m, 0.0, 1e-9);
}

namespace {

constexpr double kYawStepRad = 0.05;
constexpr double kNearestHeadingLimitRad = 2.0;  // the default of FollowParameters

// Facing yaw above this (pi - limit), the return leg (direction pi) becomes a candidate.
constexpr double kReturnLegVisibleYawRad = kPi - kNearestHeadingLimitRad;

// Index after driving the outbound leg with heading 0 and y = 0 up to x_m.
std::size_t driveOutboundStraightTo(FollowLayer& layer, double x_m) {
  std::size_t index = 0;
  for (double position_m = 0.0; position_m <= x_m + 1e-9; position_m += 0.05) {
    index = layer.compute(Pose2D{position_m, 0.0, 0.0}, freshInputs()).closest_index;
  }
  return index;
}

}  // namespace

// M2: turning around at the end of the outbound leg. The index stops at 49 (the turnaround point
// 50 faces pi), does not move while the vehicle still faces the outbound direction, never goes
// back while it rotates, and reaches the return leg once the vehicle drives back facing pi.
TEST(NearestPointHeading, TurnAroundByRotatingInPlaceMovesToReturnLeg) {
  FollowLayer layer{FollowParameters{}};
  layer.tryAcceptPath(1, 1, outAndBackPath(0.06));
  ASSERT_EQ(driveOutboundStraightTo(layer, 9.8), 49u);

  std::size_t previous_index = 49;
  for (double yaw_rad = kYawStepRad; yaw_rad <= kPi + 1e-9; yaw_rad += kYawStepRad) {
    SCOPED_TRACE(yaw_rad);
    const std::size_t index = layer.compute(Pose2D{9.8, 0.0, yaw_rad}, freshInputs()).closest_index;
    EXPECT_GE(index, previous_index);
    if (yaw_rad < kReturnLegVisibleYawRad) {
      EXPECT_EQ(index, 49u);
    }
    previous_index = index;
  }

  std::size_t index = previous_index;
  for (double x_m = 9.75; x_m >= 9.0 - 1e-9; x_m -= 0.05) {
    const std::size_t next_index = layer.compute(Pose2D{x_m, 0.05, kPi}, freshInputs()).closest_index;
    EXPECT_GE(next_index, index);
    index = next_index;
  }
  EXPECT_GT(index, kTurnaroundIndex);
  EXPECT_GE(index, 54u);  // x = 9.0 on the return leg is index 55
  EXPECT_LE(index, 56u);
}

// M1: the limit of the protection. Once the heading of a vehicle on the outbound leg swings beyond
// pi - 2.0 (about 65 degrees) away from the outbound direction, the return leg (direction pi)
// becomes a candidate again and the index can jump to it. Only the heading is checked, not which
// leg is nearer, so a vehicle that is nearer to the return leg then jumps (an avoidance arc, a
// STUCK rotation or a yaw jump of the pose can cause such a swing within 2.5 m of the turnaround).
TEST(NearestPointHeading, ProtectionEndsWhenHeadingSwingsBeyondPiMinusLimit) {
  FollowLayer layer{FollowParameters{}};
  layer.tryAcceptPath(1, 1, outAndBackPath(0.06));
  ASSERT_EQ(driveOutboundStraightTo(layer, 9.0), 45u);

  double first_jump_yaw_rad = -1.0;
  for (double yaw_rad = 0.0; yaw_rad <= kPi + 1e-9; yaw_rad += kYawStepRad) {
    // Nearer to the return leg (y = 0.05 against 0.06 offset) than to the outbound leg.
    const std::size_t index = layer.compute(Pose2D{9.0, 0.05, yaw_rad}, freshInputs()).closest_index;
    if (yaw_rad < kReturnLegVisibleYawRad) {
      EXPECT_EQ(index, 45u) << "yaw " << yaw_rad;
    }
    if (first_jump_yaw_rad < 0.0 && index > kTurnaroundIndex) {
      first_jump_yaw_rad = yaw_rad;
    }
  }
  EXPECT_GE(first_jump_yaw_rad, kReturnLegVisibleYawRad);
  EXPECT_LT(first_jump_yaw_rad, kReturnLegVisibleYawRad + kYawStepRad + 1e-9);
}
