#include <gtest/gtest.h>

#include <cmath>
#include <optional>

#include "lightnav_controller/align_layer.hpp"

using lightnav_controller::AlignInputs;
using lightnav_controller::AlignParameters;
using lightnav_controller::HeadingAlignLayer;
using lightnav_controller::LayerOutput;
using lightnav_controller::StopReason;

namespace {

constexpr double kPi = 3.14159265358979323846;

AlignInputs freshInputs() {
  AlignInputs inputs;
  inputs.is_obstacle_status_fresh = true;
  return inputs;
}

AlignParameters defaultParameters() {
  AlignParameters parameters;
  parameters.w_max_rps = 0.4;
  parameters.w_rotate_rps = 0.3;
  parameters.heading_tolerance_rad = 0.1;
  return parameters;
}

}  // namespace

TEST(HeadingAlignLayer, IsInactiveUntilStarted) {
  HeadingAlignLayer layer(defaultParameters());
  EXPECT_FALSE(layer.isActive());
  layer.start(0.5);
  EXPECT_TRUE(layer.isActive());
  layer.clear();
  EXPECT_FALSE(layer.isActive());
}

TEST(HeadingAlignLayer, TurnsLeftWhenTargetIsCounterClockwise) {
  HeadingAlignLayer layer(defaultParameters());
  layer.start(1.0);
  const LayerOutput output = layer.compute(0.0, freshInputs());
  EXPECT_TRUE(output.is_asserted);
  EXPECT_EQ(output.reason, StopReason::kOk);
  EXPECT_GT(output.twist.angular_rps, 0.0);
}

TEST(HeadingAlignLayer, TurnsRightWhenTargetIsClockwise) {
  HeadingAlignLayer layer(defaultParameters());
  layer.start(-1.0);
  const LayerOutput output = layer.compute(0.0, freshInputs());
  EXPECT_TRUE(output.is_asserted);
  EXPECT_LT(output.twist.angular_rps, 0.0);
}

TEST(HeadingAlignLayer, TakesTheShortWayAcrossThePiBoundary) {
  HeadingAlignLayer layer(defaultParameters());
  // Vehicle at +170 deg, target at -170 deg: the short way is +20 deg (left), not -340 deg.
  layer.start(-170.0 * kPi / 180.0);
  const LayerOutput output = layer.compute(170.0 * kPi / 180.0, freshInputs());
  EXPECT_TRUE(output.is_asserted);
  EXPECT_GT(output.twist.angular_rps, 0.0);
}

TEST(HeadingAlignLayer, TakesTheShortWayAcrossThePiBoundaryClockwise) {
  HeadingAlignLayer layer(defaultParameters());
  layer.start(170.0 * kPi / 180.0);
  const LayerOutput output = layer.compute(-170.0 * kPi / 180.0, freshInputs());
  EXPECT_LT(output.twist.angular_rps, 0.0);
}

TEST(HeadingAlignLayer, ExactlyOppositeTurnsLeftEveryTime) {
  HeadingAlignLayer layer(defaultParameters());
  layer.start(kPi);
  for (int repeat = 0; repeat < 3; ++repeat) {
    const LayerOutput output = layer.compute(0.0, freshInputs());
    EXPECT_GT(output.twist.angular_rps, 0.0);
  }
}

TEST(HeadingAlignLayer, NeverCommandsTranslation) {
  HeadingAlignLayer layer(defaultParameters());
  layer.start(2.0);
  EXPECT_EQ(layer.compute(0.0, freshInputs()).twist.linear_mps, 0.0);
  EXPECT_EQ(layer.compute(1.0, freshInputs()).twist.linear_mps, 0.0);
}

TEST(HeadingAlignLayer, TurnsAtRotateSpeedWhenBelowWMax) {
  HeadingAlignLayer layer(defaultParameters());
  layer.start(1.0);
  EXPECT_DOUBLE_EQ(layer.compute(0.0, freshInputs()).twist.angular_rps, 0.3);
}

TEST(HeadingAlignLayer, CapsTheTurnSpeedAtWMax) {
  AlignParameters parameters = defaultParameters();
  parameters.w_rotate_rps = 0.9;
  parameters.w_max_rps = 0.4;
  HeadingAlignLayer layer(parameters);
  layer.start(1.0);
  EXPECT_DOUBLE_EQ(layer.compute(0.0, freshInputs()).twist.angular_rps, 0.4);
  layer.start(-1.0);
  EXPECT_DOUBLE_EQ(layer.compute(0.0, freshInputs()).twist.angular_rps, -0.4);
}

TEST(HeadingAlignLayer, StopsAtPathEndInsideTheTolerance) {
  HeadingAlignLayer layer(defaultParameters());
  layer.start(1.0);
  const LayerOutput output = layer.compute(1.0 - 0.05, freshInputs());
  EXPECT_FALSE(output.is_asserted);
  EXPECT_EQ(output.reason, StopReason::kAtPathEnd);
  EXPECT_EQ(output.twist.linear_mps, 0.0);
  EXPECT_EQ(output.twist.angular_rps, 0.0);
}

TEST(HeadingAlignLayer, ToleranceIsMeasuredAcrossThePiBoundary) {
  HeadingAlignLayer layer(defaultParameters());
  layer.start(kPi - 0.03);
  const LayerOutput output = layer.compute(-kPi + 0.03, freshInputs());  // 0.06 rad apart
  EXPECT_EQ(output.reason, StopReason::kAtPathEnd);
}

TEST(HeadingAlignLayer, KeepsTurningJustOutsideTheTolerance) {
  HeadingAlignLayer layer(defaultParameters());
  layer.start(1.0);
  const LayerOutput output = layer.compute(1.0 - 0.2, freshInputs());
  EXPECT_TRUE(output.is_asserted);
}

TEST(HeadingAlignLayer, StaysAtPathEndAfterReachingTheHeadingEvenIfItDrifts) {
  HeadingAlignLayer layer(defaultParameters());
  layer.start(1.0);
  ASSERT_EQ(layer.compute(1.0, freshInputs()).reason, StopReason::kAtPathEnd);
  // A pose jitter pushes the heading out of tolerance: no new turn starts for the same path.
  const LayerOutput output = layer.compute(1.0 - 0.3, freshInputs());
  EXPECT_FALSE(output.is_asserted);
  EXPECT_EQ(output.reason, StopReason::kAtPathEnd);
}

TEST(HeadingAlignLayer, AlignsAgainAfterANewStart) {
  HeadingAlignLayer layer(defaultParameters());
  layer.start(1.0);
  ASSERT_EQ(layer.compute(1.0, freshInputs()).reason, StopReason::kAtPathEnd);
  layer.start(-1.0);
  EXPECT_TRUE(layer.compute(1.0, freshInputs()).is_asserted);
}

TEST(HeadingAlignLayer, HoldsWhenTheStopZoneIsOccupied) {
  HeadingAlignLayer layer(defaultParameters());
  layer.start(1.0);
  AlignInputs inputs = freshInputs();
  inputs.is_stop_zone_occupied = true;
  const LayerOutput output = layer.compute(0.0, inputs);
  EXPECT_FALSE(output.is_asserted);
  EXPECT_EQ(output.reason, StopReason::kBlocked);
  EXPECT_EQ(output.twist.angular_rps, 0.0);
}

TEST(HeadingAlignLayer, ResumesTurningWhenTheStopZoneClears) {
  HeadingAlignLayer layer(defaultParameters());
  layer.start(1.0);
  AlignInputs blocked = freshInputs();
  blocked.is_stop_zone_occupied = true;
  ASSERT_FALSE(layer.compute(0.0, blocked).is_asserted);
  EXPECT_TRUE(layer.compute(0.0, freshInputs()).is_asserted);
}

TEST(HeadingAlignLayer, StopsWhenObstacleStatusIsStale) {
  HeadingAlignLayer layer(defaultParameters());
  layer.start(1.0);
  AlignInputs inputs;
  inputs.is_obstacle_status_fresh = false;
  const LayerOutput output = layer.compute(0.0, inputs);
  EXPECT_FALSE(output.is_asserted);
  EXPECT_EQ(output.reason, StopReason::kObstacleStale);
}

TEST(HeadingAlignLayer, InvalidTargetNeverTurnsAndReportsNoPath) {
  HeadingAlignLayer layer(defaultParameters());
  layer.start(std::nullopt);
  EXPECT_TRUE(layer.isActive());
  const LayerOutput output = layer.compute(0.0, freshInputs());
  EXPECT_FALSE(output.is_asserted);
  EXPECT_EQ(output.reason, StopReason::kNoPath);
}

TEST(HeadingAlignLayer, NonFiniteYawNeverTurns) {
  HeadingAlignLayer layer(defaultParameters());
  layer.start(1.0);
  const LayerOutput output = layer.compute(std::nan(""), freshInputs());
  EXPECT_FALSE(output.is_asserted);
  EXPECT_EQ(output.twist.angular_rps, 0.0);
}

TEST(HeadingAlignLayer, NewParametersApplyToTheNextCompute) {
  HeadingAlignLayer layer(defaultParameters());
  layer.start(1.0);
  AlignParameters slower = defaultParameters();
  slower.w_max_rps = 0.1;
  layer.updateParameters(slower);
  EXPECT_DOUBLE_EQ(layer.compute(0.0, freshInputs()).twist.angular_rps, 0.1);
}
