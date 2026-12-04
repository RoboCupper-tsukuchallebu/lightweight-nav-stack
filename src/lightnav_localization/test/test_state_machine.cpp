#include <gtest/gtest.h>

#include "lightnav_localization/state_machine.hpp"

using namespace lightnav_localization;

namespace {
StateInputs fresh_inputs(double now_sec) {
  StateInputs inputs;
  inputs.now_sec = now_sec;
  inputs.last_wheel_sec = now_sec;
  inputs.last_scan_sec = now_sec;
  return inputs;
}

StateMachineParameters latching_parameters() {
  StateMachineParameters parameters;
  parameters.lost_recovery_enabled = false;
  return parameters;
}
}  // namespace

TEST(StateMachine, FallsFromTrackingToLostAndStaysLostWhenRecoveryIsDisabled) {
  StateMachine machine(latching_parameters());
  EXPECT_EQ(machine.update(fresh_inputs(0.0)), LocalizationState::kInitializing);
  machine.start_tracking();

  StateInputs inputs = fresh_inputs(10.0);
  inputs.last_map_match_sec = 9.0;
  EXPECT_EQ(machine.update(inputs), LocalizationState::kTracking);

  inputs = fresh_inputs(20.0);  // map match 11 s ago, GPS fresh
  inputs.last_map_match_sec = 9.0;
  inputs.last_gps_sec = 19.5;
  EXPECT_EQ(machine.update(inputs), LocalizationState::kGpsOnly);

  inputs = fresh_inputs(30.0);
  inputs.last_map_match_sec = 9.0;
  inputs.last_gps_sec = 19.5;
  inputs.odom_only_distance_m = 10.0;
  EXPECT_EQ(machine.update(inputs), LocalizationState::kOdomOnly);
  EXPECT_TRUE(machine.should_publish_odom());

  inputs.odom_only_distance_m = 50.1;
  EXPECT_EQ(machine.update(inputs), LocalizationState::kLost);
  EXPECT_FALSE(machine.should_publish_odom());

  inputs.last_map_match_sec = 30.0;  // fresh data does not leave LOST by itself
  EXPECT_EQ(machine.update(inputs), LocalizationState::kLost);
  machine.reset();
  EXPECT_EQ(machine.state(), LocalizationState::kInitializing);
}

TEST(StateMachine, LostOnLargePositionStd) {
  StateMachine machine(StateMachineParameters{});
  machine.start_tracking();
  StateInputs inputs = fresh_inputs(5.0);
  inputs.position_std_m = 2.5;
  EXPECT_EQ(machine.update(inputs), LocalizationState::kLost);
}

TEST(StateMachine, StaleWheelWithholdsOdom) {
  StateMachine machine(StateMachineParameters{});
  machine.start_tracking();
  StateInputs inputs = fresh_inputs(5.0);
  inputs.last_map_match_sec = 5.0;
  inputs.last_wheel_sec = 4.7;  // 0.3 s > 0.2 s timeout
  EXPECT_EQ(machine.update(inputs), LocalizationState::kInputStale);
  EXPECT_FALSE(machine.should_publish_odom());
}

TEST(StateMachine, LargePositionStdIsLostEvenWhileTrackingOrGpsOnly) {
  for (const bool has_map : {true, false}) {
    StateMachine machine(StateMachineParameters{});
    machine.start_tracking();
    StateInputs inputs = fresh_inputs(5.0);
    (has_map ? inputs.last_map_match_sec : inputs.last_gps_sec) = 5.0;
    inputs.position_std_m = 2.5;
    EXPECT_EQ(machine.update(inputs), LocalizationState::kLost);
  }
}

TEST(StateMachine, LocalizerMayTrackUncertainMapUntilTheMatchExpires) {
  StateMachine machine(StateMachineParameters{});
  machine.start_tracking();
  StateInputs inputs = fresh_inputs(5.0);
  inputs.allow_uncertain_map_tracking = true;
  inputs.last_map_match_sec = 5.0;
  inputs.position_std_m = 3.0;
  EXPECT_EQ(machine.update(inputs), LocalizationState::kTracking);
  inputs.now_sec = inputs.last_wheel_sec = inputs.last_scan_sec = 11.0;
  EXPECT_EQ(machine.update(inputs), LocalizationState::kLost);
}

// Issue #138: LOST is no longer latched by default.
namespace {
StateInputs lost_by_odom_only_distance(double now_sec) {
  StateInputs inputs = fresh_inputs(now_sec);
  inputs.last_map_match_sec = now_sec - 20.0;
  inputs.odom_only_distance_m = 50.1;
  return inputs;
}
}  // namespace

TEST(StateMachine, RecoveryIsEnabledByDefault) {
  EXPECT_TRUE(StateMachineParameters{}.lost_recovery_enabled);
}

TEST(StateMachine, LeavesLostForTrackingWhenTheMapMatchesAgain) {
  StateMachine machine(StateMachineParameters{});
  machine.start_tracking();
  StateInputs inputs = lost_by_odom_only_distance(30.0);
  ASSERT_EQ(machine.update(inputs), LocalizationState::kLost);
  ASSERT_FALSE(machine.should_publish_odom());

  inputs = lost_by_odom_only_distance(31.0);
  inputs.last_map_match_sec = 31.0;  // a match accepted after the robot was lost
  EXPECT_EQ(machine.update(inputs), LocalizationState::kTracking);
  EXPECT_TRUE(machine.should_publish_odom());
}

TEST(StateMachine, StaysLostWhileNoMapMatchOrGpsIsAccepted) {
  StateMachine machine(StateMachineParameters{});
  machine.start_tracking();
  ASSERT_EQ(machine.update(lost_by_odom_only_distance(30.0)), LocalizationState::kLost);
  for (const double now_sec : {31.0, 40.0, 100.0}) {
    EXPECT_EQ(machine.update(lost_by_odom_only_distance(now_sec)), LocalizationState::kLost);
    EXPECT_FALSE(machine.should_publish_odom());
  }
}

TEST(StateMachine, LeavesLostForGpsOnlyOnceAGpsFixResetsTheDistance) {
  StateMachine machine(StateMachineParameters{});
  machine.start_tracking();
  ASSERT_EQ(machine.update(lost_by_odom_only_distance(30.0)), LocalizationState::kLost);

  StateInputs inputs = lost_by_odom_only_distance(31.0);
  inputs.last_gps_sec = 31.0;
  inputs.position_std_m = 2.5;  // the GPS factor has not brought the uncertainty down yet
  EXPECT_EQ(machine.update(inputs), LocalizationState::kLost);

  inputs.position_std_m = 0.5;
  inputs.odom_only_distance_m = 0.0;  // an accepted fix is an absolute observation
  EXPECT_EQ(machine.update(inputs), LocalizationState::kGpsOnly);
  EXPECT_TRUE(machine.should_publish_odom());
}

TEST(StateMachine, LeavesLostAfterALargePositionStdWhenTheMapMatches) {
  StateMachine machine(StateMachineParameters{});
  machine.start_tracking();
  StateInputs inputs = fresh_inputs(5.0);
  inputs.allow_uncertain_map_tracking = true;
  inputs.position_std_m = 3.0;
  ASSERT_EQ(machine.update(inputs), LocalizationState::kLost);
  inputs = fresh_inputs(6.0);
  inputs.allow_uncertain_map_tracking = true;
  inputs.position_std_m = 3.0;
  inputs.last_map_match_sec = 6.0;
  EXPECT_EQ(machine.update(inputs), LocalizationState::kTracking);
}

TEST(StateMachine, StaysLostAfterAMapMatchWhenRecoveryIsDisabled) {
  StateMachine machine(latching_parameters());
  machine.start_tracking();
  ASSERT_EQ(machine.update(lost_by_odom_only_distance(30.0)), LocalizationState::kLost);
  StateInputs inputs = lost_by_odom_only_distance(31.0);
  inputs.last_map_match_sec = 31.0;
  inputs.odom_only_distance_m = 0.0;
  EXPECT_EQ(machine.update(inputs), LocalizationState::kLost);
}

// Issue #146: スキャンだけが切れたとき（車輪は来ている）は INPUT_STALE にせず、ODOM_ONLY で出力を続ける。
namespace {
StateInputs scan_stopped_inputs(double now_sec) {
  StateInputs inputs = fresh_inputs(now_sec);
  inputs.last_scan_sec = now_sec - 0.6;  // 0.6 s > 0.5 s の scan_timeout_s
  return inputs;
}
}  // namespace

TEST(StateMachine, ScanOnlyTimeoutKeepsPublishingAsOdomOnly) {
  StateMachine machine(StateMachineParameters{});
  machine.start_tracking();
  StateInputs inputs = scan_stopped_inputs(5.0);
  EXPECT_EQ(machine.update(inputs), LocalizationState::kOdomOnly);
  EXPECT_TRUE(machine.should_publish_odom());
}

TEST(StateMachine, ScanOnlyTimeoutIsNotTrackingEvenWithAFreshMapMatch) {
  StateMachine machine(StateMachineParameters{});
  machine.start_tracking();
  StateInputs inputs = fresh_inputs(5.0);
  inputs.last_map_match_sec = 5.0;
  ASSERT_EQ(machine.update(inputs), LocalizationState::kTracking);

  inputs = scan_stopped_inputs(5.2);
  inputs.last_map_match_sec = 5.0;  // 照合は 0.2 s 前で、まだ tracking_window_s の中
  EXPECT_EQ(machine.update(inputs), LocalizationState::kOdomOnly);
}

TEST(StateMachine, ScanOnlyTimeoutCarriesOnAsGpsOnlyWhileTheGpsFactorIsFresh) {
  StateMachine machine(StateMachineParameters{});
  machine.start_tracking();
  StateInputs inputs = scan_stopped_inputs(5.0);
  inputs.last_gps_sec = 4.0;
  EXPECT_EQ(machine.update(inputs), LocalizationState::kGpsOnly);
  EXPECT_TRUE(machine.should_publish_odom());
}

TEST(StateMachine, ScanOnlyTimeoutKeepsTheOdomOnlyLimits) {
  StateMachine machine(StateMachineParameters{});
  machine.start_tracking();
  StateInputs inputs = scan_stopped_inputs(30.0);
  inputs.odom_only_distance_m = 50.0;
  EXPECT_EQ(machine.update(inputs), LocalizationState::kOdomOnly);
  inputs.odom_only_distance_m = 50.1;
  EXPECT_EQ(machine.update(inputs), LocalizationState::kLost);

  machine = StateMachine(StateMachineParameters{});
  machine.start_tracking();
  inputs = scan_stopped_inputs(70.0);
  inputs.odom_only_duration_s = 60.1;
  EXPECT_EQ(machine.update(inputs), LocalizationState::kLost);

  machine = StateMachine(StateMachineParameters{});
  machine.start_tracking();
  inputs = scan_stopped_inputs(5.0);
  inputs.position_std_m = 2.5;
  EXPECT_EQ(machine.update(inputs), LocalizationState::kLost);
}

TEST(StateMachine, WheelTimeoutIsInputStaleWhetherOrNotTheScansCame) {
  for (const bool is_scan_stale : {false, true}) {
    StateMachine machine(StateMachineParameters{});
    machine.start_tracking();
    StateInputs inputs = fresh_inputs(5.0);
    inputs.last_wheel_sec = 4.7;  // 0.3 s > 0.2 s の wheel_timeout_s
    if (is_scan_stale) inputs.last_scan_sec = 4.0;
    EXPECT_EQ(machine.update(inputs), LocalizationState::kInputStale);
    EXPECT_FALSE(machine.should_publish_odom());
  }
}

TEST(StateMachine, ScansComingBackAfterTheTimeoutReturnsToTrackingWithTheNextMapMatch) {
  StateMachine machine(StateMachineParameters{});
  machine.start_tracking();
  ASSERT_EQ(machine.update(scan_stopped_inputs(5.0)), LocalizationState::kOdomOnly);
  StateInputs inputs = fresh_inputs(5.5);
  EXPECT_EQ(machine.update(inputs), LocalizationState::kOdomOnly);
  inputs.last_map_match_sec = 5.5;
  EXPECT_EQ(machine.update(inputs), LocalizationState::kTracking);
}

TEST(StateMachine, ScanTimeoutIsInputStaleWhenOdomOnlyOnScanLossIsOff) {
  StateMachineParameters parameters;
  parameters.is_odom_only_on_scan_loss = false;
  StateMachine machine(parameters);
  machine.start_tracking();
  EXPECT_EQ(machine.update(scan_stopped_inputs(5.0)), LocalizationState::kInputStale);
  EXPECT_FALSE(machine.should_publish_odom());
}

TEST(StateMachine, ScansAreIgnoredWhenTheyAreNotRequired) {
  StateMachine machine(StateMachineParameters{});
  machine.start_tracking();
  StateInputs inputs = fresh_inputs(5.0);
  inputs.requires_scans = false;
  inputs.last_scan_sec = 0.0;
  inputs.last_map_match_sec = 5.0;
  EXPECT_FALSE(machine.is_scan_stale(inputs));
  EXPECT_EQ(machine.update(inputs), LocalizationState::kTracking);
}
