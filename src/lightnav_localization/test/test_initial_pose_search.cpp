// Issue #141: the ROS-free initial pose search (coarse grid, then GICP of the best poses).

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <vector>

#include "lightnav_localization/initial_pose_search.hpp"
#include "synthetic_world.hpp"

using namespace lightnav_localization;
using namespace lightnav_localization::testing;
using namespace std::chrono_literals;

namespace {

// A corridor with a turn and pillars on one side only, so that no two places along it look alike.
const Eigen::Vector3d kTruthPosition(12.0, 0.3, kSensorHeightM);
constexpr double kTruthYaw = 0.3;
constexpr double kPositionToleranceM = 0.3;
constexpr double kYawToleranceRad = 0.05;
constexpr double kQuarterTurnRad = 0.5 * M_PI;

PointList make_scan(const SyntheticWorld& world, const Eigen::Vector3d& position, double yaw_rad) {
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = position;
  pose.linear() = Eigen::AngleAxisd(yaw_rad, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const std::vector<TimedPoint> timed_points =
      world.synthesize_scan([&pose](double /*time_sec*/) { return pose; }, 10.0, 0.1, true, 360, 8);
  PointList points;
  points.reserve(timed_points.size());
  for (const TimedPoint& timed_point : timed_points) points.push_back(timed_point.position);
  return points;
}

double angle_difference_rad(double left_rad, double right_rad) {
  return std::abs(std::atan2(std::sin(left_rad - right_rad), std::cos(left_rad - right_rad)));
}

class InitialPoseSearchTest : public ::testing::Test {
 protected:
  InitialPoseSearchTest()
      : world_({Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(30.0, 0.0), Eigen::Vector2d(30.0, 25.0)}, true) {
    world_.add_pillars(0.2, 0.2, 7.0, 1.5, false);
    map_ = world_.sample_map(0.2);
  }

  InitialPoseSearchResult search(const PointList& scan, const PoseCandidate& placed,
                                 std::chrono::steady_clock::time_point deadline, bool is_cancelled = false) const {
    const PoseEvaluationMapCrop crop = crop_map_for_pose_evaluation(map_, Eigen::Vector2d(placed.x, placed.y), true);
    const PreparedTarget target(crop.target_points, parameters_.evaluation.matcher);
    const std::atomic<bool> cancel_flag(is_cancelled);
    return search_initial_pose(target, crop.target_points, scan, placed, parameters_, deadline, cancel_flag);
  }

  InitialPoseSearchResult search(const PointList& scan, const PoseCandidate& placed) const {
    return search(scan, placed, std::chrono::steady_clock::now() + 60s);
  }

  void expect_truth(const InitialPoseSearchResult& result) const {
    ASSERT_TRUE(result.is_found()) << result.message << " (best inlier ratio " << result.inlier_ratio << ")";
    EXPECT_NEAR(result.pose.x, kTruthPosition.x(), kPositionToleranceM);
    EXPECT_NEAR(result.pose.y, kTruthPosition.y(), kPositionToleranceM);
    EXPECT_LT(angle_difference_rad(result.pose.yaw_rad, kTruthYaw), kYawToleranceRad);
    EXPECT_NEAR(result.height_m, kTruthPosition.z(), 0.3);
    EXPECT_GE(result.inlier_ratio, parameters_.evaluation.matcher.inlier_ratio_min);
  }

  SyntheticWorld world_;
  PointList map_;
  InitialPoseSearchParameters parameters_;
};

}  // namespace

TEST_F(InitialPoseSearchTest, FindsTheTruthFromAPoseShiftedByMetersAndTurnedByNinetyDegrees) {
  const PointList scan = make_scan(world_, kTruthPosition, kTruthYaw);
  const InitialPoseSearchResult result =
      search(scan, {kTruthPosition.x() + 3.0, kTruthPosition.y() - 1.0, kTruthYaw + kQuarterTurnRad});
  expect_truth(result);
  EXPECT_GT(result.coarse_pose_count, 1000U);
  EXPECT_GT(result.refined_pose_count, 0U);
  EXPECT_FALSE(result.is_time_limit_reached);
}

TEST_F(InitialPoseSearchTest, FindsTheTruthFromAPoseFacingTheOppositeWay) {
  const PointList scan = make_scan(world_, kTruthPosition, kTruthYaw);
  expect_truth(search(scan, {kTruthPosition.x() - 4.0, kTruthPosition.y() + 0.5, kTruthYaw + M_PI}));
}

TEST_F(InitialPoseSearchTest, FindsTheTruthAboutTheRadiusAway) {
  const PointList scan = make_scan(world_, kTruthPosition, kTruthYaw);
  expect_truth(search(scan, {kTruthPosition.x() + 9.0, kTruthPosition.y() + 0.5, 0.0}));
}

TEST_F(InitialPoseSearchTest, FindsTheTruthWhenPlacedRightOnIt) {
  const PointList scan = make_scan(world_, kTruthPosition, kTruthYaw);
  expect_truth(search(scan, {kTruthPosition.x(), kTruthPosition.y(), kTruthYaw}));
}

// A criterion that no match can reach: the search is complete, and nothing counts as a hit.
TEST_F(InitialPoseSearchTest, FindsNothingWhenNoPoseReachesTheCriterion) {
  parameters_.evaluation.matcher.inlier_ratio_min = 1.01;
  const PointList scan = make_scan(world_, kTruthPosition, kTruthYaw);
  const InitialPoseSearchResult result = search(scan, {kTruthPosition.x() + 3.0, kTruthPosition.y(), 0.0});
  EXPECT_EQ(result.outcome, InitialPoseSearchOutcome::kNotReached);
  EXPECT_FALSE(result.is_found());
  EXPECT_GT(result.refined_pose_count, 0U);
  EXPECT_GT(result.inlier_ratio, 0.3);  // the best refined pose is reported even without a hit
}

TEST_F(InitialPoseSearchTest, CannotSearchOutsideTheMap) {
  const PointList scan = make_scan(world_, kTruthPosition, kTruthYaw);
  const InitialPoseSearchResult result = search(scan, {500.0, 500.0, 0.0});
  EXPECT_EQ(result.outcome, InitialPoseSearchOutcome::kCannotSearch);
  EXPECT_FALSE(result.message.empty());
}

TEST_F(InitialPoseSearchTest, StopsAtTheDeadlineWithoutMoving) {
  const PointList scan = make_scan(world_, kTruthPosition, kTruthYaw);
  const InitialPoseSearchResult result =
      search(scan, {kTruthPosition.x() + 3.0, kTruthPosition.y(), 0.0}, std::chrono::steady_clock::now());
  EXPECT_EQ(result.outcome, InitialPoseSearchOutcome::kTimeLimit);
  EXPECT_TRUE(result.is_time_limit_reached);
  EXPECT_FALSE(result.is_found());
}

TEST_F(InitialPoseSearchTest, StopsWhenCancelled) {
  const PointList scan = make_scan(world_, kTruthPosition, kTruthYaw);
  const InitialPoseSearchResult result =
      search(scan, {kTruthPosition.x() + 3.0, kTruthPosition.y(), 0.0}, std::chrono::steady_clock::now() + 60s, true);
  EXPECT_EQ(result.outcome, InitialPoseSearchOutcome::kCancelled);
  EXPECT_FALSE(result.is_found());
  EXPECT_EQ(result.refined_pose_count, 0U);
}

TEST_F(InitialPoseSearchTest, FinishesWithinTheBudgetOfTheRobot) {
  // A guard against a search that grows out of the few seconds that the robot's CPU can afford; the limit is generous.
  const PointList scan = make_scan(world_, kTruthPosition, kTruthYaw);
  const InitialPoseSearchResult result = search(scan, {kTruthPosition.x() + 3.0, kTruthPosition.y(), 0.0});
  EXPECT_LT(result.elapsed_sec, 5.0);
}

TEST_F(InitialPoseSearchTest, CannotSearchWithTooFewScanPoints) {
  const PointList few_points(3, Eigen::Vector3f(5.0F, 0.0F, 0.5F));
  const InitialPoseSearchResult result = search(few_points, {kTruthPosition.x(), kTruthPosition.y(), 0.0});
  EXPECT_EQ(result.outcome, InitialPoseSearchOutcome::kCannotSearch);
}

TEST_F(InitialPoseSearchTest, CannotSearchWithInvalidParameters) {
  parameters_.position_step_m = 0.0;
  const PointList scan = make_scan(world_, kTruthPosition, kTruthYaw);
  EXPECT_EQ(search(scan, {kTruthPosition.x(), kTruthPosition.y(), 0.0}).outcome, InitialPoseSearchOutcome::kCannotSearch);
}

TEST_F(InitialPoseSearchTest, CannotSearchFromANonFinitePose) {
  const PointList scan = make_scan(world_, kTruthPosition, kTruthYaw);
  const InitialPoseSearchResult result =
      search_initial_pose(PreparedTarget(), map_, scan, {std::nan(""), 0.0, 0.0}, parameters_,
                          std::chrono::steady_clock::now() + 10s, std::atomic<bool>(false));
  EXPECT_EQ(result.outcome, InitialPoseSearchOutcome::kCannotSearch);
}
