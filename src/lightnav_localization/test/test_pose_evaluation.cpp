// Issue #140: the ROS-free part of ~/evaluate_initial_pose (map crop, start height, local refinement).

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "lightnav_localization/pose_evaluation.hpp"
#include "synthetic_world.hpp"

using namespace lightnav_localization;
using namespace lightnav_localization::testing;

namespace {

const Eigen::Vector3d kTruthPosition(6.0, 0.0, kSensorHeightM);
constexpr double kTruthYaw = 0.7;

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

class PoseEvaluationTest : public ::testing::Test {
 protected:
  PoseEvaluationTest()
      : world_({Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(30.0, 0.0)}, true),
        map_(world_.sample_map(0.2)),
        scan_(make_scan(world_, kTruthPosition, kTruthYaw)) {}

  PoseEvaluationResult evaluate(const PoseCandidate& candidate) const {
    const PoseEvaluationMapCrop crop =
        crop_map_for_pose_evaluation(map_, Eigen::Vector2d(candidate.x, candidate.y), true);
    const PreparedTarget target(crop.target_points, parameters_.matcher);
    const std::optional<double> height =
        estimate_candidate_base_height(crop.height_points, Eigen::Vector2d(candidate.x, candidate.y), scan_);
    EXPECT_TRUE(height.has_value());
    return evaluate_pose_candidate(target, scan_, candidate, height.value_or(0.0), parameters_);
  }

  SyntheticWorld world_;
  PointList map_;
  PointList scan_;
  PoseEvaluationParameters parameters_;
};

}  // namespace

TEST_F(PoseEvaluationTest, StartHeightIsTheMapGroundMinusTheScanGround) {
  const PoseEvaluationMapCrop crop =
      crop_map_for_pose_evaluation(map_, kTruthPosition.head<2>(), false);
  EXPECT_TRUE(crop.target_points.empty());
  ASSERT_FALSE(crop.height_points.empty());
  const std::optional<double> height =
      estimate_candidate_base_height(crop.height_points, kTruthPosition.head<2>(), scan_);
  ASSERT_TRUE(height.has_value());
  // The base of the synthetic world is the sensor, 1 m above the floor at z = 0.
  EXPECT_NEAR(*height, kSensorHeightM, 0.3);
}

TEST_F(PoseEvaluationTest, StartHeightIsTheMapGroundWithoutScanPointsNearTheBase) {
  const PoseEvaluationMapCrop crop =
      crop_map_for_pose_evaluation(map_, kTruthPosition.head<2>(), false);
  const std::optional<double> height =
      estimate_candidate_base_height(crop.height_points, kTruthPosition.head<2>(), PointList{});
  ASSERT_TRUE(height.has_value());
  EXPECT_NEAR(*height, 0.0, 0.05);
}

TEST_F(PoseEvaluationTest, NoStartHeightWithoutMapPointsNearTheCandidate) {
  const Eigen::Vector2d far_away(500.0, 500.0);
  const PoseEvaluationMapCrop crop = crop_map_for_pose_evaluation(map_, far_away, true);
  EXPECT_TRUE(crop.height_points.empty());
  EXPECT_TRUE(crop.target_points.empty());
  EXPECT_FALSE(estimate_candidate_base_height(crop.height_points, far_away, scan_).has_value());
}

TEST_F(PoseEvaluationTest, CandidateNearTheTruthWouldTrackAndRefinesBackToIt) {
  const double offset_x = 0.3;
  const double offset_y = -0.2;
  const double offset_yaw = 0.05;
  const PoseEvaluationResult result =
      evaluate({kTruthPosition.x() + offset_x, kTruthPosition.y() + offset_y, kTruthYaw + offset_yaw});
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_TRUE(result.is_converged);
  EXPECT_TRUE(result.would_track) << result.message;
  EXPECT_GE(result.inlier_ratio, parameters_.matcher.inlier_ratio_min);
  EXPECT_NEAR(result.refined_dx_m, -offset_x, 0.1);
  EXPECT_NEAR(result.refined_dy_m, -offset_y, 0.1);
  EXPECT_NEAR(result.refined_dyaw_rad, -offset_yaw, 0.02);
}

TEST_F(PoseEvaluationTest, CandidateFacingTheWrongWayWouldNotTrack) {
  const PoseEvaluationResult result =
      evaluate({kTruthPosition.x(), kTruthPosition.y(), kTruthYaw + 0.5 * M_PI});
  // Evaluated (success) but bad: success = false is reserved for "could not evaluate".
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_FALSE(result.would_track);
  EXPECT_LT(result.inlier_ratio, parameters_.matcher.inlier_ratio_min);
}

TEST_F(PoseEvaluationTest, YawDifferenceIsWrappedToPlusMinusPi) {
  // The same pose asked with yaw + 2 pi: the difference must not come back as about -2 pi.
  const PoseEvaluationResult result =
      evaluate({kTruthPosition.x(), kTruthPosition.y(), kTruthYaw + 2.0 * M_PI});
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_TRUE(result.would_track);
  EXPECT_LE(std::abs(result.refined_dyaw_rad), M_PI);
  EXPECT_NEAR(result.refined_dyaw_rad, 0.0, 0.02);
}

TEST_F(PoseEvaluationTest, InvalidTargetCannotBeEvaluated) {
  const PoseEvaluationResult result = evaluate_pose_candidate(
      PreparedTarget(), scan_, {kTruthPosition.x(), kTruthPosition.y(), kTruthYaw}, kSensorHeightM, parameters_);
  EXPECT_FALSE(result.success);
  EXPECT_FALSE(result.message.empty());
}

TEST_F(PoseEvaluationTest, TooFewScanPointsCannotBeEvaluated) {
  const PoseEvaluationMapCrop crop = crop_map_for_pose_evaluation(map_, kTruthPosition.head<2>(), true);
  const PreparedTarget target(crop.target_points, parameters_.matcher);
  const PointList few_points(3, Eigen::Vector3f(1.0F, 0.0F, 0.0F));
  const PoseEvaluationResult result = evaluate_pose_candidate(
      target, few_points, {kTruthPosition.x(), kTruthPosition.y(), kTruthYaw}, kSensorHeightM, parameters_);
  EXPECT_FALSE(result.success);
}
