// Issue #141: the ROS-free initial pose search (coarse grid, then GICP of the best poses).

#include <gtest/gtest.h>

#include <atomic>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <optional>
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

  InitialPoseSearchResult search(const PointList& scan, const PlacedPose& placed,
                                 std::chrono::steady_clock::time_point deadline, bool is_cancelled = false) const {
    const PoseEvaluationMapCrop crop = crop_map_for_pose_evaluation(map_, Eigen::Vector2d(placed.x, placed.y), true);
    const PreparedTarget target(crop.target_points, parameters_.evaluation.matcher);
    const std::atomic<bool> cancel_flag(is_cancelled);
    return search_initial_pose(target, crop.target_points, scan, placed, parameters_, deadline, cancel_flag);
  }

  InitialPoseSearchResult search(const PointList& scan, const PlacedPose& placed) const {
    return search(scan, placed, std::chrono::steady_clock::now() + 60s);
  }

  // The same with a stop check of our own (a map other than the fixture's can be given).
  InitialPoseSearchResult search_with_stop(const PointList& scan, const PlacedPose& placed, const StopCheck& should_stop,
                                           const PointList* map = nullptr) const {
    const PointList& used_map = map == nullptr ? map_ : *map;
    const PoseEvaluationMapCrop crop = crop_map_for_pose_evaluation(used_map, Eigen::Vector2d(placed.x, placed.y), true);
    const PreparedTarget target(crop.target_points, parameters_.evaluation.matcher);
    return search_initial_pose(target, crop.target_points, scan, placed, parameters_, should_stop);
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

// A straight corridor without pillars (the one of the node's tests): GICP slides a pose placed meters off and turned
// along it, to the truth or the other way. A refined placed pose that slid to the truth (a hit with fit 1.0 there) is not
// "the placed pose, placed right": the search has to start at the truth, not where it was placed (review of PR #145).
TEST(InitialPoseSearchPlainCorridor, StartsAtTheTruthWhenGicpSlidesAPlacedPoseThatWasMetersOffToTheTruth) {
  SyntheticWorld corridor({Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(30.0, 0.0)}, true);
  const PointList map = corridor.sample_map(0.2);
  const Eigen::Vector3d truth(5.0, 0.0, kSensorHeightM);
  const double truth_yaw_rad = 0.7;
  const PointList scan = make_scan(corridor, truth, truth_yaw_rad);
  struct Placement {
    double shift_x_m;
    double shift_y_m;
    double turn_rad;
  };
  const std::vector<Placement> placements = {{3.0, -1.0, kQuarterTurnRad}, {3.0, 1.0, -kQuarterTurnRad},
                                             {2.5, 0.5, 2.1},              {4.0, -1.0, 1.05},
                                             {-3.0, 0.5, kQuarterTurnRad}, {5.0, 0.0, -1.7}};
  const InitialPoseSearchParameters parameters;
  for (const Placement& placement : placements) {
    SCOPED_TRACE(::testing::Message() << "shift (" << placement.shift_x_m << ", " << placement.shift_y_m << ") turn "
                                      << placement.turn_rad);
    const PlacedPose placed{truth.x() + placement.shift_x_m, truth.y() + placement.shift_y_m, truth_yaw_rad + placement.turn_rad};
    const PoseEvaluationMapCrop crop = crop_map_for_pose_evaluation(map, Eigen::Vector2d(placed.x, placed.y), true);
    const PreparedTarget target(crop.target_points, parameters.evaluation.matcher);
    const StopCheck never_stops = []() { return SearchStop::kContinue; };
    const InitialPoseSearchResult result = search_initial_pose(target, crop.target_points, scan, placed, parameters, never_stops);
    ASSERT_TRUE(result.is_found()) << result.message << " placed pose fit " << result.placed_fit_score << ", best other "
                                   << result.best_other_fit_score;
    EXPECT_NEAR(result.pose.x, truth.x(), kPositionToleranceM);
    EXPECT_NEAR(result.pose.y, truth.y(), kPositionToleranceM);
    EXPECT_LT(angle_difference_rad(result.pose.yaw_rad, truth_yaw_rad), kYawToleranceRad);
  }
}

// A pose facing the other way, 4 m off, that GICP still takes to a place that reaches the criterion: the truth fits better
// (1.00 against 0.95 here, a corridor has few features), so it is moved to only when the margin is small enough. With the
// default margin (0.10) the placed pose stays: the decision for Issue #141 is to move only when another place clearly wins.
TEST_F(InitialPoseSearchTest, MovesFromAPlacedPoseThatIsAHitOnlyWhenTheTruthBeatsItByTheMargin) {
  const PointList scan = make_scan(world_, kTruthPosition, kTruthYaw);
  const PlacedPose placed{kTruthPosition.x() - 4.0, kTruthPosition.y() + 0.5, kTruthYaw + M_PI};

  parameters_.move_fit_margin = 0.02;
  const InitialPoseSearchResult moved = search(scan, placed);
  expect_truth(moved);
  EXPECT_TRUE(moved.is_placed_pose_hit);
  EXPECT_GT(moved.best_other_fit_score, moved.placed_fit_score + parameters_.move_fit_margin);

  parameters_.move_fit_margin = InitialPoseSearchParameters{}.move_fit_margin;
  const InitialPoseSearchResult kept = search(scan, placed);
  ASSERT_EQ(kept.outcome, InitialPoseSearchOutcome::kKeptPlaced) << kept.message;
  EXPECT_DOUBLE_EQ(kept.pose.x, placed.x);
  EXPECT_DOUBLE_EQ(kept.pose.y, placed.y);
  EXPECT_DOUBLE_EQ(kept.pose.yaw_rad, *placed.yaw_rad);
  EXPECT_LE(kept.best_other_fit_score, kept.placed_fit_score + parameters_.move_fit_margin);
}

TEST_F(InitialPoseSearchTest, FindsTheTruthAboutTheRadiusAway) {
  parameters_.move_fit_margin = 0.02;  // see above: the corridor's fit scores are close
  const PointList scan = make_scan(world_, kTruthPosition, kTruthYaw);
  expect_truth(search(scan, {kTruthPosition.x() + 9.0, kTruthPosition.y() + 0.5, 0.0}));
}

// A pose that was placed right is not moved: the outcome is "kept", and the pose is the placed one, exactly (not what GICP
// makes of it).
TEST_F(InitialPoseSearchTest, KeepsAPoseThatWasPlacedRightOnTheTruth) {
  const PointList scan = make_scan(world_, kTruthPosition, kTruthYaw);
  const PlacedPose placed{kTruthPosition.x() + 0.3, kTruthPosition.y() - 0.2, kTruthYaw + 0.05};
  const InitialPoseSearchResult result = search(scan, placed);
  ASSERT_EQ(result.outcome, InitialPoseSearchOutcome::kKeptPlaced) << result.message;
  EXPECT_FALSE(result.is_found());
  EXPECT_TRUE(result.is_placed_pose_hit);
  EXPECT_DOUBLE_EQ(result.pose.x, placed.x);
  EXPECT_DOUBLE_EQ(result.pose.y, placed.y);
  EXPECT_DOUBLE_EQ(result.pose.yaw_rad, *placed.yaw_rad);
  EXPECT_DOUBLE_EQ(result.moved_m, 0.0);
  EXPECT_GE(result.inlier_ratio, parameters_.evaluation.matcher.inlier_ratio_min);
}

// Only a position was placed: there is no placed pose to refine, and the best place of the search is the answer.
TEST_F(InitialPoseSearchTest, FindsPositionAndYawWhenOnlyAPositionIsPlaced) {
  const PointList scan = make_scan(world_, kTruthPosition, kTruthYaw);
  const InitialPoseSearchResult result = search(scan, {kTruthPosition.x() + 3.0, kTruthPosition.y() - 1.0, std::nullopt});
  expect_truth(result);
  EXPECT_FALSE(result.has_placed_yaw);
  EXPECT_FALSE(result.is_placed_pose_hit);
  EXPECT_DOUBLE_EQ(result.turned_rad, 0.0);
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

// Counts how often it is asked and stops (the time limit, or a cancellation) after `calls_before_stop` answers of "go on".
class CountingStopCheck {
 public:
  explicit CountingStopCheck(std::size_t calls_before_stop = std::numeric_limits<std::size_t>::max(),
                             SearchStop stop = SearchStop::kTimeLimit)
      : calls_before_stop_(calls_before_stop), stop_(stop) {}
  StopCheck check() {
    return [this]() {
      ++call_count_;
      return call_count_ > calls_before_stop_ ? stop_ : SearchStop::kContinue;
    };
  }
  std::size_t call_count() const { return call_count_; }

 private:
  std::size_t calls_before_stop_;
  SearchStop stop_;
  std::size_t call_count_ = 0;
};

// The search stops where the stop check says, not by the clock: during the coarse grid, between two refinements, and at the end
// (a GICP is not interrupted, so a deadline that passes during the last one still counts). Whatever was found before, the
// time limit leaves the placed pose where it is (the user's decision for Issue #141).
class InitialPoseSearchStopTest : public InitialPoseSearchTest {
 protected:
  InitialPoseSearchStopTest()
      : scan_(make_scan(world_, kTruthPosition, kTruthYaw)),
        placed_{kTruthPosition.x() + 3.0, kTruthPosition.y() - 1.0, kTruthYaw + kQuarterTurnRad} {
    CountingStopCheck never_stops;
    complete_ = search_with_stop(scan_, placed_, never_stops.check());
    total_call_count_ = never_stops.call_count();
  }

  PointList scan_;
  PlacedPose placed_;
  InitialPoseSearchResult complete_;
  std::size_t total_call_count_ = 0;
};

TEST_F(InitialPoseSearchStopTest, TheCompleteSearchFindsTheTruth) {
  expect_truth(complete_);
  EXPECT_GT(total_call_count_, complete_.coarse_pose_count / 100);  // at least one check per position of the grid
}

TEST_F(InitialPoseSearchStopTest, TimeLimitDuringTheCoarseSearchLeavesThePlacedPose) {
  constexpr std::size_t kCallsBeforeStop = 100;
  CountingStopCheck stop_in_grid(kCallsBeforeStop);
  const InitialPoseSearchResult result = search_with_stop(scan_, placed_, stop_in_grid.check());
  EXPECT_EQ(result.outcome, InitialPoseSearchOutcome::kTimeLimit);
  EXPECT_TRUE(result.is_time_limit_reached);
  EXPECT_GT(result.coarse_pose_count, 0U);
  EXPECT_LT(result.coarse_pose_count, complete_.coarse_pose_count);
  EXPECT_EQ(result.refined_pose_count, 0U);
}

TEST_F(InitialPoseSearchStopTest, TimeLimitBetweenTwoRefinementsDropsTheHitsFoundSoFar) {
  CountingStopCheck stop_before_last_refinement(total_call_count_ - 2);
  const InitialPoseSearchResult result = search_with_stop(scan_, placed_, stop_before_last_refinement.check());
  EXPECT_EQ(result.outcome, InitialPoseSearchOutcome::kTimeLimit) << result.message;
  EXPECT_TRUE(result.is_time_limit_reached);
  EXPECT_EQ(result.coarse_pose_count, complete_.coarse_pose_count);
  EXPECT_EQ(result.refined_pose_count + 1, complete_.refined_pose_count);
  EXPECT_DOUBLE_EQ(result.moved_m, 0.0);
}

TEST_F(InitialPoseSearchStopTest, TimeLimitAfterTheLastRefinementStillLeavesThePlacedPose) {
  CountingStopCheck stop_at_the_end(total_call_count_ - 1);
  const InitialPoseSearchResult result = search_with_stop(scan_, placed_, stop_at_the_end.check());
  EXPECT_EQ(result.outcome, InitialPoseSearchOutcome::kTimeLimit) << result.message;
  EXPECT_EQ(result.refined_pose_count, complete_.refined_pose_count);
  EXPECT_FALSE(result.is_found());
}

TEST_F(InitialPoseSearchStopTest, CancellationDuringTheRefinementEndsWithNoPose) {
  CountingStopCheck cancel_before_last_refinement(total_call_count_ - 2, SearchStop::kCancelled);
  const InitialPoseSearchResult result = search_with_stop(scan_, placed_, cancel_before_last_refinement.check());
  EXPECT_EQ(result.outcome, InitialPoseSearchOutcome::kCancelled) << result.message;
  EXPECT_FALSE(result.is_time_limit_reached);
  EXPECT_FALSE(result.is_found());
}

// Places that look alike: a long corridor with pillars on both sides every 4 m. A pose that was placed right (here a few
// tenths of a meter off, as a person places it) stays: the places 4 m and 8 m along look the same, and one of them may fit
// as well as the truth.
TEST(InitialPoseSearchSimilarPlaces, KeepsAPoseThatWasPlacedRightAmongPlacesThatLookAlike) {
  SyntheticWorld corridor({Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(100.0, 0.0)}, true);
  corridor.add_pillars(0.2, 0.2, 4.0, 1.5, true);
  const PointList map = corridor.sample_map(0.2);
  const Eigen::Vector3d truth(50.0, 0.1, kSensorHeightM);
  const PointList scan = make_scan(corridor, truth, 0.0);
  const PlacedPose placed{truth.x() + 0.4, truth.y() - 0.2, 0.05};

  InitialPoseSearchParameters parameters;
  const PoseEvaluationMapCrop crop = crop_map_for_pose_evaluation(map, Eigen::Vector2d(placed.x, placed.y), true);
  const PreparedTarget target(crop.target_points, parameters.evaluation.matcher);
  CountingStopCheck never_stops;
  const InitialPoseSearchResult result =
      search_initial_pose(target, crop.target_points, scan, placed, parameters, never_stops.check());

  ASSERT_EQ(result.outcome, InitialPoseSearchOutcome::kKeptPlaced) << result.message;
  EXPECT_TRUE(result.is_placed_pose_hit);
  EXPECT_DOUBLE_EQ(result.pose.x, placed.x);  // it did not jump to a place 4 m or 8 m along
  EXPECT_DOUBLE_EQ(result.pose.y, placed.y);
  // The world does have a place elsewhere that fits nearly as well (the test would show nothing without one).
  EXPECT_GT(result.best_other_fit_score, result.placed_fit_score - 0.05);
}

// One broad peak (a ridge along a corridor) must not use every slot: the other places come first.
TEST(InitialPoseSearchCandidates, TakeOnePosePerPlaceAndReachASecondPeak) {
  InitialPoseSearchParameters parameters;  // distinct_translation_m = 2 m
  std::vector<CoarsePose> poses;
  for (int index = 0; index < 20; ++index) {  // the ridge: every 0.5 m along x, the score falls slowly
    const Eigen::Vector2d position(0.5 * index, 0.0);
    poses.push_back({position, 0.0, 1.0 - 0.001 * index});
    poses.push_back({position, 0.6, 0.99 - 0.001 * index});  // the same places, another yaw
  }
  poses.push_back({Eigen::Vector2d(10.0, 5.0), 0.0, 0.5});  // a second peak, lower than everything on the ridge

  const std::vector<CoarsePose> picked = pick_refinement_candidates(poses, 6, Eigen::Vector2d::Zero(), parameters);

  ASSERT_EQ(picked.size(), 6U);
  for (std::size_t first = 0; first < picked.size(); ++first) {
    for (std::size_t second = first + 1; second < picked.size(); ++second) {
      EXPECT_GE((picked[first].position - picked[second].position).norm(), parameters.distinct_translation_m);
    }
  }
  EXPECT_TRUE(std::any_of(picked.begin(), picked.end(), [](const CoarsePose& pose) { return pose.position.y() > 4.0; }));
  EXPECT_DOUBLE_EQ(picked.front().score, 1.0);
}

TEST(InitialPoseSearchCandidates, FillWithOtherYawsOfTheSamePlacesWhenThereAreFewPlaces) {
  InitialPoseSearchParameters parameters;
  const Eigen::Vector2d position(3.0, 3.0);
  const std::vector<CoarsePose> poses = {{position, 0.0, 1.0}, {position, 0.1, 0.99}, {position, 0.6, 0.9}, {position, 3.0, 0.8}};

  const std::vector<CoarsePose> picked = pick_refinement_candidates(poses, 3, position, parameters);

  ASSERT_EQ(picked.size(), 3U);
  EXPECT_DOUBLE_EQ(picked[0].yaw_rad, 0.0);
  EXPECT_DOUBLE_EQ(picked[1].yaw_rad, 0.6);  // 0.1 is within 20 degrees of 0.0: the same peak
  EXPECT_DOUBLE_EQ(picked[2].yaw_rad, 3.0);
}

TEST(InitialPoseSearchCandidates, PreferThePoseNearerToThePlacedPositionAmongEqualScores) {
  InitialPoseSearchParameters parameters;
  const std::vector<CoarsePose> poses = {{Eigen::Vector2d(-8.0, 0.0), 0.0, 1.0}, {Eigen::Vector2d(5.0, 0.0), 0.0, 1.0},
                                         {Eigen::Vector2d(1.0, 0.0), 0.0, 1.0}};
  const std::vector<CoarsePose> picked = pick_refinement_candidates(poses, 2, Eigen::Vector2d::Zero(), parameters);
  ASSERT_EQ(picked.size(), 2U);
  EXPECT_DOUBLE_EQ(picked[0].position.x(), 1.0);
  EXPECT_DOUBLE_EQ(picked[1].position.x(), 5.0);
}

// One stray point far below the map (a mapping outlier) used to shift the levels of the occupancy grid away from the structure.
TEST_F(InitialPoseSearchTest, FindsTheTruthWithAStrayPointFarBelowTheMap) {
  PointList map_with_outlier = map_;
  map_with_outlier.emplace_back(kTruthPosition.x(), kTruthPosition.y(), -300.0F);
  map_with_outlier.emplace_back(kTruthPosition.x() + 1.0, kTruthPosition.y(), 400.0F);
  const PointList scan = make_scan(world_, kTruthPosition, kTruthYaw);
  CountingStopCheck never_stops;
  const InitialPoseSearchResult result =
      search_with_stop(scan, {kTruthPosition.x() + 3.0, kTruthPosition.y() - 1.0, kTruthYaw + kQuarterTurnRad},
                       never_stops.check(), &map_with_outlier);
  expect_truth(result);
}

TEST_F(InitialPoseSearchTest, CannotSearchWithAnInvalidMargin) {
  const PointList scan = make_scan(world_, kTruthPosition, kTruthYaw);
  parameters_.move_fit_margin = -0.1;
  EXPECT_EQ(search(scan, {kTruthPosition.x(), kTruthPosition.y(), 0.0}).outcome, InitialPoseSearchOutcome::kCannotSearch);
}

// Issue #141 decision (a'): a GNSS fix places a position without a yaw. A long corridor with pillars on one side every 4 m:
// the places 4 m and 8 m along look alike, and the pillars on one side tell the direction of travel.
class InitialPoseSearchAnchorTest : public ::testing::Test {
 protected:
  static constexpr double kPillarSpacingM = 4.0;
  static constexpr double kFixOffsetM = 0.4;      // the fix is a few tenths of a meter off the truth (RTK Fix, antenna arm included)
  static constexpr double kAnchorRadiusM = 1.0;
  // A hole in the map this wide (half length) at the truth makes the truth fit worse than the places that look like it:
  // by less than the margin (0.10) with the small hole, by more with the big one (measured with the world below).
  static constexpr double kSmallHoleHalfLengthM = 0.5;
  static constexpr double kBigHoleHalfLengthM = 1.0;

  explicit InitialPoseSearchAnchorTest(double pillar_spacing_m = kPillarSpacingM)
      : corridor_({Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(100.0, 0.0)}, true) {
    corridor_.add_pillars(0.2, 0.2, pillar_spacing_m, 1.5, false);
    map_ = corridor_.sample_map(0.2);
  }

  // The map without the points within `half_length_m` of the truth along the corridor (a place that was mapped badly
  // exactly where the robot stands).
  PointList map_with_hole_at_truth(double half_length_m) const {
    PointList map;
    for (const Eigen::Vector3f& point : map_) {
      if (std::abs(point.x() - kTruth.x()) > half_length_m) map.push_back(point);
    }
    return map;
  }

  // Searches around a fix `fix_offset_m` east of the truth; the scan is the truth's.
  InitialPoseSearchResult search(const PointList& map, double fix_offset_m, std::optional<double> anchor_radius_m,
                                 std::optional<double> placed_yaw_rad = std::nullopt) const {
    const PointList scan = make_scan(corridor_, kTruth, 0.0);
    const PlacedPose placed{kTruth.x() + fix_offset_m, kTruth.y(), placed_yaw_rad, anchor_radius_m};
    const PoseEvaluationMapCrop crop = crop_map_for_pose_evaluation(map, Eigen::Vector2d(placed.x, placed.y), true);
    const PreparedTarget target(crop.target_points, parameters_.evaluation.matcher);
    CountingStopCheck never_stops;
    return search_initial_pose(target, crop.target_points, scan, placed, parameters_, never_stops.check());
  }

  bool is_truth(const InitialPoseSearchResult& result) const {
    return std::abs(result.pose.x - kTruth.x()) < kPositionToleranceM && std::abs(result.pose.y - kTruth.y()) < kPositionToleranceM &&
           angle_difference_rad(result.pose.yaw_rad, 0.0) < kYawToleranceRad;
  }

  const Eigen::Vector3d kTruth{50.0, 0.1, kSensorHeightM};
  SyntheticWorld corridor_;
  PointList map_;
  InitialPoseSearchParameters parameters_;
};

// The review of PR #148 (H1): with the truth fitting the map a little worse than a place that looks like it, the best fit
// alone moved the start to the other place (or to the other way at the same place). The fix is within the anchor radius:
// that is the placed pose, and a place outside it has to beat it by more than the margin.
TEST_F(InitialPoseSearchAnchorTest, StaysAtTheFixWhenASimilarPlaceFitsBetterByLessThanTheMargin) {
  const PointList map = map_with_hole_at_truth(kSmallHoleHalfLengthM);
  const InitialPoseSearchResult result = search(map, kFixOffsetM, kAnchorRadiusM);

  ASSERT_TRUE(result.is_found()) << result.message;
  EXPECT_TRUE(result.is_answer_within_anchor) << result.message;
  EXPECT_TRUE(is_truth(result)) << "pose (" << result.pose.x << ", " << result.pose.y << ", " << result.pose.yaw_rad << ")";
  EXPECT_TRUE(result.is_placed_pose_hit);
  // The world discriminates: a place outside the radius does fit better, but not by more than the margin.
  EXPECT_GT(result.best_other_fit_score, result.placed_fit_score);
  EXPECT_LE(result.best_other_fit_score, result.placed_fit_score + parameters_.move_fit_margin);
}

// Without the anchor radius (the path before PR #148 was fixed) the same fix does not start at the truth: this is what makes the
// test above show something.
TEST_F(InitialPoseSearchAnchorTest, WithoutTheAnchorRadiusTheBestFitAloneDoesNotStayAtTheFix) {
  const PointList map = map_with_hole_at_truth(kSmallHoleHalfLengthM);
  const InitialPoseSearchResult result = search(map, kFixOffsetM, std::nullopt);

  ASSERT_TRUE(result.is_found()) << result.message;
  EXPECT_FALSE(is_truth(result)) << "pose (" << result.pose.x << ", " << result.pose.y << ", " << result.pose.yaw_rad << ")";
}

TEST_F(InitialPoseSearchAnchorTest, MovesToAPlaceOutsideTheRadiusThatFitsBetterByMoreThanTheMargin) {
  const PointList map = map_with_hole_at_truth(kBigHoleHalfLengthM);
  const InitialPoseSearchResult result = search(map, kFixOffsetM, kAnchorRadiusM);

  ASSERT_TRUE(result.is_found()) << result.message;
  EXPECT_FALSE(result.is_answer_within_anchor);
  EXPECT_GT(result.moved_m, kAnchorRadiusM);
  EXPECT_GT(result.fit_score, result.placed_fit_score + parameters_.move_fit_margin);
}

// A fix that is not off at all, on a map without a hole: the answer is the truth, within the radius, and the places that look
// the same (fit 1.0 too) do not take it away.
TEST_F(InitialPoseSearchAnchorTest, StartsAtTheTruthOnAMapWithoutAHoleWhereThePlacesLookAlike) {
  const InitialPoseSearchResult result = search(map_, kFixOffsetM, kAnchorRadiusM);
  ASSERT_TRUE(result.is_found()) << result.message;
  EXPECT_TRUE(result.is_answer_within_anchor);
  EXPECT_TRUE(is_truth(result)) << "pose (" << result.pose.x << ", " << result.pose.y << ", " << result.pose.yaw_rad << ")";
}

// The places look alike every 8 m, so that the larger radius of a Float fix (2 m) has only the truth's place in it.
class InitialPoseSearchWideAnchorTest : public InitialPoseSearchAnchorTest {
 protected:
  InitialPoseSearchWideAnchorTest() : InitialPoseSearchAnchorTest(2.0 * kPillarSpacingM) {}
};

// A Float fix is meters off: the larger radius (2 m) is still around the true place, and a place that looks the same 8 m along
// does not take the start away. The yaw within the radius is the one that fits best: the radius says where, not which way.
TEST_F(InitialPoseSearchWideAnchorTest, AFloatFixOneAndAHalfMetersOffStartsWithinTheLargerRadius) {
  constexpr double kFloatFixOffsetM = 1.5;
  constexpr double kFloatAnchorRadiusM = 2.0;
  const PointList map = map_with_hole_at_truth(kSmallHoleHalfLengthM);
  const InitialPoseSearchResult result = search(map, kFloatFixOffsetM, kFloatAnchorRadiusM);

  ASSERT_TRUE(result.is_found()) << result.message;
  EXPECT_TRUE(result.is_answer_within_anchor) << result.message;
  EXPECT_LE(result.moved_m, kFloatAnchorRadiusM);
}

TEST_F(InitialPoseSearchAnchorTest, RefinesPosesInsideAndOutsideTheRadiusSeparately) {
  const InitialPoseSearchResult anchored = search(map_, kFixOffsetM, kAnchorRadiusM);
  const InitialPoseSearchResult plain = search(map_, kFixOffsetM, std::nullopt);
  EXPECT_EQ(plain.refined_pose_count, parameters_.refinement_count);
  EXPECT_GT(anchored.refined_pose_count, plain.refined_pose_count);
  EXPECT_LE(anchored.refined_pose_count, 2 * parameters_.refinement_count);
}

TEST_F(InitialPoseSearchAnchorTest, CannotSearchWithAnAnchorRadiusThatIsNotPositiveAndFinite) {
  for (const double radius_m : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
    EXPECT_EQ(search(map_, kFixOffsetM, radius_m).outcome, InitialPoseSearchOutcome::kCannotSearch) << radius_m;
  }
}

// A placed yaw has its own placed pose to refine: the anchor radius changes nothing.
TEST_F(InitialPoseSearchAnchorTest, AnAnchorRadiusIsIgnoredWhenTheYawIsPlaced) {
  const InitialPoseSearchResult result = search(map_, kFixOffsetM, kAnchorRadiusM, 0.05);
  EXPECT_EQ(result.outcome, InitialPoseSearchOutcome::kKeptPlaced) << result.message;
  EXPECT_FALSE(result.is_answer_within_anchor);
}
