#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "lightnav_controller/local_goal.hpp"

using namespace lightnav_controller;

namespace {

constexpr double kPathStepM = 0.1;
constexpr std::int8_t kOccupiedCell = 100;
constexpr double kQuarterTurnRad = 1.5707963267948966;

// Polyline through the waypoints with points every kPathStepM (waypoints included).
std::vector<Point2D> pathThrough(const std::vector<Point2D>& waypoints) {
  std::vector<Point2D> points{waypoints.front()};
  for (std::size_t index = 1; index < waypoints.size(); ++index) {
    const Point2D& start = waypoints[index - 1];
    const Point2D& end = waypoints[index];
    const double length_m = std::hypot(end.x_m - start.x_m, end.y_m - start.y_m);
    const int step_count = static_cast<int>(std::lround(length_m / kPathStepM));
    for (int step = 1; step <= step_count; ++step) {
      const double ratio = static_cast<double>(step) / static_cast<double>(step_count);
      points.push_back(
          Point2D{start.x_m + ratio * (end.x_m - start.x_m), start.y_m + ratio * (end.y_m - start.y_m)});
    }
  }
  return points;
}

// 80 x 80 free grid of 0.1 m cells: x in [-2, 6), y in [-4, 4) in the body frame.
LocalGrid freeGrid() {
  LocalGrid grid;
  grid.width_cells = 80;
  grid.height_cells = 80;
  grid.resolution_m = 0.1;
  grid.origin_x_m = -2.0;
  grid.origin_y_m = -4.0;
  grid.cells.assign(grid.width_cells * grid.height_cells, 0);
  return grid;
}

// Occupies the cells whose centre lies in the map-frame rectangle.
void occupyMapRectangle(LocalGrid& grid, const Pose2D& pose, double min_x_m, double max_x_m,
                        double min_y_m, double max_y_m) {
  for (std::size_t row = 0; row < grid.height_cells; ++row) {
    for (std::size_t column = 0; column < grid.width_cells; ++column) {
      const double body_x_m = grid.origin_x_m + (static_cast<double>(column) + 0.5) * grid.resolution_m;
      const double body_y_m = grid.origin_y_m + (static_cast<double>(row) + 0.5) * grid.resolution_m;
      const double map_x_m =
          pose.x_m + std::cos(pose.yaw_rad) * body_x_m - std::sin(pose.yaw_rad) * body_y_m;
      const double map_y_m =
          pose.y_m + std::sin(pose.yaw_rad) * body_x_m + std::cos(pose.yaw_rad) * body_y_m;
      if (map_x_m >= min_x_m && map_x_m <= max_x_m && map_y_m >= min_y_m && map_y_m <= max_y_m) {
        grid.cells[row * grid.width_cells + column] = kOccupiedCell;
      }
    }
  }
}

bool isOccupiedInMap(const LocalGrid& grid, const Pose2D& pose, const Point2D& point) {
  const double delta_x_m = point.x_m - pose.x_m;
  const double delta_y_m = point.y_m - pose.y_m;
  return grid.isOccupiedInBody(std::cos(pose.yaw_rad) * delta_x_m + std::sin(pose.yaw_rad) * delta_y_m,
                               -std::sin(pose.yaw_rad) * delta_x_m + std::cos(pose.yaw_rad) * delta_y_m);
}

std::size_t indexOfX(const std::vector<Point2D>& path, double x_m) {
  for (std::size_t index = 0; index < path.size(); ++index) {
    if (std::fabs(path[index].x_m - x_m) < 1e-6) {
      return index;
    }
  }
  return path.size();
}

// (0,0) -> (10,0) -> (0,0). Index 100 is the reversal point (10, 0).
std::vector<Point2D> outAndBackPath() { return pathThrough({{0.0, 0.0}, {10.0, 0.0}, {0.0, 0.0}}); }
constexpr std::size_t kReversalIndex = 100;

}  // namespace

// C-1
TEST(LocalGoalStraight, PicksThePointGoalDistanceAhead) {
  const auto path = pathThrough({{0.0, 0.0}, {20.0, 0.0}});
  const Pose2D pose{3.0, 0.0, 0.0};

  const auto goal = selectLocalGoal(path, indexOfX(path, 3.0), pose, freeGrid(), LocalGoalParameters{});

  ASSERT_TRUE(goal.has_value());
  EXPECT_NEAR(goal->point_in_map.x_m, 5.5, 1e-6);
  EXPECT_EQ(goal->path_index, indexOfX(path, 5.5));
  EXPECT_EQ(goal->point_in_map.x_m, path[goal->path_index].x_m);
}

TEST(LocalGoalStraight, PicksTheFirstPointAtLeastGoalDistanceAhead) {
  // 0.2 m spacing has no point at 2.5 m: the next one (2.6 m) is taken.
  std::vector<Point2D> path;
  for (int index = 0; index <= 100; ++index) {
    path.push_back(Point2D{0.2 * index, 0.0});
  }

  const auto goal = selectLocalGoal(path, 0, Pose2D{}, freeGrid(), LocalGoalParameters{});

  ASSERT_TRUE(goal.has_value());
  EXPECT_EQ(goal->path_index, 13u);
}

TEST(LocalGoalStraight, ReturnsThePathEndWhenTheRemainingPathIsShort) {
  const auto path = pathThrough({{0.0, 0.0}, {4.0, 0.0}});
  const Pose2D pose{3.0, 0.0, 0.0};

  const auto goal = selectLocalGoal(path, indexOfX(path, 3.0), pose, freeGrid(), LocalGoalParameters{});

  ASSERT_TRUE(goal.has_value());
  EXPECT_EQ(goal->path_index, path.size() - 1);
  EXPECT_NEAR(goal->point_in_map.x_m, 4.0, 1e-6);
}

// C-2
TEST(LocalGoalReversal, DoesNotPlaceTheGoalBeyondTheReversalPoint) {
  const auto path = outAndBackPath();
  const Pose2D pose{8.0, 0.0, 0.0};

  const auto goal = selectLocalGoal(path, indexOfX(path, 8.0), pose, freeGrid(), LocalGoalParameters{});

  ASSERT_TRUE(goal.has_value());
  EXPECT_EQ(goal->path_index, kReversalIndex);
  EXPECT_NEAR(goal->point_in_map.x_m, 10.0, 1e-6);
}

// C-3
TEST(LocalGoalReversal, ReleasesTheLimitWhenTheReversalPointIsCloserThanTheLookahead) {
  const auto path = outAndBackPath();
  const Pose2D pose{9.2, 0.0, 0.0};
  LocalGoalParameters parameters;
  parameters.reversal_release_m = 1.0;

  const auto goal = selectLocalGoal(path, indexOfX(path, 9.2), pose, freeGrid(), parameters);

  ASSERT_TRUE(goal.has_value());
  EXPECT_GT(goal->path_index, kReversalIndex);
  // 0.8 m to the reversal point and 1.7 m back: x = 8.3.
  EXPECT_NEAR(goal->point_in_map.x_m, 8.3, 1e-6);
}

// Out and back path whose points are summed with += 0.1, so the path length to
// the reversal point (index 10) is 1.0 only up to floating point error.
std::vector<Point2D> accumulatedOutAndBackPath() {
  std::vector<Point2D> points;
  double x_m = 0.0;
  points.push_back(Point2D{x_m, 0.0});
  for (int step = 1; step <= 10; ++step) {
    x_m += 0.1;
    points.push_back(Point2D{x_m, 0.0});
  }
  for (int step = 1; step <= 10; ++step) {
    x_m -= 0.1;
    points.push_back(Point2D{x_m, 0.0});
  }
  return points;
}

TEST(LocalGoalReversal, KeepsTheLimitWhenTheReversalPointIsAtTheReleaseDistanceWithinTolerance) {
  const auto path = accumulatedOutAndBackPath();
  LocalGoalParameters parameters;
  parameters.reversal_release_m = 1.0;

  // The distance to the reversal point is 1.0 +- 1e-15: the result must not
  // depend on the sign of that error.
  const auto goal = selectLocalGoal(path, 0, Pose2D{}, freeGrid(), parameters);
  ASSERT_TRUE(goal.has_value());
  EXPECT_EQ(goal->path_index, 10u);

  // Clearly closer than the release distance (0.9 m): the limit is lifted.
  const auto released = selectLocalGoal(path, 1, Pose2D{0.1, 0.0, 0.0}, freeGrid(), parameters);
  ASSERT_TRUE(released.has_value());
  EXPECT_GT(released->path_index, 10u);

  // The same 0.9 m is clearly farther than a release distance of 0.8 m: limited.
  parameters.reversal_release_m = 0.8;
  const auto limited = selectLocalGoal(path, 1, Pose2D{0.1, 0.0, 0.0}, freeGrid(), parameters);
  ASSERT_TRUE(limited.has_value());
  EXPECT_EQ(limited->path_index, 10u);
}

TEST(LocalGoalReversal, ThresholdAbovePiTurnsTheReversalRuleOff) {
  const auto path = outAndBackPath();
  const Pose2D pose{8.0, 0.0, 0.0};
  LocalGoalParameters parameters;
  parameters.max_heading_difference_rad = 3.15;

  const auto goal = selectLocalGoal(path, indexOfX(path, 8.0), pose, freeGrid(), parameters);

  ASSERT_TRUE(goal.has_value());
  // 2.0 m to the reversal point and 0.5 m back: x = 9.5.
  EXPECT_GT(goal->path_index, kReversalIndex);
  EXPECT_NEAR(goal->point_in_map.x_m, 9.5, 1e-6);
}

TEST(LocalGoalReversal, SkipsRepeatedPointsWhenLookingForTheDirection) {
  auto path = outAndBackPath();
  path.insert(path.begin() + kReversalIndex, path[kReversalIndex]);  // repeated reversal point
  path.insert(path.begin(), path.front());                           // zero length first segment
  const Pose2D pose{8.0, 0.0, 0.0};

  const auto goal = selectLocalGoal(path, 0, Pose2D{0.0, 0.0, 0.0}, freeGrid(), LocalGoalParameters{});
  ASSERT_TRUE(goal.has_value());
  EXPECT_NEAR(goal->point_in_map.x_m, 2.5, 1e-6);

  const auto goal_before_reversal =
      selectLocalGoal(path, indexOfX(path, 8.0) + 1, pose, freeGrid(), LocalGoalParameters{});
  ASSERT_TRUE(goal_before_reversal.has_value());
  EXPECT_NEAR(goal_before_reversal->point_in_map.x_m, 10.0, 1e-6);
}

// C-4
TEST(LocalGoalCorner, ARightAngleIsNotAReversal) {
  const auto path = pathThrough({{0.0, 0.0}, {5.0, 0.0}, {5.0, 5.0}});
  const Pose2D pose{4.0, 0.0, 0.0};

  const auto goal = selectLocalGoal(path, indexOfX(path, 4.0), pose, freeGrid(), LocalGoalParameters{});

  ASSERT_TRUE(goal.has_value());
  // 1.0 m to the corner and 1.5 m beyond it.
  EXPECT_NEAR(goal->point_in_map.x_m, 5.0, 1e-6);
  EXPECT_NEAR(goal->point_in_map.y_m, 1.5, 1e-6);
}

// C-5
TEST(LocalGoalOccupied, MovesForwardToTheFirstFreePoint) {
  const auto path = pathThrough({{0.0, 0.0}, {20.0, 0.0}});
  const Pose2D pose{0.0, 0.0, 0.0};
  auto grid = freeGrid();
  occupyMapRectangle(grid, pose, 2.3, 3.0, -4.0, 4.0);
  const std::size_t base_goal_index = indexOfX(path, 2.5);

  const auto goal = selectLocalGoal(path, 0, pose, grid, LocalGoalParameters{});

  ASSERT_TRUE(goal.has_value());
  EXPECT_GT(goal->path_index, base_goal_index);
  EXPECT_FALSE(isOccupiedInMap(grid, pose, goal->point_in_map));
  for (std::size_t index = base_goal_index; index < goal->path_index; ++index) {
    EXPECT_TRUE(isOccupiedInMap(grid, pose, path[index])) << "index " << index;
  }
  EXPECT_NEAR(goal->point_in_map.x_m, 3.0, 0.15);
}

TEST(LocalGoalOccupied, ReturnsNothingWhenEverythingWithinTheSearchDistanceIsOccupied) {
  const auto path = pathThrough({{0.0, 0.0}, {20.0, 0.0}});
  const Pose2D pose{0.0, 0.0, 0.0};
  auto grid = freeGrid();
  occupyMapRectangle(grid, pose, 2.3, 4.6, -4.0, 4.0);

  EXPECT_FALSE(selectLocalGoal(path, 0, pose, grid, LocalGoalParameters{}).has_value());
}

TEST(LocalGoalOccupied, ReturnsNothingWhenThePathEndIsOccupied) {
  const auto path = pathThrough({{0.0, 0.0}, {2.0, 0.0}});
  const Pose2D pose{0.0, 0.0, 0.0};
  auto grid = freeGrid();
  occupyMapRectangle(grid, pose, 1.7, 3.0, -4.0, 4.0);

  EXPECT_FALSE(selectLocalGoal(path, 0, pose, grid, LocalGoalParameters{}).has_value());
}

TEST(LocalGoalOccupied, SearchDistanceIsTheLimit) {
  const auto path = pathThrough({{0.0, 0.0}, {20.0, 0.0}});
  const Pose2D pose{0.0, 0.0, 0.0};
  auto grid = freeGrid();
  occupyMapRectangle(grid, pose, 2.3, 3.0, -4.0, 4.0);
  LocalGoalParameters parameters;
  parameters.search_ahead_m = 0.2;

  EXPECT_FALSE(selectLocalGoal(path, 0, pose, grid, parameters).has_value());
}

// C-6
TEST(LocalGoalGrid, MovesBackToTheLastPointInsideTheGridWhenTheGoalIsOutside) {
  // The path runs behind the robot; the grid reaches 2 m behind the body origin.
  // The robot is 0.05 m ahead of the path start, so the path points lie at the
  // cell centres (body x = -0.05 - 0.1 * index): index 18 is in the second
  // column (the first column is the margin), index 19 in the first one.
  const auto path = pathThrough({{0.0, 0.0}, {-10.0, 0.0}});
  const Pose2D pose{0.05, 0.0, 0.0};

  const auto goal = selectLocalGoal(path, 0, pose, freeGrid(), LocalGoalParameters{});

  ASSERT_TRUE(goal.has_value());
  EXPECT_EQ(goal->path_index, 18u);
}

TEST(LocalGoalGrid, KeepsOneCellMarginToTheGridEdge) {
  // The grid ends at body x = 6.0. The points are at the cell centres (body x =
  // 0.1 * index - 0.05), so index 59 is in the last allowed column and index 60
  // in the margin column. A goal at 6.5 m steps back to index 59.
  const auto path = pathThrough({{0.0, 0.0}, {10.0, 0.0}});
  const Pose2D pose{0.05, 0.0, 0.0};
  LocalGoalParameters parameters;
  parameters.goal_distance_m = 6.5;

  const auto goal = selectLocalGoal(path, 0, pose, freeGrid(), parameters);

  ASSERT_TRUE(goal.has_value());
  EXPECT_EQ(goal->path_index, 59u);
}

TEST(LocalGoalGrid, UsesThePoseToPlaceThePathInTheGrid) {
  // The robot faces +y: the path along +x lies to its right, 4 m of grid on that side.
  const auto path = pathThrough({{0.0, 0.0}, {20.0, 0.0}});
  const Pose2D pose{3.0, 0.0, kQuarterTurnRad};

  const auto goal = selectLocalGoal(path, indexOfX(path, 3.0), pose, freeGrid(), LocalGoalParameters{});

  ASSERT_TRUE(goal.has_value());
  EXPECT_NEAR(goal->point_in_map.x_m, 5.5, 1e-6);

  // The grid reaches 4 m to the right; with the one cell margin the goal may be
  // up to 3.9 m along the path (x <= 6.9). A goal 5 m ahead steps back to there.
  LocalGoalParameters far_parameters;
  far_parameters.goal_distance_m = 5.0;
  const auto far_goal = selectLocalGoal(path, indexOfX(path, 3.0), pose, freeGrid(), far_parameters);
  ASSERT_TRUE(far_goal.has_value());
  EXPECT_LE(far_goal->point_in_map.x_m, 6.9 + 1e-6);
  EXPECT_GE(far_goal->point_in_map.x_m, 6.8 - 1e-6);
}

TEST(LocalGoalGrid, ReturnsNothingWhenEvenTheClosestPointIsOutsideTheGrid) {
  const auto path = pathThrough({{0.0, 0.0}, {20.0, 0.0}});
  const Pose2D pose{50.0, 50.0, 0.0};

  EXPECT_FALSE(selectLocalGoal(path, 0, pose, freeGrid(), LocalGoalParameters{}).has_value());
}

// C-7
TEST(LocalGoalReversal, ReversalPointOccupiedMovesTheGoalOntoTheReturnLeg) {
  const auto path = outAndBackPath();
  const Pose2D pose{8.0, 0.0, 0.0};
  auto grid = freeGrid();
  occupyMapRectangle(grid, pose, 9.5, 10.5, -0.5, 0.5);

  const auto goal = selectLocalGoal(path, indexOfX(path, 8.0), pose, grid, LocalGoalParameters{});

  ASSERT_TRUE(goal.has_value());
  EXPECT_GT(goal->path_index, kReversalIndex);
  EXPECT_FALSE(isOccupiedInMap(grid, pose, goal->point_in_map));
  for (std::size_t index = kReversalIndex; index < goal->path_index; ++index) {
    EXPECT_TRUE(isOccupiedInMap(grid, pose, path[index])) << "index " << index;
  }
  EXPECT_LE(goal->point_in_map.x_m, 9.5);
  EXPECT_GE(goal->point_in_map.x_m, 8.5);
}

TEST(LocalGoalInput, RejectsAnEmptyPath) {
  EXPECT_FALSE(selectLocalGoal({}, 0, Pose2D{}, freeGrid(), LocalGoalParameters{}).has_value());
}

TEST(LocalGoalInput, ClampsAClosestIndexPastTheEnd) {
  const auto path = pathThrough({{0.0, 0.0}, {1.0, 0.0}});

  const auto goal = selectLocalGoal(path, 1000, Pose2D{1.0, 0.0, 0.0}, freeGrid(), LocalGoalParameters{});

  ASSERT_TRUE(goal.has_value());
  EXPECT_EQ(goal->path_index, path.size() - 1);
}

TEST(LocalGoalInput, RejectsInvalidParameters) {
  const auto path = pathThrough({{0.0, 0.0}, {5.0, 0.0}});
  const double not_a_number = std::numeric_limits<double>::quiet_NaN();
  const auto isGoalFound = [&](const LocalGoalParameters& parameters) {
    return selectLocalGoal(path, 0, Pose2D{}, freeGrid(), parameters).has_value();
  };

  EXPECT_TRUE(isGoalFound(LocalGoalParameters{}));

  LocalGoalParameters zero_distance;
  zero_distance.goal_distance_m = 0.0;
  EXPECT_FALSE(isGoalFound(zero_distance));

  LocalGoalParameters nan_distance;
  nan_distance.goal_distance_m = not_a_number;
  EXPECT_FALSE(isGoalFound(nan_distance));

  LocalGoalParameters negative_search;
  negative_search.search_ahead_m = -0.1;
  EXPECT_FALSE(isGoalFound(negative_search));

  LocalGoalParameters nan_heading;
  nan_heading.max_heading_difference_rad = not_a_number;
  EXPECT_FALSE(isGoalFound(nan_heading));

  LocalGoalParameters negative_release;
  negative_release.reversal_release_m = -1.0;
  EXPECT_FALSE(isGoalFound(negative_release));
}

TEST(LocalGoalInput, RejectsAnUnusableGrid) {
  const auto path = pathThrough({{0.0, 0.0}, {5.0, 0.0}});

  EXPECT_FALSE(selectLocalGoal(path, 0, Pose2D{}, LocalGrid{}, LocalGoalParameters{}).has_value());

  auto short_grid = freeGrid();
  short_grid.cells.resize(10);
  EXPECT_FALSE(selectLocalGoal(path, 0, Pose2D{}, short_grid, LocalGoalParameters{}).has_value());

  auto zero_resolution_grid = freeGrid();
  zero_resolution_grid.resolution_m = 0.0;
  EXPECT_FALSE(
      selectLocalGoal(path, 0, Pose2D{}, zero_resolution_grid, LocalGoalParameters{}).has_value());
}

TEST(LocalGoalReversal, NoLimitWhenTheClosestPointIsTheReversalPoint) {
  // At the reversal point the reference direction is the return direction.
  const auto path = outAndBackPath();
  const Pose2D pose{10.0, 0.0, 3.141592653589793};

  const auto goal = selectLocalGoal(path, kReversalIndex, pose, freeGrid(), LocalGoalParameters{});

  ASSERT_TRUE(goal.has_value());
  EXPECT_EQ(goal->path_index, kReversalIndex + 25);
  EXPECT_NEAR(goal->point_in_map.x_m, 7.5, 1e-6);
}

TEST(LocalGoalReversal, NearlyRepeatedPointsDoNotMakeAFalseReversal) {
  // A point 1e-5 m behind its predecessor has a reversed direction, but no real length.
  auto path = pathThrough({{0.0, 0.0}, {10.0, 0.0}});
  path.insert(path.begin() + 11, Point2D{path[10].x_m - 1e-5, 0.0});
  path.insert(path.begin() + 12, Point2D{path[10].x_m, 0.0});

  const auto goal = selectLocalGoal(path, 0, Pose2D{0.0, 0.0, 0.0}, freeGrid(), LocalGoalParameters{});

  ASSERT_TRUE(goal.has_value());
  EXPECT_NEAR(goal->point_in_map.x_m, 2.5, 1e-6);
}

TEST(LocalGoalPath, ASinglePointPathGivesThatPoint) {
  const std::vector<Point2D> path{Point2D{1.0, 0.5}};
  const Pose2D pose{1.0, 0.5, 0.0};

  const auto goal = selectLocalGoal(path, 0, pose, freeGrid(), LocalGoalParameters{});
  ASSERT_TRUE(goal.has_value());
  EXPECT_EQ(goal->path_index, 0u);

  auto grid = freeGrid();
  occupyMapRectangle(grid, pose, 0.9, 1.1, 0.4, 0.6);
  EXPECT_FALSE(selectLocalGoal(path, 0, pose, grid, LocalGoalParameters{}).has_value());
}

TEST(LocalGoalGrid, ClosestPointOutsideTheGridButTheGoalInside) {
  // The robot is far to the side of the path start: the closest point is 6 m to
  // its left (outside the 4 m grid) and the goal, 2.5 m along the path, is inside.
  const auto path = pathThrough({{2.0, 6.0}, {2.0, -6.0}});
  const Pose2D pose{0.0, 0.0, 0.0};

  const auto goal = selectLocalGoal(path, 0, pose, freeGrid(), LocalGoalParameters{});

  ASSERT_TRUE(goal.has_value());
  EXPECT_NEAR(goal->point_in_map.y_m, 3.5, 1e-6);
  EXPECT_EQ(goal->path_index, 25u);
}

TEST(LocalGoalGrid, RobotFarFromThePathWithEverythingOutsideTheGrid) {
  const auto path = pathThrough({{0.0, 0.0}, {20.0, 0.0}});

  EXPECT_FALSE(
      selectLocalGoal(path, 0, Pose2D{3.0, 5.0, 0.0}, freeGrid(), LocalGoalParameters{}).has_value());
}

TEST(LocalGoalOccupied, AnOccupiedGoalMovedBackIntoTheGridHasNoFreePointAhead) {
  // Rule 4 moves the goal back to index 18 (see MovesBackToTheLastPoint...). When
  // that cell is occupied, the points after it are outside the grid and skipped
  // within the search distance, so there is no goal.
  const auto path = pathThrough({{0.0, 0.0}, {-10.0, 0.0}});
  const Pose2D pose{0.05, 0.0, 0.0};
  auto grid = freeGrid();
  occupyMapRectangle(grid, pose, -1.95, -1.75, -4.0, 4.0);
  ASSERT_TRUE(isOccupiedInMap(grid, pose, path[18]));

  EXPECT_FALSE(selectLocalGoal(path, 0, pose, grid, LocalGoalParameters{}).has_value());
}

// The cost does not depend on the path beyond the goal: points past the range
// that can matter (here poisoned with NaN and a reversal) change nothing.
TEST(LocalGoalCost, PathPointsBeyondTheSearchRangeAreNotRead) {
  auto path = pathThrough({{0.0, 0.0}, {2000.0, 0.0}});  // 20001 points
  const Pose2D pose{0.0, 0.0, 0.0};
  auto grid = freeGrid();
  occupyMapRectangle(grid, pose, 2.3, 3.0, -4.0, 4.0);  // forces the forward search
  const auto reference = selectLocalGoal(path, 0, pose, grid, LocalGoalParameters{});
  ASSERT_TRUE(reference.has_value());

  const std::size_t last_needed_index = 60;  // 2.5 m + 1.5 m of search, with margin
  for (std::size_t index = last_needed_index; index < path.size(); ++index) {
    path[index] = Point2D{std::numeric_limits<double>::quiet_NaN(), -1.0e9};
  }
  const auto poisoned = selectLocalGoal(path, 0, pose, grid, LocalGoalParameters{});

  ASSERT_TRUE(poisoned.has_value());
  EXPECT_EQ(poisoned->path_index, reference->path_index);
  EXPECT_EQ(poisoned->point_in_map.x_m, reference->point_in_map.x_m);
}

TEST(LocalGoalCost, ADeepClosestIndexOnALongPathStillWorks) {
  const auto path = pathThrough({{0.0, 0.0}, {5000.0, 0.0}});  // 50001 points
  const std::size_t closest_index = 40000;
  const Pose2D pose{path[closest_index].x_m, 0.0, 0.0};

  const auto goal = selectLocalGoal(path, closest_index, pose, freeGrid(), LocalGoalParameters{});

  ASSERT_TRUE(goal.has_value());
  EXPECT_EQ(goal->path_index, closest_index + 25);
}
