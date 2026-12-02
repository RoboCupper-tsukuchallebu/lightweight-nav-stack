#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>

#include "lightnav_controller/grid_path_search.hpp"

using namespace lightnav_controller;

namespace {

constexpr std::size_t kGridCells = 80;
constexpr double kResolutionM = 0.1;
constexpr double kOriginXM = -2.0;
constexpr double kOriginYM = -4.0;
constexpr double kBoundaryEpsilon = 1.0e-9;
// Issue #113 section 4.4: the failing line of one search (mean of many runs).
constexpr double kSearchTimeFailureLimitMs = 20.0;
constexpr int kTimingRepeatCount = 1000;

// 80 x 80 cells of 0.1 m, origin x: -2..6, y: -4..4 like the obstacle monitor.
LocalGrid makeEmptyGrid() {
  LocalGrid grid;
  grid.width_cells = kGridCells;
  grid.height_cells = kGridCells;
  grid.resolution_m = kResolutionM;
  grid.origin_x_m = kOriginXM;
  grid.origin_y_m = kOriginYM;
  grid.cells.assign(kGridCells * kGridCells, 0);
  return grid;
}

std::size_t columnOf(double x_m) {
  return static_cast<std::size_t>(std::floor((x_m - kOriginXM) / kResolutionM + kBoundaryEpsilon));
}

std::size_t rowOf(double y_m) {
  return static_cast<std::size_t>(std::floor((y_m - kOriginYM) / kResolutionM + kBoundaryEpsilon));
}

// Fills the cells covering the half-open rectangle [min_x, max_x) x [min_y, max_y).
template <typename Cell>
void fillRectangle(std::vector<Cell>& cells, double min_x_m, double max_x_m, double min_y_m, double max_y_m,
                   Cell value) {
  const std::size_t first_column = columnOf(min_x_m);
  const std::size_t last_column = std::min(columnOf(max_x_m), kGridCells);
  const std::size_t first_row = rowOf(min_y_m);
  const std::size_t last_row = std::min(rowOf(max_y_m), kGridCells);
  for (std::size_t row = first_row; row < last_row; ++row) {
    for (std::size_t column = first_column; column < last_column; ++column) {
      cells[row * kGridCells + column] = value;
    }
  }
}

void occupy(LocalGrid& grid, double min_x_m, double max_x_m, double min_y_m, double max_y_m) {
  fillRectangle<std::int8_t>(grid.cells, min_x_m, max_x_m, min_y_m, max_y_m, 100);
}

bool isPointFree(const LocalGrid& grid, const Point2D& point) { return !grid.isOccupiedInBody(point.x_m, point.y_m); }

bool arePointsAllFree(const LocalGrid& grid, const std::vector<Point2D>& points) {
  return std::all_of(points.begin(), points.end(),
                     [&](const Point2D& point) { return isPointFree(grid, point); });
}

double pathLengthM(const std::vector<Point2D>& points) {
  double length_m = 0.0;
  Point2D previous{0.0, 0.0};
  for (const Point2D& point : points) {
    length_m += std::hypot(point.x_m - previous.x_m, point.y_m - previous.y_m);
    previous = point;
  }
  return length_m;
}

GridPathSearchResult runSearch(const LocalGrid& grid, const Point2D& goal,
                               const GridPathSearchParameters& parameters = GridPathSearchParameters{},
                               const std::vector<std::uint8_t>& forbidden = {}) {
  GridPathSearch search;
  return search.search(grid, goal, forbidden, parameters);
}

// Wall x in [2.0, 2.2) with the gaps given as y intervals [min, max).
LocalGrid makeWallWithGaps(const std::vector<std::pair<double, double>>& gaps) {
  LocalGrid grid = makeEmptyGrid();
  double next_wall_start_m = kOriginYM;
  for (const auto& gap : gaps) {
    occupy(grid, 2.0, 2.2, next_wall_start_m, gap.first);
    next_wall_start_m = gap.second;
  }
  occupy(grid, 2.0, 2.2, next_wall_start_m, 4.0);
  return grid;
}

bool hasPointInside(const std::vector<Point2D>& points, double min_x_m, double max_x_m, double min_y_m,
                    double max_y_m) {
  return std::any_of(points.begin(), points.end(), [&](const Point2D& point) {
    return point.x_m >= min_x_m && point.x_m <= max_x_m && point.y_m >= min_y_m && point.y_m <= max_y_m;
  });
}

}  // namespace

// B-1
TEST(GridPathSearchTest, EmptyGridFindsNearlyStraightPath) {
  const LocalGrid grid = makeEmptyGrid();
  const Point2D goal{3.0, 1.0};

  const GridPathSearchResult result = runSearch(grid, goal);

  ASSERT_EQ(result.status, GridPathSearchStatus::kFound);
  EXPECT_TRUE(arePointsAllFree(grid, result.path_points_in_body));
  EXPECT_LE(pathLengthM(result.path_points_in_body), 1.1 * std::hypot(goal.x_m, goal.y_m));
  EXPECT_DOUBLE_EQ(result.path_points_in_body.back().x_m, goal.x_m);
  EXPECT_DOUBLE_EQ(result.path_points_in_body.back().y_m, goal.y_m);
}

TEST(GridPathSearchTest, GoalCellCenterIsReplacedByTheGoalPointInsteadOfOvershooting) {
  const LocalGrid grid = makeEmptyGrid();
  const Point2D goal{3.0, 1.0};  // the goal cell's center is (3.05, 1.05)

  const GridPathSearchResult result = runSearch(grid, goal);

  ASSERT_EQ(result.status, GridPathSearchStatus::kFound);
  for (const Point2D& point : result.path_points_in_body) {
    EXPECT_FALSE(point.x_m == 3.05 && point.y_m == 1.05);
  }
}

TEST(GridPathSearchTest, GoalInStartCellReturnsOnlyTheGoalPoint) {
  const LocalGrid grid = makeEmptyGrid();

  const GridPathSearchResult result = runSearch(grid, Point2D{0.02, 0.03});

  ASSERT_EQ(result.status, GridPathSearchStatus::kFound);
  ASSERT_EQ(result.path_points_in_body.size(), 1U);
  EXPECT_DOUBLE_EQ(result.path_points_in_body.front().x_m, 0.02);
}

TEST(GridPathSearchTest, PathStartsAtTheCellNextToTheStartCell) {
  const LocalGrid grid = makeEmptyGrid();

  const GridPathSearchResult result = runSearch(grid, Point2D{1.0, 0.0});

  ASSERT_EQ(result.status, GridPathSearchStatus::kFound);
  ASSERT_GE(result.path_points_in_body.size(), 2U);
  const Point2D first = result.path_points_in_body.front();
  EXPECT_LE(std::hypot(first.x_m - 0.05, first.y_m - 0.05), 0.1 * std::sqrt(2.0) + 1.0e-9);
  EXPECT_GT(first.x_m, 0.0);
}

// B-2
TEST(GridPathSearchTest, GoesAroundUShapeSeenFromOutside) {
  LocalGrid grid = makeEmptyGrid();
  occupy(grid, 2.0, 2.2, -0.8, 0.8);
  occupy(grid, 1.0, 2.0, 0.8, 1.0);
  occupy(grid, 1.0, 2.0, -1.0, -0.8);

  const GridPathSearchResult result = runSearch(grid, Point2D{4.0, 0.0});

  ASSERT_EQ(result.status, GridPathSearchStatus::kFound);
  EXPECT_TRUE(arePointsAllFree(grid, result.path_points_in_body));
  for (const Point2D& point : result.path_points_in_body) {
    if (point.x_m >= 1.0 && point.x_m <= 2.2) {
      EXPECT_GT(std::abs(point.y_m), 1.0) << "x=" << point.x_m << " y=" << point.y_m;
    }
  }
}

// B-3
TEST(GridPathSearchTest, BacksOutOfUShapeBeforeGoingAround) {
  LocalGrid grid = makeEmptyGrid();
  occupy(grid, 0.6, 0.8, -0.8, 0.8);
  occupy(grid, -0.4, 0.6, 0.8, 1.0);
  occupy(grid, -0.4, 0.6, -1.0, -0.8);

  const GridPathSearchResult result = runSearch(grid, Point2D{2.8, 0.0});

  ASSERT_EQ(result.status, GridPathSearchStatus::kFound);
  EXPECT_TRUE(arePointsAllFree(grid, result.path_points_in_body));
  const bool has_point_behind_arms = std::any_of(
      result.path_points_in_body.begin(), result.path_points_in_body.end(),
      [](const Point2D& point) { return point.x_m < -0.4; });
  EXPECT_TRUE(has_point_behind_arms);
}

// B-4
TEST(GridPathSearchTest, PassesThroughNarrowGap) {
  const LocalGrid grid = makeWallWithGaps({{1.2, 1.8}});

  const GridPathSearchResult result = runSearch(grid, Point2D{4.0, 0.0});

  ASSERT_EQ(result.status, GridPathSearchStatus::kFound);
  EXPECT_TRUE(arePointsAllFree(grid, result.path_points_in_body));
  EXPECT_TRUE(hasPointInside(result.path_points_in_body, 2.0, 2.2, 1.2, 1.8));
}

// B-5
TEST(GridPathSearchTest, DoesNotSqueezeThroughCellsTouchingOnlyAtCorners) {
  LocalGrid grid = makeEmptyGrid();
  // (column 50, rows <= 40) and (column 51, rows >= 41) touch only at a corner.
  for (std::size_t row = 0; row <= 40; ++row) {
    grid.cells[row * kGridCells + 50] = 100;
  }
  for (std::size_t row = 41; row < kGridCells; ++row) {
    grid.cells[row * kGridCells + 51] = 100;
  }

  const GridPathSearchResult result = runSearch(grid, Point2D{4.0, 0.0});

  EXPECT_EQ(result.status, GridPathSearchStatus::kNoPath);
  EXPECT_TRUE(result.path_points_in_body.empty());
}

TEST(GridPathSearchTest, PassesTheSameWallWhenTheCornerCellIsFree) {
  LocalGrid grid = makeEmptyGrid();
  for (std::size_t row = 0; row <= 40; ++row) {
    grid.cells[row * kGridCells + 50] = 100;
  }
  for (std::size_t row = 42; row < kGridCells; ++row) {
    grid.cells[row * kGridCells + 51] = 100;
  }

  const GridPathSearchResult result = runSearch(grid, Point2D{4.0, 0.0});

  ASSERT_EQ(result.status, GridPathSearchStatus::kFound);
  EXPECT_TRUE(arePointsAllFree(grid, result.path_points_in_body));
}

// B-6
TEST(GridPathSearchTest, PrefersTheWiderGapAndTakesTheNarrowOneWithoutClearanceWeight) {
  const LocalGrid grid = makeWallWithGaps({{-0.1, 0.1}, {1.0, 2.0}});
  const Point2D goal{4.0, 0.0};

  const GridPathSearchResult with_weight = runSearch(grid, goal);
  GridPathSearchParameters shortest;
  shortest.clearance_weight = 0.0;
  const GridPathSearchResult without_weight = runSearch(grid, goal, shortest);

  ASSERT_EQ(with_weight.status, GridPathSearchStatus::kFound);
  ASSERT_EQ(without_weight.status, GridPathSearchStatus::kFound);
  EXPECT_TRUE(hasPointInside(with_weight.path_points_in_body, 2.0, 2.2, 1.0, 2.0));
  EXPECT_FALSE(hasPointInside(with_weight.path_points_in_body, 2.0, 2.2, -0.1, 0.1));
  EXPECT_TRUE(hasPointInside(without_weight.path_points_in_body, 2.0, 2.2, -0.1, 0.1));
  EXPECT_LT(pathLengthM(without_weight.path_points_in_body), pathLengthM(with_weight.path_points_in_body));
}

// B-7
TEST(GridPathSearchTest, ReportsNoPathBehindAWallThatClosesTheGrid) {
  const LocalGrid grid = makeWallWithGaps({});

  const GridPathSearchResult result = runSearch(grid, Point2D{4.0, 0.0});

  EXPECT_EQ(result.status, GridPathSearchStatus::kNoPath);
  EXPECT_TRUE(result.path_points_in_body.empty());
  EXPECT_GT(result.expanded_cell_count, 0U);
}

TEST(GridPathSearchTest, ReportsNoPathWhenTheBodyIsInsideAClosedEnclosure) {
  LocalGrid grid = makeEmptyGrid();
  occupy(grid, -1.0, 1.0, -1.0, -0.8);
  occupy(grid, -1.0, 1.0, 0.8, 1.0);
  occupy(grid, -1.0, -0.8, -1.0, 1.0);
  occupy(grid, 0.8, 1.0, -1.0, 1.0);

  const GridPathSearchResult result = runSearch(grid, Point2D{3.0, 0.0});

  EXPECT_EQ(result.status, GridPathSearchStatus::kNoPath);
  EXPECT_TRUE(result.path_points_in_body.empty());
}

// B-8
TEST(GridPathSearchTest, ReportsStartBlockedWhenTheOriginCellIsOccupied) {
  LocalGrid grid = makeEmptyGrid();
  occupy(grid, 0.0, 0.1, 0.0, 0.1);

  const GridPathSearchResult result = runSearch(grid, Point2D{3.0, 0.0});

  EXPECT_EQ(result.status, GridPathSearchStatus::kStartBlocked);
  EXPECT_TRUE(result.path_points_in_body.empty());
}

TEST(GridPathSearchTest, ReportsStartBlockedWhenTheOriginIsOutsideTheGrid) {
  LocalGrid grid = makeEmptyGrid();
  grid.origin_x_m = 1.0;

  const GridPathSearchResult result = runSearch(grid, Point2D{3.0, 0.0});

  EXPECT_EQ(result.status, GridPathSearchStatus::kStartBlocked);
}

TEST(GridPathSearchTest, ReportsGoalBlockedWhenTheGoalCellIsOccupiedOrForbidden) {
  LocalGrid grid = makeEmptyGrid();
  occupy(grid, 2.9, 3.1, -0.1, 0.1);
  std::vector<std::uint8_t> forbidden(grid.cells.size(), 0);
  fillRectangle<std::uint8_t>(forbidden, 3.9, 4.1, -0.1, 0.1, 1);

  const GridPathSearchResult occupied_result = runSearch(grid, Point2D{3.0, 0.0});
  const GridPathSearchResult forbidden_result =
      runSearch(grid, Point2D{4.0, 0.0}, GridPathSearchParameters{}, forbidden);

  EXPECT_EQ(occupied_result.status, GridPathSearchStatus::kGoalBlocked);
  EXPECT_TRUE(occupied_result.path_points_in_body.empty());
  EXPECT_EQ(forbidden_result.status, GridPathSearchStatus::kGoalBlocked);
  EXPECT_TRUE(forbidden_result.path_points_in_body.empty());
}

TEST(GridPathSearchTest, ReportsGoalOutsideGrid) {
  const LocalGrid grid = makeEmptyGrid();

  EXPECT_EQ(runSearch(grid, Point2D{6.5, 0.0}).status, GridPathSearchStatus::kGoalOutsideGrid);
  EXPECT_EQ(runSearch(grid, Point2D{-2.5, 0.0}).status, GridPathSearchStatus::kGoalOutsideGrid);
  EXPECT_EQ(runSearch(grid, Point2D{1.0, 4.5}).status, GridPathSearchStatus::kGoalOutsideGrid);
  EXPECT_TRUE(runSearch(grid, Point2D{6.5, 0.0}).path_points_in_body.empty());
}

TEST(GridPathSearchTest, ReportsStartBlockedWhenTheOriginCellIsForbidden) {
  const LocalGrid grid = makeEmptyGrid();
  std::vector<std::uint8_t> forbidden(grid.cells.size(), 0);
  fillRectangle<std::uint8_t>(forbidden, 0.0, 0.1, 0.0, 0.1, 1);

  const GridPathSearchResult result = runSearch(grid, Point2D{3.0, 0.0}, GridPathSearchParameters{}, forbidden);

  EXPECT_EQ(result.status, GridPathSearchStatus::kStartBlocked);
}

// B-9
TEST(GridPathSearchTest, ForbiddenCellsAreNeverCrossed) {
  const LocalGrid grid = makeEmptyGrid();
  std::vector<std::uint8_t> forbidden(grid.cells.size(), 0);
  // A forbidden block in front of the body, with the way around it open.
  fillRectangle<std::uint8_t>(forbidden, 1.0, 1.5, -1.0, 1.0, 1);

  const GridPathSearchResult result = runSearch(grid, Point2D{3.0, 0.0}, GridPathSearchParameters{}, forbidden);

  ASSERT_EQ(result.status, GridPathSearchStatus::kFound);
  EXPECT_FALSE(hasPointInside(result.path_points_in_body, 1.0, 1.5 - 1.0e-6, -1.0, 1.0 - 1.0e-6));
  for (const Point2D& point : result.path_points_in_body) {
    const std::size_t index = rowOf(point.y_m) * kGridCells + columnOf(point.x_m);
    EXPECT_EQ(forbidden[index], 0) << "x=" << point.x_m << " y=" << point.y_m;
  }
}

TEST(GridPathSearchTest, ReportsNoPathWhenOnlyForbiddenCellsLeadToTheGoal) {
  const LocalGrid grid = makeEmptyGrid();
  std::vector<std::uint8_t> forbidden(grid.cells.size(), 0);
  fillRectangle<std::uint8_t>(forbidden, 2.0, 2.2, -4.0, 4.0, 1);

  const GridPathSearchResult result = runSearch(grid, Point2D{4.0, 0.0}, GridPathSearchParameters{}, forbidden);

  EXPECT_EQ(result.status, GridPathSearchStatus::kNoPath);
  EXPECT_TRUE(result.path_points_in_body.empty());
}

TEST(GridPathSearchTest, CorridorOfForbiddenCellsKeepsThePathInsideIt) {
  const LocalGrid grid = makeEmptyGrid();
  std::vector<std::uint8_t> forbidden(grid.cells.size(), 1);
  fillRectangle<std::uint8_t>(forbidden, -2.0, 6.0, -0.3, 0.3, 0);

  const GridPathSearchResult result = runSearch(grid, Point2D{4.0, 0.0}, GridPathSearchParameters{}, forbidden);

  ASSERT_EQ(result.status, GridPathSearchStatus::kFound);
  for (const Point2D& point : result.path_points_in_body) {
    EXPECT_LT(std::abs(point.y_m), 0.3) << "x=" << point.x_m << " y=" << point.y_m;
  }
}

// B-10
TEST(GridPathSearchTest, StopsAtTheExpansionLimit) {
  const LocalGrid grid = makeWallWithGaps({});
  GridPathSearchParameters parameters;
  parameters.max_expanded_cells = 100;

  const GridPathSearchResult result = runSearch(grid, Point2D{4.0, 0.0}, parameters);

  EXPECT_EQ(result.status, GridPathSearchStatus::kExpansionLimit);
  EXPECT_LE(result.expanded_cell_count, 100U);
  EXPECT_TRUE(result.path_points_in_body.empty());
}

TEST(GridPathSearchTest, SearchWithinTheExpansionLimitStillSucceeds) {
  const LocalGrid grid = makeEmptyGrid();
  GridPathSearchParameters parameters;
  parameters.max_expanded_cells = 100;

  const GridPathSearchResult result = runSearch(grid, Point2D{2.0, 0.0}, parameters);

  EXPECT_EQ(result.status, GridPathSearchStatus::kFound);
  EXPECT_LE(result.expanded_cell_count, 100U);
}

TEST(GridPathSearchTest, MalformedGridOrForbiddenMaskGivesNoPath) {
  LocalGrid grid = makeEmptyGrid();
  grid.cells.pop_back();
  EXPECT_EQ(runSearch(grid, Point2D{3.0, 0.0}).status, GridPathSearchStatus::kNoPath);

  const LocalGrid valid_grid = makeEmptyGrid();
  const std::vector<std::uint8_t> short_mask(10, 0);
  EXPECT_EQ(runSearch(valid_grid, Point2D{3.0, 0.0}, GridPathSearchParameters{}, short_mask).status,
            GridPathSearchStatus::kNoPath);
}

TEST(GridPathSearchTest, DiagonalMovesNeverCutOccupiedCorners) {
  LocalGrid grid = makeEmptyGrid();
  occupy(grid, 1.0, 1.1, -0.5, 0.05);
  occupy(grid, 1.0, 3.0, 0.5, 0.6);

  const GridPathSearchResult result = runSearch(grid, Point2D{3.0, 0.0});

  ASSERT_EQ(result.status, GridPathSearchStatus::kFound);
  Point2D previous{0.0, 0.0};
  for (const Point2D& point : result.path_points_in_body) {
    const Point2D middle{(previous.x_m + point.x_m) / 2.0, (previous.y_m + point.y_m) / 2.0};
    EXPECT_TRUE(isPointFree(grid, middle));
    previous = point;
  }
}

TEST(GridPathSearchTest, SameInputGivesSameResultOnReusedAndFreshSearchObjects) {
  const LocalGrid grid = makeWallWithGaps({{-0.1, 0.1}, {1.0, 2.0}});
  const Point2D goal{4.0, 0.0};
  GridPathSearch reused;
  const std::vector<std::uint8_t> no_forbidden;

  const GridPathSearchResult first = reused.search(grid, goal, no_forbidden, GridPathSearchParameters{});
  const GridPathSearchResult second = reused.search(grid, goal, no_forbidden, GridPathSearchParameters{});
  const GridPathSearchResult fresh = runSearch(grid, goal);

  ASSERT_EQ(first.path_points_in_body.size(), second.path_points_in_body.size());
  ASSERT_EQ(first.path_points_in_body.size(), fresh.path_points_in_body.size());
  for (std::size_t index = 0; index < first.path_points_in_body.size(); ++index) {
    EXPECT_EQ(first.path_points_in_body[index].x_m, second.path_points_in_body[index].x_m);
    EXPECT_EQ(first.path_points_in_body[index].y_m, second.path_points_in_body[index].y_m);
    EXPECT_EQ(first.path_points_in_body[index].x_m, fresh.path_points_in_body[index].x_m);
    EXPECT_EQ(first.path_points_in_body[index].y_m, fresh.path_points_in_body[index].y_m);
  }
  EXPECT_EQ(first.expanded_cell_count, second.expanded_cell_count);
}

TEST(GridPathSearchTest, ReusedSearchObjectHandlesDifferentGridSizes) {
  GridPathSearch search;
  const std::vector<std::uint8_t> no_forbidden;
  LocalGrid small_grid = makeEmptyGrid();
  small_grid.width_cells = 40;
  small_grid.height_cells = 40;
  small_grid.origin_x_m = -1.0;
  small_grid.origin_y_m = -2.0;
  small_grid.cells.assign(40 * 40, 0);

  const GridPathSearchResult small_result =
      search.search(small_grid, Point2D{1.5, 0.5}, no_forbidden, GridPathSearchParameters{});
  const GridPathSearchResult large_result =
      search.search(makeEmptyGrid(), Point2D{4.0, 0.5}, no_forbidden, GridPathSearchParameters{});

  EXPECT_EQ(small_result.status, GridPathSearchStatus::kFound);
  EXPECT_EQ(large_result.status, GridPathSearchStatus::kFound);
}

// B-11: the worst case. The goal is enclosed, so nearly every cell of the grid is expanded.
TEST(GridPathSearchTest, WorstCaseSearchTimeIsMeasuredAndBounded) {
  LocalGrid grid = makeEmptyGrid();
  occupy(grid, 3.5, 4.5, -0.5, -0.3);
  occupy(grid, 3.5, 4.5, 0.3, 0.5);
  occupy(grid, 3.5, 3.7, -0.5, 0.5);
  occupy(grid, 4.3, 4.5, -0.5, 0.5);
  const Point2D goal{4.0, 0.0};
  GridPathSearch search;
  const std::vector<std::uint8_t> no_forbidden;
  GridPathSearchResult result = search.search(grid, goal, no_forbidden, GridPathSearchParameters{});
  ASSERT_EQ(result.status, GridPathSearchStatus::kNoPath);

  const auto start_time = std::chrono::steady_clock::now();
  for (int repeat = 0; repeat < kTimingRepeatCount; ++repeat) {
    result = search.search(grid, goal, no_forbidden, GridPathSearchParameters{});
  }
  const auto elapsed = std::chrono::steady_clock::now() - start_time;
  const double mean_ms = std::chrono::duration<double, std::milli>(elapsed).count() / kTimingRepeatCount;

  std::cout << "[ MEASURED ] worst-case A* mean over " << kTimingRepeatCount << " runs: " << mean_ms
            << " ms, expanded cells: " << result.expanded_cell_count << std::endl;
  EXPECT_EQ(result.status, GridPathSearchStatus::kNoPath);
  EXPECT_LT(mean_ms, kSearchTimeFailureLimitMs);
}

TEST(GridPathSearchTest, TypicalSearchTimeWithGapIsMeasured) {
  const LocalGrid grid = makeWallWithGaps({{-0.1, 0.1}, {1.0, 2.0}});
  const Point2D goal{4.0, 0.0};
  GridPathSearch search;
  const std::vector<std::uint8_t> no_forbidden;
  GridPathSearchResult result = search.search(grid, goal, no_forbidden, GridPathSearchParameters{});
  ASSERT_EQ(result.status, GridPathSearchStatus::kFound);

  const auto start_time = std::chrono::steady_clock::now();
  for (int repeat = 0; repeat < kTimingRepeatCount; ++repeat) {
    result = search.search(grid, goal, no_forbidden, GridPathSearchParameters{});
  }
  const auto elapsed = std::chrono::steady_clock::now() - start_time;
  const double mean_ms = std::chrono::duration<double, std::milli>(elapsed).count() / kTimingRepeatCount;

  std::cout << "[ MEASURED ] typical A* (two gaps) mean over " << kTimingRepeatCount << " runs: " << mean_ms
            << " ms, expanded cells: " << result.expanded_cell_count << std::endl;
  EXPECT_LT(mean_ms, kSearchTimeFailureLimitMs);
}

// The chamfer distance (steps of 1 and sqrt(2) cells) is the octile distance to the nearest occupied cell.
TEST(GridPathSearchTest, DistanceToOccupiedCellsMatchesBruteForceOctileDistance) {
  LocalGrid grid = makeEmptyGrid();
  occupy(grid, 1.0, 1.2, 0.0, 0.1);
  occupy(grid, -1.0, -0.9, -2.0, -1.5);
  occupy(grid, 3.0, 3.1, 2.0, 2.1);
  std::vector<float> distance_cells;

  computeDistanceToOccupiedCells(grid, distance_cells);

  ASSERT_EQ(distance_cells.size(), grid.cells.size());
  for (std::size_t row = 0; row < kGridCells; ++row) {
    for (std::size_t column = 0; column < kGridCells; ++column) {
      double expected_cells = 1.0e9;
      for (std::size_t other_row = 0; other_row < kGridCells; ++other_row) {
        for (std::size_t other_column = 0; other_column < kGridCells; ++other_column) {
          if (grid.cells[other_row * kGridCells + other_column] < 50) {
            continue;
          }
          const double column_difference = std::abs(static_cast<double>(column) - static_cast<double>(other_column));
          const double row_difference = std::abs(static_cast<double>(row) - static_cast<double>(other_row));
          const double octile = std::max(column_difference, row_difference) +
                                (std::sqrt(2.0) - 1.0) * std::min(column_difference, row_difference);
          expected_cells = std::min(expected_cells, octile);
        }
      }
      ASSERT_NEAR(distance_cells[row * kGridCells + column], expected_cells, 1.0e-4)
          << "column=" << column << " row=" << row;
    }
  }
}

TEST(GridPathSearchTest, DistanceToOccupiedCellsIsVeryLargeWithoutObstacles) {
  std::vector<float> distance_cells;

  computeDistanceToOccupiedCells(makeEmptyGrid(), distance_cells);

  EXPECT_TRUE(std::all_of(distance_cells.begin(), distance_cells.end(),
                          [](float distance) { return distance > 1.0e6F; }));
}

TEST(GridPathSearchTest, ClearanceCostKeepsThePathInTheMiddleOfACorridor) {
  LocalGrid grid = makeEmptyGrid();
  occupy(grid, 1.0, 4.0, 0.5, 0.6);
  occupy(grid, 1.0, 4.0, -0.6, -0.5);

  const GridPathSearchResult result = runSearch(grid, Point2D{4.5, 0.0});

  ASSERT_EQ(result.status, GridPathSearchStatus::kFound);
  for (const Point2D& point : result.path_points_in_body) {
    if (point.x_m >= 1.5 && point.x_m <= 3.5) {
      EXPECT_LT(std::abs(point.y_m), 0.2) << "x=" << point.x_m << " y=" << point.y_m;
    }
  }
}

// Hard clearance (Issue #113 S5, off by default): cells with d < min_clearance_m are impassable.
TEST(GridPathSearchTest, MinClearanceMakesCellsNearObstaclesImpassable) {
  // A gap of 0.6 m in a wall: its cells are at most 0.3 m from the wall.
  const LocalGrid grid = makeWallWithGaps({{1.2, 1.8}});
  const Point2D goal{4.0, 0.0};
  GridPathSearchParameters hard_clearance;
  hard_clearance.min_clearance_m = 0.45;

  const GridPathSearchResult default_result = runSearch(grid, goal);
  const GridPathSearchResult hard_result = runSearch(grid, goal, hard_clearance);

  EXPECT_EQ(default_result.status, GridPathSearchStatus::kFound);
  EXPECT_EQ(hard_result.status, GridPathSearchStatus::kNoPath);
  EXPECT_EQ(GridPathSearchParameters{}.min_clearance_m, 0.0);
}

TEST(GridPathSearchTest, MinClearanceKeepsEveryPathCellAwayFromObstacles) {
  LocalGrid grid = makeEmptyGrid();
  occupy(grid, 1.5, 1.7, -1.0, 1.0);
  GridPathSearchParameters hard_clearance;
  hard_clearance.min_clearance_m = 0.3;
  hard_clearance.clearance_weight = 0.0;
  std::vector<float> distance_cells;
  computeDistanceToOccupiedCells(grid, distance_cells);

  const GridPathSearchResult result = runSearch(grid, Point2D{3.0, 0.0}, hard_clearance);

  ASSERT_EQ(result.status, GridPathSearchStatus::kFound);
  for (const Point2D& point : result.path_points_in_body) {
    const std::size_t index = rowOf(point.y_m) * kGridCells + columnOf(point.x_m);
    EXPECT_GE(distance_cells[index] * kResolutionM, 0.3 - 1.0e-6) << "x=" << point.x_m << " y=" << point.y_m;
  }
}

TEST(GridPathSearchTest, MinClearanceDoesNotBlockTheStartCellButBlocksTheGoalCell) {
  LocalGrid grid = makeEmptyGrid();
  occupy(grid, 0.3, 0.4, -0.5, 0.5);  // 0.3 m from the start cell, inside min_clearance_m
  GridPathSearchParameters hard_clearance;
  hard_clearance.min_clearance_m = 0.35;
  hard_clearance.clearance_weight = 0.0;

  const GridPathSearchResult start_result = runSearch(grid, Point2D{-1.0, 0.0}, hard_clearance);
  const GridPathSearchResult goal_result = runSearch(grid, Point2D{0.55, 0.0}, hard_clearance);

  EXPECT_EQ(start_result.status, GridPathSearchStatus::kFound);
  EXPECT_EQ(goal_result.status, GridPathSearchStatus::kGoalBlocked);
}
