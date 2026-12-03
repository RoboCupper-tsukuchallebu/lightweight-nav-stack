#include "lightnav_controller/grid_path_search.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace lightnav_controller {

namespace {

constexpr double kDiagonalStepCells = 1.4142135623730951;
constexpr float kUnreachableDistanceCells = 1.0e9F;
constexpr std::int32_t kNoParent = -1;

struct NeighborOffset {
  int column_step;
  int row_step;
};

// Fixed order so that ties resolve the same way every time.
constexpr std::array<NeighborOffset, 8> kNeighborOffsets{
    {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1}}};

struct CellCoordinate {
  int column;
  int row;
};

// Ordering for std::push_heap: the "worse" entry sinks, the best one is at the front.
bool isWorseEntry(double first_total, double first_remaining, std::int32_t first_index,
                  double second_total, double second_remaining, std::int32_t second_index) {
  if (first_total != second_total) {
    return first_total > second_total;
  }
  if (first_remaining != second_remaining) {
    return first_remaining > second_remaining;
  }
  return first_index > second_index;
}

bool isGridWellFormed(const LocalGrid& grid) {
  return grid.width_cells > 0 && grid.height_cells > 0 && std::isfinite(grid.resolution_m) &&
         grid.resolution_m > 0.0 && std::isfinite(grid.origin_x_m) && std::isfinite(grid.origin_y_m) &&
         grid.cells.size() == grid.width_cells * grid.height_cells &&
         grid.cells.size() < static_cast<std::size_t>(std::numeric_limits<std::int32_t>::max());
}

// Octile distance in cells: the exact cost of an 8-connected path without obstacles.
double octileDistanceCells(int column_difference, int row_difference) {
  const double absolute_columns = std::abs(column_difference);
  const double absolute_rows = std::abs(row_difference);
  const double shorter = std::min(absolute_columns, absolute_rows);
  const double longer = std::max(absolute_columns, absolute_rows);
  return longer + (kDiagonalStepCells - 1.0) * shorter;
}

}  // namespace

void computeDistanceToOccupiedCells(const LocalGrid& grid, std::vector<float>& distance_cells) {
  const std::size_t cell_count = grid.cells.size();
  const int width = static_cast<int>(grid.width_cells);
  const int height = static_cast<int>(grid.height_cells);
  const float diagonal_step = static_cast<float>(kDiagonalStepCells);
  distance_cells.assign(cell_count, kUnreachableDistanceCells);
  for (std::size_t cell_index = 0; cell_index < cell_count; ++cell_index) {
    if (grid.cells[cell_index] >= kOccupiedCellThreshold) {
      distance_cells[cell_index] = 0.0F;
    }
  }
  const auto relax = [&](int column, int row, int column_step, int row_step, float step_cells) {
    const int neighbor_column = column + column_step;
    const int neighbor_row = row + row_step;
    if (neighbor_column < 0 || neighbor_column >= width || neighbor_row < 0 || neighbor_row >= height) {
      return;
    }
    const std::size_t cell_index =
        static_cast<std::size_t>(row) * grid.width_cells + static_cast<std::size_t>(column);
    const std::size_t neighbor_index = static_cast<std::size_t>(neighbor_row) * grid.width_cells +
                                       static_cast<std::size_t>(neighbor_column);
    distance_cells[cell_index] =
        std::min(distance_cells[cell_index], distance_cells[neighbor_index] + step_cells);
  };
  for (int row = 0; row < height; ++row) {
    for (int column = 0; column < width; ++column) {
      relax(column, row, -1, 0, 1.0F);
      relax(column, row, 0, -1, 1.0F);
      relax(column, row, -1, -1, diagonal_step);
      relax(column, row, 1, -1, diagonal_step);
    }
  }
  for (int row = height - 1; row >= 0; --row) {
    for (int column = width - 1; column >= 0; --column) {
      relax(column, row, 1, 0, 1.0F);
      relax(column, row, 0, 1, 1.0F);
      relax(column, row, 1, 1, diagonal_step);
      relax(column, row, -1, 1, diagonal_step);
    }
  }
}

GridPathSearchResult GridPathSearch::search(const LocalGrid& grid, const Point2D& goal_in_body,
                                            const std::vector<std::uint8_t>& forbidden_cells,
                                            const GridPathSearchParameters& parameters) {
  GridPathSearchResult result;
  if (!isGridWellFormed(grid) ||
      (!forbidden_cells.empty() && forbidden_cells.size() != grid.cells.size())) {
    result.status = GridPathSearchStatus::kNoPath;
    return result;
  }

  const int width = static_cast<int>(grid.width_cells);
  const int height = static_cast<int>(grid.height_cells);
  const auto locateCell = [&](const Point2D& point, CellCoordinate& cell) {
    const double column = std::floor((point.x_m - grid.origin_x_m) / grid.resolution_m);
    const double row = std::floor((point.y_m - grid.origin_y_m) / grid.resolution_m);
    if (!(column >= 0.0 && row >= 0.0 && column < width && row < height)) {
      return false;
    }
    cell = CellCoordinate{static_cast<int>(column), static_cast<int>(row)};
    return true;
  };
  const auto toIndex = [&](int column, int row) { return static_cast<std::int32_t>(row * width + column); };

  CellCoordinate start_cell{0, 0};
  if (!locateCell(Point2D{0.0, 0.0}, start_cell)) {
    result.status = GridPathSearchStatus::kStartBlocked;
    return result;
  }
  const std::int32_t start_index = toIndex(start_cell.column, start_cell.row);

  const std::size_t cell_count = grid.cells.size();
  const bool is_hard_clearance_enabled =
      std::isfinite(parameters.min_clearance_m) && parameters.min_clearance_m > 0.0;
  const bool is_soft_clearance_enabled =
      std::isfinite(parameters.clearance_m) && parameters.clearance_m > 0.0 &&
      std::isfinite(parameters.clearance_weight) && parameters.clearance_weight > 0.0;
  const bool needs_distance = is_hard_clearance_enabled || is_soft_clearance_enabled;
  if (needs_distance) {
    computeDistanceToOccupiedCells(grid, distance_cells_);
  }

  is_blocked_.assign(cell_count, 0);
  clearance_extra_factor_.assign(cell_count, 0.0);
  for (std::size_t cell_index = 0; cell_index < cell_count; ++cell_index) {
    const bool is_occupied = grid.cells[cell_index] >= kOccupiedCellThreshold;
    const bool is_forbidden = !forbidden_cells.empty() && forbidden_cells[cell_index] != 0;
    bool is_blocked = is_occupied || is_forbidden;
    if (needs_distance) {
      const double distance_m = static_cast<double>(distance_cells_[cell_index]) * grid.resolution_m;
      if (is_hard_clearance_enabled && distance_m < parameters.min_clearance_m &&
          static_cast<std::int32_t>(cell_index) != start_index) {
        is_blocked = true;
      }
      if (is_soft_clearance_enabled) {
        const double shortfall_ratio = std::max(0.0, 1.0 - distance_m / parameters.clearance_m);
        clearance_extra_factor_[cell_index] = parameters.clearance_weight * shortfall_ratio;
      }
    }
    is_blocked_[cell_index] = is_blocked ? 1 : 0;
  }

  if (is_blocked_[start_index] != 0) {
    result.status = GridPathSearchStatus::kStartBlocked;
    return result;
  }
  CellCoordinate goal_cell{0, 0};
  if (!locateCell(goal_in_body, goal_cell)) {
    result.status = GridPathSearchStatus::kGoalOutsideGrid;
    return result;
  }
  if (is_blocked_[toIndex(goal_cell.column, goal_cell.row)] != 0) {
    result.status = GridPathSearchStatus::kGoalBlocked;
    return result;
  }

  cost_so_far_.assign(cell_count, std::numeric_limits<double>::infinity());
  parent_index_.assign(cell_count, kNoParent);
  is_closed_.assign(cell_count, 0);
  open_heap_.clear();
  const auto heapOrder = [](const OpenEntry& first, const OpenEntry& second) {
    return isWorseEntry(first.estimated_total_cost, first.estimated_remaining_cost, first.cell_index,
                        second.estimated_total_cost, second.estimated_remaining_cost, second.cell_index);
  };
  const auto remainingCost = [&](int column, int row) {
    return octileDistanceCells(goal_cell.column - column, goal_cell.row - row) * grid.resolution_m;
  };

  const std::int32_t goal_index = toIndex(goal_cell.column, goal_cell.row);
  cost_so_far_[start_index] = 0.0;
  const double start_remaining = remainingCost(start_cell.column, start_cell.row);
  open_heap_.push_back(OpenEntry{start_remaining, start_remaining, start_index});
  const std::size_t expansion_limit =
      static_cast<std::size_t>(std::max(parameters.max_expanded_cells, 0));

  while (!open_heap_.empty()) {
    std::pop_heap(open_heap_.begin(), open_heap_.end(), heapOrder);
    const OpenEntry current = open_heap_.back();
    open_heap_.pop_back();
    if (is_closed_[current.cell_index] != 0) {
      continue;  // stale entry: a cheaper route to this cell was already expanded
    }
    if (result.expanded_cell_count >= expansion_limit) {
      result.status = GridPathSearchStatus::kExpansionLimit;
      return result;
    }
    ++result.expanded_cell_count;
    is_closed_[current.cell_index] = 1;

    if (current.cell_index == goal_index) {
      std::vector<Point2D> reversed_points;
      // The goal cell's own center is left out: the goal point replaces it.
      for (std::int32_t cell_index = parent_index_[current.cell_index];
           current.cell_index != start_index && cell_index != start_index;
           cell_index = parent_index_[cell_index]) {
        const int column = cell_index % width;
        const int row = cell_index / width;
        reversed_points.push_back(Point2D{grid.origin_x_m + (column + 0.5) * grid.resolution_m,
                                          grid.origin_y_m + (row + 0.5) * grid.resolution_m});
      }
      result.path_points_in_body.assign(reversed_points.rbegin(), reversed_points.rend());
      result.path_points_in_body.push_back(goal_in_body);
      result.status = GridPathSearchStatus::kFound;
      return result;
    }

    const int column = current.cell_index % width;
    const int row = current.cell_index / width;
    for (const NeighborOffset& offset : kNeighborOffsets) {
      const int neighbor_column = column + offset.column_step;
      const int neighbor_row = row + offset.row_step;
      if (neighbor_column < 0 || neighbor_column >= width || neighbor_row < 0 || neighbor_row >= height) {
        continue;
      }
      const std::int32_t neighbor_index = toIndex(neighbor_column, neighbor_row);
      if (is_blocked_[neighbor_index] != 0 || is_closed_[neighbor_index] != 0) {
        continue;
      }
      const bool is_diagonal = offset.column_step != 0 && offset.row_step != 0;
      if (is_diagonal && (is_blocked_[toIndex(neighbor_column, row)] != 0 ||
                          is_blocked_[toIndex(column, neighbor_row)] != 0)) {
        continue;  // do not cut through the corner between two cells
      }
      const double step_m = (is_diagonal ? kDiagonalStepCells : 1.0) * grid.resolution_m;
      const double new_cost =
          cost_so_far_[current.cell_index] + step_m * (1.0 + clearance_extra_factor_[neighbor_index]);
      if (new_cost >= cost_so_far_[neighbor_index]) {
        continue;
      }
      cost_so_far_[neighbor_index] = new_cost;
      parent_index_[neighbor_index] = current.cell_index;
      const double neighbor_remaining = remainingCost(neighbor_column, neighbor_row);
      open_heap_.push_back(OpenEntry{new_cost + neighbor_remaining, neighbor_remaining, neighbor_index});
      std::push_heap(open_heap_.begin(), open_heap_.end(), heapOrder);
    }
  }

  result.status = GridPathSearchStatus::kNoPath;
  return result;
}

bool GridPathSearch::wasPassableInLastSearch(const LocalGrid& grid,
                                             const Point2D& point_in_body) const {
  if (grid.resolution_m <= 0.0 || is_blocked_.size() != grid.width_cells * grid.height_cells) {
    return false;
  }
  const double column = std::floor((point_in_body.x_m - grid.origin_x_m) / grid.resolution_m);
  const double row = std::floor((point_in_body.y_m - grid.origin_y_m) / grid.resolution_m);
  if (!(column >= 0.0 && row >= 0.0 && column < static_cast<double>(grid.width_cells) &&
        row < static_cast<double>(grid.height_cells))) {
    return false;
  }
  return is_blocked_[static_cast<std::size_t>(row) * grid.width_cells + static_cast<std::size_t>(column)] == 0;
}

}  // namespace lightnav_controller
