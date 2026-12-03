#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>

#include "lightnav_controller/avoid_layer.hpp"
#include "lightnav_controller/types.hpp"

namespace lightnav_controller {

// True when any cell that the segment from..to (body frame) touches is blocked, by a supercover
// traversal (Amanatides-Woo): every cell the segment passes through is visited, and when the
// segment passes exactly through a cell corner both cells that share it are visited too. So a
// segment cannot graze a blocked corner without being reported (issue #113, D-17).
// A cell outside the grid is blocked when outside_blocks is true, otherwise it is skipped. A
// non-finite end point is reported as blocked.
inline bool isAnyCellOnSegmentBlocked(
    const LocalGrid& grid, const Point2D& from, const Point2D& to, bool outside_blocks,
    const std::function<bool(std::size_t column, std::size_t row)>& is_cell_blocked) {
  if (!std::isfinite(from.x_m) || !std::isfinite(from.y_m) || !std::isfinite(to.x_m) ||
      !std::isfinite(to.y_m) || !(grid.resolution_m > 0.0)) {
    return true;
  }
  const auto isBlockedAt = [&](long column, long row) {
    if (column < 0 || row < 0 || column >= static_cast<long>(grid.width_cells) ||
        row >= static_cast<long>(grid.height_cells)) {
      return outside_blocks;
    }
    return is_cell_blocked(static_cast<std::size_t>(column), static_cast<std::size_t>(row));
  };
  const double start_x = (from.x_m - grid.origin_x_m) / grid.resolution_m;
  const double start_y = (from.y_m - grid.origin_y_m) / grid.resolution_m;
  const double end_x = (to.x_m - grid.origin_x_m) / grid.resolution_m;
  const double end_y = (to.y_m - grid.origin_y_m) / grid.resolution_m;
  long column = static_cast<long>(std::floor(start_x));
  long row = static_cast<long>(std::floor(start_y));
  const long end_column = static_cast<long>(std::floor(end_x));
  const long end_row = static_cast<long>(std::floor(end_y));
  const double delta_x = end_x - start_x;
  const double delta_y = end_y - start_y;
  const long step_column = delta_x > 0.0 ? 1 : (delta_x < 0.0 ? -1 : 0);
  const long step_row = delta_y > 0.0 ? 1 : (delta_y < 0.0 ? -1 : 0);
  constexpr double kInfinity = std::numeric_limits<double>::infinity();
  double t_max_x = step_column > 0 ? (static_cast<double>(column) + 1.0 - start_x) / delta_x
                                   : (step_column < 0 ? (start_x - static_cast<double>(column)) / -delta_x
                                                      : kInfinity);
  double t_max_y = step_row > 0 ? (static_cast<double>(row) + 1.0 - start_y) / delta_y
                                : (step_row < 0 ? (start_y - static_cast<double>(row)) / -delta_y
                                                : kInfinity);
  const double t_delta_x = step_column != 0 ? 1.0 / std::fabs(delta_x) : kInfinity;
  const double t_delta_y = step_row != 0 ? 1.0 / std::fabs(delta_y) : kInfinity;
  constexpr double kCornerTolerance = 1e-9;

  const long maximum_steps = std::labs(end_column - column) + std::labs(end_row - row) + 2;
  for (long step = 0; step <= maximum_steps; ++step) {
    if (isBlockedAt(column, row)) {
      return true;
    }
    if (column == end_column && row == end_row) {
      return false;
    }
    if (std::fabs(t_max_x - t_max_y) < kCornerTolerance) {
      if (isBlockedAt(column + step_column, row) || isBlockedAt(column, row + step_row)) {
        return true;
      }
      column += step_column;
      row += step_row;
      t_max_x += t_delta_x;
      t_max_y += t_delta_y;
    } else if (t_max_x < t_max_y) {
      column += step_column;
      t_max_x += t_delta_x;
    } else {
      row += step_row;
      t_max_y += t_delta_y;
    }
  }
  return isBlockedAt(end_column, end_row);  // rounding kept the walk from arriving: check the end
}

}  // namespace lightnav_controller
