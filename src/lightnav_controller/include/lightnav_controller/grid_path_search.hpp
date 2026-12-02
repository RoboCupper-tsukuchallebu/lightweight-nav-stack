#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "lightnav_controller/avoid_layer.hpp"
#include "lightnav_controller/types.hpp"

namespace lightnav_controller {

enum class GridPathSearchStatus : std::uint8_t {
  kFound,
  kStartBlocked,  // the cell of the body origin is occupied, forbidden or outside the grid
  kGoalBlocked,   // the goal cell is occupied or forbidden
  kGoalOutsideGrid,
  kNoPath,  // no route (also returned for a malformed grid or forbidden mask)
  kExpansionLimit,
};

struct GridPathSearchParameters {
  // A cell closer than clearance_m to an occupied cell costs more; the cell is
  // never made impassable (only occupied and forbidden cells are).
  double clearance_m{0.3};
  // 0 (or a non-positive clearance_m) gives the shortest 8-connected path.
  double clearance_weight{5.0};
  int max_expanded_cells{6400};
};

struct GridPathSearchResult {
  GridPathSearchStatus status{GridPathSearchStatus::kNoPath};
  // Body frame. Centers of the cells after the start cell, then the goal point.
  // Empty unless status is kFound.
  std::vector<Point2D> path_points_in_body;
  std::size_t expanded_cell_count{0};
};

// 8-connected A* on a LocalGrid, from the body origin (0, 0) to a goal in the
// body frame. A diagonal step needs both cells it squeezes between to be
// passable. The same input always gives the same result.
//
// The work arrays are members and are reused between calls, so a search does
// not allocate once the grid size has been seen. Not thread safe.
class GridPathSearch {
 public:
  // forbidden_cells: same layout as grid.cells, a non-zero entry is impassable.
  // An empty vector means no restriction.
  GridPathSearchResult search(const LocalGrid& grid, const Point2D& goal_in_body,
                              const std::vector<std::uint8_t>& forbidden_cells,
                              const GridPathSearchParameters& parameters);

 private:
  struct OpenEntry {
    double estimated_total_cost;
    double estimated_remaining_cost;
    std::int32_t cell_index;
  };

  void computeClearanceCosts(const LocalGrid& grid, const GridPathSearchParameters& parameters);

  std::vector<double> cost_so_far_;
  std::vector<std::int32_t> parent_index_;
  std::vector<std::uint8_t> is_closed_;
  std::vector<std::uint8_t> is_blocked_;
  std::vector<double> clearance_extra_factor_;  // cost multiplier minus 1, per cell
  std::vector<float> distance_cells_;
  std::vector<OpenEntry> open_heap_;
};

}  // namespace lightnav_controller
