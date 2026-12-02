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
  // not made impassable by this (see min_clearance_m for that).
  double clearance_m{0.3};
  // 0 (or a non-positive clearance_m) gives the shortest 8-connected path.
  double clearance_weight{5.0};
  int max_expanded_cells{6400};
  // Hard clearance: a cell whose distance d to the nearest occupied cell is
  // below min_clearance_m is impassable (the goal cell too: kGoalBlocked). The
  // start cell is exempt, the body is already there. 0 (the default) or a
  // non-finite value disables it. Issue #113 S5 decides whether the controller
  // sets this; until then nothing does.
  double min_clearance_m{0.0};
};

struct GridPathSearchResult {
  GridPathSearchStatus status{GridPathSearchStatus::kNoPath};
  // Body frame. Centers of the cells after the start cell up to the cell before
  // the goal cell, then the goal point itself (the goal cell's center is not
  // output, so the path does not overshoot the goal). Only the goal point when
  // the goal is in the start cell. Empty unless status is kFound.
  std::vector<Point2D> path_points_in_body;
  std::size_t expanded_cell_count{0};
};

// 8-connected A* on a LocalGrid, from the body origin (0, 0) to a goal in the
// body frame. A diagonal step needs both cells it squeezes between to be
// passable. The same input always gives the same result.
//
// Distances d (clearance cost and min_clearance_m) are chamfer distances from a
// cell center to the nearest occupied cell center, with steps of 1 and sqrt(2)
// cells: up to about 8% longer than the Euclidean distance, and a cell next to
// an occupied cell has d of one cell (an occupied cell has 0).
//
// The work arrays are members and are reused between calls, so the fixed-size
// arrays are not reallocated once the grid size has been seen (the output path
// and a growing open list still allocate). The distance transform and the array
// initialisation are proportional to the grid size; max_expanded_cells does not
// shorten them. Not thread safe.
class GridPathSearch {
 public:
  // forbidden_cells: same layout as grid.cells, a non-zero entry is impassable.
  // An empty vector means no restriction.
  GridPathSearchResult search(const LocalGrid& grid, const Point2D& goal_in_body,
                              const std::vector<std::uint8_t>& forbidden_cells,
                              const GridPathSearchParameters& parameters);

  // True when the cell containing the body-frame point was passable in the last search() (not
  // occupied, not forbidden, not inside the hard clearance; the start cell is exempt from the
  // clearance). False outside the grid, for a grid of another size, or before any search.
  bool wasPassableInLastSearch(const LocalGrid& grid, const Point2D& point_in_body) const;

 private:
  struct OpenEntry {
    double estimated_total_cost;
    double estimated_remaining_cost;
    std::int32_t cell_index;
  };


  std::vector<double> cost_so_far_;
  std::vector<std::int32_t> parent_index_;
  std::vector<std::uint8_t> is_closed_;
  std::vector<std::uint8_t> is_blocked_;
  std::vector<double> clearance_extra_factor_;  // cost multiplier minus 1, per cell
  std::vector<float> distance_cells_;
  std::vector<OpenEntry> open_heap_;
};

// Chamfer distance, in cells, from every cell to the nearest occupied cell
// (same layout as grid.cells; a very large value when nothing is occupied).
// Exposed so that the distance itself can be tested.
void computeDistanceToOccupiedCells(const LocalGrid& grid, std::vector<float>& distance_cells);

}  // namespace lightnav_controller
