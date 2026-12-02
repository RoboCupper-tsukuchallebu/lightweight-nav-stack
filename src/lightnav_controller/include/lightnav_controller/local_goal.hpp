#pragma once

#include <cstddef>
#include <optional>
#include <vector>

#include "lightnav_controller/avoid_layer.hpp"
#include "lightnav_controller/types.hpp"

namespace lightnav_controller {

struct LocalGoalParameters {
  // Arc length from the closest path point to the base local goal.
  double goal_distance_m{2.5};
  // How far ahead of an occupied local goal a free replacement is searched for.
  double search_ahead_m{1.5};
  // Two path directions that differ by more than this are a reversal. The node
  // shares this value with the nearest point search (issue #113, K7). A value
  // above pi disables the reversal rule.
  double max_heading_difference_rad{2.0};
  // The goal may not be placed beyond a reversal point unless the path
  // distance to the reversal point is shorter than this. The node passes
  // lookahead_m, the distance at which pure pursuit starts turning.
  double reversal_release_m{1.0};
};

struct LocalGoal {
  std::size_t path_index{0};
  Point2D point_in_map{};
};

// Picks the point of the global path that A* should reach (issue #113, 3.3).
//
//   1. The first point at least goal_distance_m of arc length ahead of
//      closest_index, or the path end when the path is shorter.
//   2. Never beyond the first reversal point (the first point whose outgoing
//      direction differs from the direction at closest_index by more than
//      max_heading_difference_rad), so the robot does not turn back before it
//      reaches the turn.
//   3. The rule 2 limit is lifted once the reversal point is closer than
//      reversal_release_m along the path.
//   4. The goal lies inside the grid with a margin of one cell. Otherwise the
//      nearest earlier path point inside the grid is used.
//   5. An occupied goal cell moves the goal forward to the first free in-grid
//      point within search_ahead_m, measured from the goal of rules 1 to 4 (so
//      from the moved back goal when rule 4 applied; points outside the grid are
//      skipped, hence an occupied goal moved back by rule 4 usually gives
//      nullopt). This ignores the rule 2 limit, so the robot can pass a
//      waypoint that lies inside an obstacle.
//   6. nullopt when no goal exists. This includes an occupied path end.
//
// Only the first reversal counts (as in the specification). After the limit is
// lifted, a later reversal closer than goal_distance_m can still be passed by
// the goal; a short out-and-back-and-out path is not handled specially.
//
// Segments shorter than 1 mm (repeated points) carry no direction and are
// skipped when looking for reversals. Only the path up to the base goal is read,
// so the cost does not depend on the path length.
// Invalid parameters, an empty path or an unusable grid also give nullopt. A closest_index past the end is clamped to the last
// point, like the avoid layer does.
std::optional<LocalGoal> selectLocalGoal(const std::vector<Point2D>& path_points,
                                         std::size_t closest_index, const Pose2D& pose,
                                         const LocalGrid& grid,
                                         const LocalGoalParameters& parameters);

}  // namespace lightnav_controller
