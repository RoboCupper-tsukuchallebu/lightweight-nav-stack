#pragma once

#include <atomic>
#include <chrono>
#include <cstddef>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "lightnav_localization/matcher.hpp"
#include "lightnav_localization/pcd_io.hpp"
#include "lightnav_localization/pose_evaluation.hpp"

namespace lightnav_localization {

// Issue #141: looks for the real pose around a pose that was only placed roughly (~/set_initial_pose). ROS-free, so
// that the node can run it on a worker thread with copies of its inputs, like the evaluation of Issue #140.
//
// 1. Coarse: every pose of a grid (position within `radius_m` of the placed one, every yaw of the full circle) is
//    scored by the share of the scan's structure points (those above the ground; 3D, so the ground does not count) that
//    land on or next to a map point, looked up in a dilated 3D occupancy grid of the map. The height of the base at a
//    position is the map's ground there minus the scan's ground below the base (as in ~/evaluate_initial_pose), so the
//    score does not depend on how high the base is above the ground. This share is the `fit_score` of a pose.
// 2. Fine: the placed pose itself is always refined by the GICP of evaluate_pose_candidate (to be evaluated, not to move), and so are the best coarse
//    poses of other places (one per place first). Without a placed yaw there is no placed pose to refine: only coarse
//    poses are refined (with an anchor radius, see below, those inside it and those outside it separately).
// A refined pose is a hit when it would track (converged and an inlier ratio of at least
// evaluation.matcher.inlier_ratio_min, the TRACKING criterion) and lies within `radius_m` of the placed position.
// The inlier ratio of GICP (a correspondence distance of a meter) is close to 1 almost anywhere in a cluttered map, so a
// hit says little about being at the right place; the places are compared by their fit_score at the refined pose.
//
// The decision (the user's decision on Issue #141):
//  - The placed pose is a hit that stayed at its peak (the refined pose is within distinct_translation_m and
//    distinct_yaw_rad of the placed pose): it stays as it was placed (kKeptPlaced; the refined pose is only the
//    evaluation), unless another place (not the same peak as the placed pose) has a hit whose fit_score is higher than
//    the placed pose's by more than `move_fit_margin`. A refined placed pose that GICP slid farther away (a pose placed
//    meters off and turned slides to the truth) is not the placed pose: it counts as another place. A pose that was
//    placed right is not moved: not to another place, and not by the refinement either (GICP slides along a road: on a real map it took a pose placed right 1.8 m away).
//  - The placed pose is not a hit (did not converge, does not reach the criterion, or slid away from its peak): the other
//    place with the best fit_score among the hits is taken, with no margin.
//  - No hit at all: the placed pose stays (kNotReached).
//  - A placed position without a yaw and with an anchor radius (the GNSS fix, Issue #141 decision (a')): the position is
//    right to that radius, so a hit whose refined pose lies within the anchor radius of the placed position counts as the
//    placed pose (its yaw is not known, so the best fit_score among them is the one). A hit outside the radius is taken
//    only when its fit_score is higher than the anchored one's by more than `move_fit_margin`; without an anchored hit the
//    best hit outside is taken, with no margin. Both the poses inside and the poses outside the radius are refined
//    (refinement_count each), so that a similar place a little better at the coarse score cannot use every slot.
//    Without an anchor radius the best hit of all is the answer.
//  - The time limit comes first, wherever it comes: the placed pose stays, whatever was found so far (kTimeLimit).

struct InitialPoseSearchParameters {
  double radius_m = 10.0;                // horizontal search radius around the placed position
  double position_step_m = 0.5;          // coarse grid (finer than the occupancy voxel: a pose off the grid by half a step still hits)
  double yaw_step_rad = 0.08726646259971647;  // coarse grid (5 degrees); the yaw is searched over the full circle
  std::size_t refinement_count = 6;      // coarse poses of other places handed to GICP (the placed pose is refined besides)
  int refinement_max_iterations = 100;   // GICP iterations (the map match of the Localizer uses 30; from a coarse pose a cluttered scene needs more)
  double coarse_range_m = 30.0;          // scan returns farther than this are not used for the coarse score
  double structure_min_height_m = 0.3;   // a scan point this far above the scan's ground counts as structure (not ground)
  double occupancy_voxel_m = 0.3;        // voxel of the occupancy grid; a scan point within one voxel of a map point hits
  double occupancy_vertical_margin_m = 0.6;  // the same, vertically (the base height is an estimate)
  double distinct_translation_m = 2.0;   // two poses closer than this are at the same place
  double distinct_yaw_rad = 0.3490658503988659;  // 20 degrees; at one place, two yaws this far apart are different candidates
  double move_fit_margin = 0.10;         // how far (in fit_score, a share from 0 to 1) another place has to be above a placed pose that is a hit
  PoseEvaluationParameters evaluation;   // GICP and the TRACKING criterion (the Localizer's map matcher)
};

enum class InitialPoseSearchOutcome {
  kFound,        // another place beats the placed pose: `pose` is its refined pose
  kKeptPlaced,   // the placed pose is a hit that nothing beats: it stays (`pose` is the placed pose, not the refined one)
  kNotReached,   // searched completely, no refined pose reached the criterion
  kTimeLimit,    // the deadline came before the search was complete: the placed pose stays
  kCancelled,    // the caller no longer wants the answer (a newer pose was placed, the node stops)
  kCannotSearch  // invalid parameters, no usable map or scan
};

struct InitialPoseSearchResult {
  InitialPoseSearchOutcome outcome = InitialPoseSearchOutcome::kCannotSearch;
  std::string message;
  PoseCandidate pose;                       // kFound: the refined pose to start with; kKeptPlaced: the placed pose
  double height_m = 0.0;                    // kFound, kKeptPlaced: the base height of the refined pose
  double inlier_ratio = 0.0;                // kFound, kKeptPlaced: of the refined pose; otherwise the best of the refined poses (0 without any)
  double fit_score = 0.0;                   // kFound, kKeptPlaced: the share of structure points on the map at the refined pose
  bool is_placed_pose_hit = false;          // the refined placed pose reached the criterion and stayed at the peak of the placed pose (with an anchor radius: a hit lies within it)
  double placed_fit_score = 0.0;            // the fit_score of the refined placed pose (0 when it could not be refined); with an anchor radius, the best one within it
  bool is_answer_within_anchor = false;     // kFound with an anchor radius: the answer lies within it (the placed position was right); false: another place beat it
  double best_other_fit_score = 0.0;        // the best fit_score among the hits of other places (0 without one)
  double moved_m = 0.0;                     // kFound: how far `pose` is from the placed position (0 otherwise)
  double turned_rad = 0.0;                  // kFound with a placed yaw: how far the yaw turned (0 otherwise)
  bool has_placed_yaw = false;              // the placed pose had a yaw
  std::size_t coarse_pose_count = 0;        // poses scored by the coarse stage
  std::size_t refined_pose_count = 0;       // poses refined by GICP (the placed pose included)
  double elapsed_sec = 0.0;
  bool is_time_limit_reached = false;       // the deadline stopped the search

  bool is_found() const { return outcome == InitialPoseSearchOutcome::kFound; }
};

// The pose that was placed. The yaw is missing when only a position was placed.
struct PlacedPose {
  double x = 0.0;
  double y = 0.0;
  std::optional<double> yaw_rad;
  // Only used without a yaw: how far from (x, y) the true position can be, given what placed it (a GNSS fix). The poses
  // within it count as "the placed pose" (see the decision above).
  std::optional<double> anchor_radius_m = std::nullopt;
};

// A pose of the coarse grid and its fit_score.
struct CoarsePose {
  Eigen::Vector2d position = Eigen::Vector2d::Zero();
  double yaw_rad = 0.0;
  double score = 0.0;
};

// The poses to refine, best first: one pose per place (positions at least distinct_translation_m apart), so that one
// broad peak along a corridor does not use every slot; if there are fewer places than `count`, the other yaws of those
// places (at least distinct_yaw_rad apart) fill the rest. Poses with the same score (the score saturates at 1 in a
// cluttered map) are taken nearest to `placed_position` first: the pose was placed roughly there. Exposed for the tests.
std::vector<CoarsePose> pick_refinement_candidates(std::vector<CoarsePose> poses, std::size_t count,
                                                   const Eigen::Vector2d& placed_position,
                                                   const InitialPoseSearchParameters& parameters);

// Why the search has to stop now (what the stop check answers). The deadline and the cancellation are checked between
// bounded units of work: a running GICP is not interrupted.
enum class SearchStop { kContinue, kTimeLimit, kCancelled };
using StopCheck = std::function<SearchStop()>;

// `target` is the prior map around the placed position (the one of ~/evaluate_initial_pose) and `map_points` the
// same crop as points. `scan_in_base` is the deskewed scan in the base frame. Reads only its arguments. The stop check
// is asked often (once per grid position, before every GICP, at the end); a cancelled search ends with kCancelled and
// no pose, one past its time limit with kTimeLimit and no pose.
InitialPoseSearchResult search_initial_pose(const PreparedTarget& target, const PointList& map_points,
                                            const PointList& scan_in_base, const PlacedPose& placed,
                                            const InitialPoseSearchParameters& parameters, const StopCheck& should_stop);

// The same with the deadline and the cancellation flag of another thread as the stop check.
InitialPoseSearchResult search_initial_pose(const PreparedTarget& target, const PointList& map_points,
                                            const PointList& scan_in_base, const PlacedPose& placed,
                                            const InitialPoseSearchParameters& parameters,
                                            std::chrono::steady_clock::time_point deadline,
                                            const std::atomic<bool>& is_cancelled);

}  // namespace lightnav_localization
