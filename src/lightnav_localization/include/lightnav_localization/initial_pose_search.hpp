#pragma once

#include <atomic>
#include <chrono>
#include <cstddef>
#include <string>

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
//    score does not depend on how high the base is above the ground.
// 2. Fine: the best, distinct coarse poses are refined by the GICP of evaluate_pose_candidate, in order of their coarse score.
// A refined pose is a hit when it would track (converged and an inlier ratio of at least
// evaluation.matcher.inlier_ratio_min, the TRACKING criterion) and lies within `radius_m` of the placed position.
// Among the hits the answer is the one that fits the map best, measured by the same occupancy lookup as the coarse score
// at the refined pose (the inlier ratio of GICP, with a correspondence distance of a meter, is close to 1 almost anywhere
// in a cluttered map and cannot rank them); a tie goes to the better inlier ratio.

struct InitialPoseSearchParameters {
  double radius_m = 10.0;                // horizontal search radius around the placed position
  double position_step_m = 0.5;          // coarse grid (finer than the occupancy voxel: a pose off the grid by half a step still hits)
  double yaw_step_rad = 0.08726646259971647;  // coarse grid (5 degrees); the yaw is searched over the full circle
  std::size_t refinement_count = 6;      // distinct coarse poses handed to GICP
  int refinement_max_iterations = 100;   // GICP iterations (the map match of the Localizer uses 30; from a coarse pose a cluttered scene needs more)
  double coarse_range_m = 30.0;          // scan returns farther than this are not used for the coarse score
  double structure_min_height_m = 0.3;   // a scan point this far above the scan's ground counts as structure (not ground)
  double occupancy_voxel_m = 0.3;        // voxel of the occupancy grid; a scan point within one voxel of a map point hits
  double occupancy_vertical_margin_m = 0.6;  // the same, vertically (the base height is an estimate)
  double distinct_translation_m = 1.0;   // two coarse poses closer than this in position and yaw count as one
  double distinct_yaw_rad = 0.3490658503988659;  // 20 degrees
  PoseEvaluationParameters evaluation;   // GICP and the TRACKING criterion (the Localizer's map matcher)
};

enum class InitialPoseSearchOutcome {
  kFound,        // a hit: `pose` is the refined pose
  kNotReached,   // searched completely, no refined pose reached the criterion
  kTimeLimit,    // the deadline came before any hit
  kCancelled,    // the caller no longer wants the answer (a newer pose was placed, the node stops)
  kCannotSearch  // invalid parameters, no usable map or scan
};

struct InitialPoseSearchResult {
  InitialPoseSearchOutcome outcome = InitialPoseSearchOutcome::kCannotSearch;
  std::string message;
  PoseCandidate pose;                       // kFound: the refined pose
  double height_m = 0.0;                    // kFound: the base height of the refined pose
  double inlier_ratio = 0.0;                // kFound: of `pose`; otherwise the best of the refined poses (0 without any)
  double fit_score = 0.0;                   // kFound: the share of structure points on the map at `pose` (the coarse score)
  std::size_t coarse_pose_count = 0;        // poses scored by the coarse stage
  std::size_t refined_pose_count = 0;       // poses refined by GICP
  double elapsed_sec = 0.0;
  bool is_time_limit_reached = false;       // the deadline stopped the search (also after a hit)

  bool is_found() const { return outcome == InitialPoseSearchOutcome::kFound; }
};

// `target` is the prior map around the placed position (the one of ~/evaluate_initial_pose) and `map_points` the
// same crop as points. `scan_in_base` is the deskewed scan in the base frame. Reads only its arguments. The deadline
// and `is_cancelled` (set by another thread) are checked between bounded units of work: a running GICP is not
// interrupted, and a cancelled search ends with kCancelled and no pose.
InitialPoseSearchResult search_initial_pose(const PreparedTarget& target, const PointList& map_points,
                                            const PointList& scan_in_base, const PoseCandidate& placed,
                                            const InitialPoseSearchParameters& parameters,
                                            std::chrono::steady_clock::time_point deadline,
                                            const std::atomic<bool>& is_cancelled);

}  // namespace lightnav_localization
