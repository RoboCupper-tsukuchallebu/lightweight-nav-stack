#pragma once

#include <Eigen/Geometry>
#include <optional>
#include <string>

#include "lightnav_localization/matcher.hpp"
#include "lightnav_localization/pcd_io.hpp"

namespace lightnav_localization {

// Issue #140: evaluates an initial pose candidate (x, y, yaw) by matching the latest deskewed scan against
// the prior map, the way the Localizer's map match does, without touching any state. ROS-free so that the
// node can run it on a worker thread with copies of its inputs.

// The Localizer crops the prior map to this radius around the estimate (kMapSubmapRadiusM in localizer.cpp).
// The evaluation uses the same radius so that its inlier ratio means the same as last_inlier_ratio.
constexpr double kPoseEvaluationMapRadiusM = 100.0;
// Horizontal radius of the points used to estimate the start height (map around (x, y), scan around the base).
// Wider than the blind ring of a LiDAR mounted about 0.7 m above the ground (ground hits start near 2.5 m).
constexpr double kPoseEvaluationHeightRadiusM = 8.0;

struct PoseEvaluationParameters {
  MatcherParameters matcher;     // the Localizer's map matcher (map_match_method, map_inlier_ratio_min, ...)
  double scan_voxel_size_m = 0.5;  // the Localizer's voxel_size_m (the scan is downsampled the same way)
};

struct PoseCandidate {
  double x = 0.0;
  double y = 0.0;
  double yaw_rad = 0.0;
};

// What the caller cuts out of the prior map for one evaluation (one pass over the map, on the caller's thread).
struct PoseEvaluationMapCrop {
  PointList target_points;  // within kPoseEvaluationMapRadiusM of (x, y); empty when not requested
  PointList height_points;  // within kPoseEvaluationHeightRadiusM of (x, y)
};

PoseEvaluationMapCrop crop_map_for_pose_evaluation(const PointList& map_points, const Eigen::Vector2d& center,
                                                   bool should_collect_target_points);

// Low percentile of the finite heights of the points within kPoseEvaluationHeightRadiusM (horizontally) of
// `center`: the ground there, below walls, trees and cars. nullopt with too few points.
std::optional<double> estimate_ground_height(const PointList& points, const Eigen::Vector2d& center);

// Height of the base in the map frame at the candidate: a low percentile of the map heights near (x, y) (the
// ground there) minus the same percentile of the scan heights near the base (the ground below the base, seen
// in the base frame). Without enough scan points near the base, the base is taken to be on the ground.
// nullopt when the map has too few points near (x, y).
std::optional<double> estimate_candidate_base_height(const PointList& map_height_points,
                                                     const Eigen::Vector2d& candidate_position,
                                                     const PointList& scan_in_base);

struct PoseEvaluationResult {
  bool success = false;  // false: could not evaluate, `message` says why
  std::string message;
  double inlier_ratio = 0.0;
  double refined_dx_m = 0.0;  // refined - candidate, map frame
  double refined_dy_m = 0.0;
  double refined_dyaw_rad = 0.0;  // wrapped to [-pi, pi]
  double refined_dz_m = 0.0;      // refined - start height (the initial pose search uses it, the service does not)
  bool is_converged = false;
  bool would_track = false;  // converged and inlier_ratio >= matcher.inlier_ratio_min
  double start_height_m = 0.0;
};

// Local GICP / VGICP refinement of the scan (base frame, deskewed) against `target`, started at the candidate and
// `start_height_m`. Single-threaded, reads only its arguments.
PoseEvaluationResult evaluate_pose_candidate(const PreparedTarget& target, const PointList& scan_in_base,
                                             const PoseCandidate& candidate, double start_height_m,
                                             const PoseEvaluationParameters& parameters);

}  // namespace lightnav_localization
