#include "lightnav_localization/pose_evaluation.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "lightnav_localization/downsample.hpp"

namespace lightnav_localization {
namespace {

// Low percentile of the heights: the ground under walls, trees and cars, and above a few points below it.
constexpr double kGroundHeightPercentile = 0.1;
constexpr std::size_t kMinimumHeightPointCount = 20;

// Low percentile of the finite heights of the points within kPoseEvaluationHeightRadiusM of `center`.
std::optional<double> ground_height(const PointList& points, const Eigen::Vector2d& center) {
  std::vector<float> heights;
  heights.reserve(points.size());
  for (const Eigen::Vector3f& point : points) {
    if (!point.allFinite()) continue;
    if ((point.head<2>().cast<double>() - center).norm() > kPoseEvaluationHeightRadiusM) continue;
    heights.push_back(point.z());
  }
  if (heights.size() < kMinimumHeightPointCount) return std::nullopt;
  const auto percentile_index =
      static_cast<std::ptrdiff_t>(kGroundHeightPercentile * static_cast<double>(heights.size() - 1));
  std::nth_element(heights.begin(), heights.begin() + percentile_index, heights.end());
  return static_cast<double>(heights[static_cast<std::size_t>(percentile_index)]);
}

double wrap_angle_rad(double angle_rad) { return std::atan2(std::sin(angle_rad), std::cos(angle_rad)); }

double yaw_of_rotation(const Eigen::Matrix3d& rotation) { return std::atan2(rotation(1, 0), rotation(0, 0)); }

}  // namespace

PoseEvaluationMapCrop crop_map_for_pose_evaluation(const PointList& map_points, const Eigen::Vector2d& center,
                                                   bool should_collect_target_points) {
  PoseEvaluationMapCrop crop;
  for (const Eigen::Vector3f& point : map_points) {
    if (!point.allFinite()) continue;
    const double distance_m = (point.head<2>().cast<double>() - center).norm();
    if (distance_m <= kPoseEvaluationHeightRadiusM) crop.height_points.push_back(point);
    if (should_collect_target_points && distance_m <= kPoseEvaluationMapRadiusM) crop.target_points.push_back(point);
  }
  return crop;
}

std::optional<double> estimate_candidate_base_height(const PointList& map_height_points,
                                                     const Eigen::Vector2d& candidate_position,
                                                     const PointList& scan_in_base) {
  const std::optional<double> map_ground = ground_height(map_height_points, candidate_position);
  if (!map_ground) return std::nullopt;
  const std::optional<double> scan_ground = ground_height(scan_in_base, Eigen::Vector2d::Zero());
  if (!scan_ground) return map_ground;
  return *map_ground - *scan_ground;
}

PoseEvaluationResult evaluate_pose_candidate(const PreparedTarget& target, const PointList& scan_in_base,
                                             const PoseCandidate& candidate, double start_height_m,
                                             const PoseEvaluationParameters& parameters) {
  PoseEvaluationResult result;
  result.start_height_m = start_height_m;
  if (!target.is_valid()) {
    result.message = "not enough map points near the candidate";
    return result;
  }
  const PointList cloud = downsample_voxel(scan_in_base, parameters.scan_voxel_size_m);
  if (cloud.size() < 10) {
    result.message = "the latest scan has too few points after downsampling";
    return result;
  }
  Eigen::Isometry3d start = Eigen::Isometry3d::Identity();
  start.translation() = Eigen::Vector3d(candidate.x, candidate.y, start_height_m);
  start.linear() = Eigen::AngleAxisd(candidate.yaw_rad, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const MatchResult match = match_scan(target, cloud, start, parameters.matcher);

  result.success = true;
  result.inlier_ratio = std::isfinite(match.inlier_ratio) ? match.inlier_ratio : 0.0;
  result.is_converged = match.converged && match.target_to_source.matrix().allFinite();
  if (result.is_converged) {
    const Eigen::Vector3d refined = match.target_to_source.translation();
    result.refined_dx_m = refined.x() - candidate.x;
    result.refined_dy_m = refined.y() - candidate.y;
    result.refined_dyaw_rad = wrap_angle_rad(yaw_of_rotation(match.target_to_source.rotation()) - candidate.yaw_rad);
  }
  result.would_track = result.is_converged && result.inlier_ratio >= parameters.matcher.inlier_ratio_min;
  result.message = result.would_track ? "evaluated: the map match would track"
                                      : (result.is_converged ? "evaluated: inlier ratio below map_inlier_ratio_min"
                                                             : "evaluated: the local refinement did not converge");
  return result;
}

}  // namespace lightnav_localization
