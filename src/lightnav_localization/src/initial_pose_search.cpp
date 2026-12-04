#include "lightnav_localization/initial_pose_search.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <utility>
#include <vector>

namespace lightnav_localization {
namespace {

using Clock = std::chrono::steady_clock;

constexpr double kFullTurnRad = 6.2831853071795864769;
constexpr std::size_t kMinimumStructurePointCount = 10;
// The coarse score looks at this many scan points at most (evenly thinned): its cost is poses x points.
constexpr std::size_t kMaximumCoarseScanPointCount = 500;
// The occupancy grid has at most this many voxels in total (a map crop that is very tall is cut off).
constexpr std::size_t kMaximumOccupancyVoxelCount = 96000000;
constexpr std::size_t kMaximumOccupancyLevelCount = 256;
// The base height is estimated once per cell of this size (the estimate itself looks 8 m around).
constexpr double kBaseHeightCellSizeM = 2.0;

// Why a search has to stop now: the caller's deadline or its cancellation (a flag set by another thread).
struct StopCondition {
  Clock::time_point deadline;
  const std::atomic<bool>& is_cancelled;

  bool should_stop() const { return is_cancelled.load() || Clock::now() >= deadline; }
};

struct CoarsePose {
  Eigen::Vector2d position = Eigen::Vector2d::Zero();
  double yaw_rad = 0.0;
  double score = 0.0;
};

double wrap_angle_rad(double angle_rad) { return std::atan2(std::sin(angle_rad), std::cos(angle_rad)); }

bool are_parameters_valid(const InitialPoseSearchParameters& parameters) {
  const std::array<double, 8> positive_values{parameters.radius_m,
                                              parameters.position_step_m,
                                              parameters.yaw_step_rad,
                                              parameters.coarse_range_m,
                                              parameters.structure_min_height_m,
                                              parameters.occupancy_voxel_m,
                                              parameters.distinct_translation_m,
                                              parameters.distinct_yaw_rad};
  const bool are_positive = std::all_of(positive_values.begin(), positive_values.end(),
                                        [](double value) { return std::isfinite(value) && value > 0.0; });
  return are_positive && parameters.refinement_count > 0 && parameters.refinement_max_iterations > 0 && std::isfinite(parameters.occupancy_vertical_margin_m) &&
         parameters.occupancy_vertical_margin_m >= 0.0;
}

// The scan points that are structure: above the scan's ground (the low percentile of the heights near the base; the base
// is taken to be on the ground without it) by at least structure_min_height_m, within coarse_range_m, thinned evenly to
// kMaximumCoarseScanPointCount. Base frame, with the ground subtracted from z.
PointList select_structure_points(const PointList& scan_in_base, double scan_ground_m, const InitialPoseSearchParameters& parameters) {
  PointList structure;
  for (const Eigen::Vector3f& point : scan_in_base) {
    if (!point.allFinite()) continue;
    const double height_m = static_cast<double>(point.z()) - scan_ground_m;
    if (height_m < parameters.structure_min_height_m) continue;
    if (static_cast<double>(point.head<2>().norm()) > parameters.coarse_range_m) continue;
    structure.emplace_back(point.x(), point.y(), static_cast<float>(height_m));
  }
  if (structure.size() <= kMaximumCoarseScanPointCount) return structure;
  PointList thinned;
  thinned.reserve(kMaximumCoarseScanPointCount);
  const double stride = static_cast<double>(structure.size()) / static_cast<double>(kMaximumCoarseScanPointCount);
  for (std::size_t index = 0; index < kMaximumCoarseScanPointCount; ++index) {
    thinned.push_back(structure[static_cast<std::size_t>(static_cast<double>(index) * stride)]);
  }
  return thinned;
}

// The map as a 3D grid of voxels, each marked when a map point lies within one voxel of it horizontally and within the
// vertical margin of it (a dilation, so that the lookup of a scan point is one read). Covers the square of half-size
// `half_extent_m` around `center`; what lies outside it is never occupied.
class OccupancyGrid {
 public:
  // Returns nullopt when the map has no points in the square or the grid would be too large.
  static std::optional<OccupancyGrid> build(const PointList& map_points, const Eigen::Vector2d& center, double half_extent_m,
                                            const InitialPoseSearchParameters& parameters) {
    OccupancyGrid grid;
    grid.voxel_m_ = parameters.occupancy_voxel_m;
    grid.minimum_xy_ = center - Eigen::Vector2d::Constant(half_extent_m);
    grid.width_ = static_cast<std::size_t>(std::ceil(2.0 * half_extent_m / grid.voxel_m_)) + 1;
    double lowest_z = std::numeric_limits<double>::infinity();
    double highest_z = -std::numeric_limits<double>::infinity();
    std::size_t point_count = 0;
    for (const Eigen::Vector3f& point : map_points) {
      if (!point.allFinite() || !grid.contains_horizontally(point.x(), point.y())) continue;
      lowest_z = std::min(lowest_z, static_cast<double>(point.z()));
      highest_z = std::max(highest_z, static_cast<double>(point.z()));
      ++point_count;
    }
    if (point_count < kMinimumStructurePointCount) return std::nullopt;
    grid.minimum_z_ = lowest_z;
    grid.level_count_ = std::min(kMaximumOccupancyLevelCount,
                                 static_cast<std::size_t>(std::ceil((highest_z - lowest_z) / grid.voxel_m_)) + 1);
    if (grid.width_ * grid.width_ * grid.level_count_ > kMaximumOccupancyVoxelCount) return std::nullopt;
    grid.cells_.assign(grid.width_ * grid.width_ * grid.level_count_, 0);
    const long vertical_margin_voxels = static_cast<long>(std::ceil(parameters.occupancy_vertical_margin_m / grid.voxel_m_));
    for (const Eigen::Vector3f& point : map_points) {
      if (!point.allFinite() || !grid.contains_horizontally(point.x(), point.y())) continue;
      const long column = grid.column_of(point.x());
      const long row = grid.row_of(point.y());
      const long level = grid.level_of(point.z());
      for (long row_offset = -1; row_offset <= 1; ++row_offset) {
        for (long column_offset = -1; column_offset <= 1; ++column_offset) {
          for (long level_offset = -vertical_margin_voxels; level_offset <= vertical_margin_voxels; ++level_offset) {
            grid.mark(column + column_offset, row + row_offset, level + level_offset);
          }
        }
      }
    }
    return grid;
  }

  bool is_occupied(double x, double y, double z) const {
    const long column = column_of(x);
    const long row = row_of(y);
    const long level = level_of(z);
    if (!is_inside(column, row, level)) return false;
    return cells_[index_of(column, row, level)] != 0;
  }

 private:
  bool contains_horizontally(double x, double y) const {
    const long column = column_of(x);
    const long row = row_of(y);
    return column >= 0 && row >= 0 && static_cast<std::size_t>(column) < width_ && static_cast<std::size_t>(row) < width_;
  }
  long column_of(double x) const { return static_cast<long>(std::floor((x - minimum_xy_.x()) / voxel_m_)); }
  long row_of(double y) const { return static_cast<long>(std::floor((y - minimum_xy_.y()) / voxel_m_)); }
  long level_of(double z) const { return static_cast<long>(std::floor((z - minimum_z_) / voxel_m_)); }
  bool is_inside(long column, long row, long level) const {
    return column >= 0 && row >= 0 && level >= 0 && static_cast<std::size_t>(column) < width_ &&
           static_cast<std::size_t>(row) < width_ && static_cast<std::size_t>(level) < level_count_;
  }
  std::size_t index_of(long column, long row, long level) const {
    return (static_cast<std::size_t>(row) * width_ + static_cast<std::size_t>(column)) * level_count_ + static_cast<std::size_t>(level);
  }
  void mark(long column, long row, long level) {
    if (is_inside(column, row, level)) cells_[index_of(column, row, level)] = 1;
  }

  double voxel_m_ = 0.3;
  Eigen::Vector2d minimum_xy_ = Eigen::Vector2d::Zero();
  double minimum_z_ = 0.0;
  std::size_t width_ = 0;
  std::size_t level_count_ = 0;
  std::vector<std::uint8_t> cells_;
};

// The base height at a position, estimated once per kBaseHeightCellSizeM cell (nullopt: too few map points near it).
class BaseHeightCache {
 public:
  BaseHeightCache(const PointList& map_points, const PointList& scan_in_base) : map_points_(map_points), scan_in_base_(scan_in_base) {}

  std::optional<double> at(const Eigen::Vector2d& position) {
    const std::pair<long, long> cell{static_cast<long>(std::floor(position.x() / kBaseHeightCellSizeM)),
                                     static_cast<long>(std::floor(position.y() / kBaseHeightCellSizeM))};
    const auto found = heights_.find(cell);
    if (found != heights_.end()) return found->second;
    const Eigen::Vector2d cell_center((static_cast<double>(cell.first) + 0.5) * kBaseHeightCellSizeM,
                                      (static_cast<double>(cell.second) + 0.5) * kBaseHeightCellSizeM);
    const std::optional<double> height_m = estimate_candidate_base_height(map_points_, cell_center, scan_in_base_);
    heights_.emplace(cell, height_m);
    return height_m;
  }

 private:
  const PointList& map_points_;
  const PointList& scan_in_base_;
  std::map<std::pair<long, long>, std::optional<double>> heights_;
};

// The share of the structure points that land on an occupied voxel when the base is at (position, base_height_m, yaw_rad).
// `structure_points` have the scan's ground subtracted; the base height puts its ground at the map's ground.
double coarse_score(const OccupancyGrid& grid, const PointList& structure_points, const Eigen::Vector2d& position,
                    double yaw_rad, double base_height_m, double scan_ground_in_base_m) {
  const double cosine = std::cos(yaw_rad);
  const double sine = std::sin(yaw_rad);
  const double ground_in_map_m = base_height_m + scan_ground_in_base_m;
  std::size_t hit_count = 0;
  for (const Eigen::Vector3f& point : structure_points) {
    const double base_x = static_cast<double>(point.x());
    const double base_y = static_cast<double>(point.y());
    if (grid.is_occupied(position.x() + cosine * base_x - sine * base_y, position.y() + sine * base_x + cosine * base_y,
                         ground_in_map_m + static_cast<double>(point.z()))) {
      ++hit_count;
    }
  }
  return static_cast<double>(hit_count) / static_cast<double>(structure_points.size());
}

bool is_distinct(const CoarsePose& left, const CoarsePose& right, const InitialPoseSearchParameters& parameters) {
  return (left.position - right.position).norm() >= parameters.distinct_translation_m ||
         std::abs(wrap_angle_rad(left.yaw_rad - right.yaw_rad)) >= parameters.distinct_yaw_rad;
}

// Scores every pose of the grid. Returns false when the search has to stop first.
bool score_grid(const OccupancyGrid& grid, const PointList& structure_points, const PointList& map_points,
                const PointList& scan_in_base, double scan_ground_in_base_m, const PoseCandidate& placed,
                const InitialPoseSearchParameters& parameters, const StopCondition& stop, std::vector<CoarsePose>& poses) {
  const Eigen::Vector2d center(placed.x, placed.y);
  BaseHeightCache base_heights(map_points, scan_in_base);
  const auto step_count = static_cast<long>(std::floor(parameters.radius_m / parameters.position_step_m));
  const auto yaw_count = static_cast<long>(std::ceil(kFullTurnRad / parameters.yaw_step_rad - 1e-9));
  for (long column = -step_count; column <= step_count; ++column) {
    for (long row = -step_count; row <= step_count; ++row) {
      const Eigen::Vector2d position =
          center + parameters.position_step_m * Eigen::Vector2d(static_cast<double>(column), static_cast<double>(row));
      if ((position - center).norm() > parameters.radius_m) continue;
      if (stop.should_stop()) return false;
      const std::optional<double> base_height_m = base_heights.at(position);
      if (!base_height_m) continue;
      for (long yaw_index = 0; yaw_index < yaw_count; ++yaw_index) {
        const double yaw_rad = -M_PI + static_cast<double>(yaw_index) * parameters.yaw_step_rad;
        poses.push_back({position, yaw_rad,
                         coarse_score(grid, structure_points, position, yaw_rad, *base_height_m, scan_ground_in_base_m)});
      }
    }
  }
  return true;
}

// The best poses first, each at least distinct from the ones before it, at most `count` of them.
std::vector<CoarsePose> pick_distinct_best(std::vector<CoarsePose> poses, std::size_t count,
                                           const InitialPoseSearchParameters& parameters) {
  std::sort(poses.begin(), poses.end(), [](const CoarsePose& left, const CoarsePose& right) { return left.score > right.score; });
  std::vector<CoarsePose> picked;
  for (const CoarsePose& pose : poses) {
    const bool is_new = std::all_of(picked.begin(), picked.end(),
                                    [&](const CoarsePose& earlier) { return is_distinct(pose, earlier, parameters); });
    if (!is_new) continue;
    picked.push_back(pose);
    if (picked.size() >= count) break;
  }
  return picked;
}

double seconds_since(Clock::time_point start) { return std::chrono::duration<double>(Clock::now() - start).count(); }

InitialPoseSearchResult finish(InitialPoseSearchResult result, Clock::time_point start, InitialPoseSearchOutcome outcome,
                               std::string message) {
  result.outcome = outcome;
  result.message = std::move(message);
  result.elapsed_sec = seconds_since(start);
  return result;
}

}  // namespace

InitialPoseSearchResult search_initial_pose(const PreparedTarget& target, const PointList& map_points,
                                            const PointList& scan_in_base, const PoseCandidate& placed,
                                            const InitialPoseSearchParameters& parameters,
                                            Clock::time_point deadline, const std::atomic<bool>& is_cancelled) {
  const Clock::time_point start = Clock::now();
  const StopCondition stop{deadline, is_cancelled};
  InitialPoseSearchResult result;
  const auto cannot_search = [&](const std::string& message) {
    return finish(result, start, InitialPoseSearchOutcome::kCannotSearch, message);
  };
  if (!are_parameters_valid(parameters)) return cannot_search("invalid initial pose search parameters");
  if (!std::isfinite(placed.x) || !std::isfinite(placed.y) || !std::isfinite(placed.yaw_rad)) {
    return cannot_search("the placed pose is not finite");
  }
  if (!target.is_valid()) return cannot_search("not enough map points near the placed position");
  InitialPoseSearchParameters evaluation_parameters = parameters;
  evaluation_parameters.evaluation.matcher.max_iterations = parameters.refinement_max_iterations;
  const double scan_ground_in_base_m = estimate_ground_height(scan_in_base, Eigen::Vector2d::Zero()).value_or(0.0);
  const PointList structure_points = select_structure_points(scan_in_base, scan_ground_in_base_m, parameters);
  if (structure_points.size() < kMinimumStructurePointCount) {
    return cannot_search("the scan has too few points above the ground to search with");
  }

  const Eigen::Vector2d center(placed.x, placed.y);
  const std::optional<OccupancyGrid> grid =
      OccupancyGrid::build(map_points, center, parameters.radius_m + parameters.coarse_range_m, parameters);
  if (!grid) return cannot_search("the map near the placed position is empty or too tall for the occupancy grid");
  std::vector<CoarsePose> coarse_poses;
  if (!score_grid(*grid, structure_points, map_points, scan_in_base, scan_ground_in_base_m, placed, parameters, stop, coarse_poses)) {
    result.coarse_pose_count = coarse_poses.size();
    if (is_cancelled.load()) return finish(result, start, InitialPoseSearchOutcome::kCancelled, "cancelled during the coarse search");
    result.is_time_limit_reached = true;
    return finish(result, start, InitialPoseSearchOutcome::kTimeLimit, "the time limit came during the coarse search");
  }
  result.coarse_pose_count = coarse_poses.size();
  if (coarse_poses.empty()) return cannot_search("no pose of the search area has map points near it");

  double best_ratio_any = 0.0;
  std::optional<InitialPoseSearchResult> best_hit;
  const std::vector<CoarsePose> candidates = pick_distinct_best(std::move(coarse_poses), parameters.refinement_count, parameters);
  for (const CoarsePose& coarse : candidates) {
    if (stop.should_stop()) {
      result.is_time_limit_reached = !is_cancelled.load();
      break;
    }
    const PoseCandidate candidate{coarse.position.x(), coarse.position.y(), coarse.yaw_rad};
    const std::optional<double> start_height_m = estimate_candidate_base_height(map_points, coarse.position, scan_in_base);
    if (!start_height_m) continue;
    const PoseEvaluationResult evaluation =
        evaluate_pose_candidate(target, scan_in_base, candidate, *start_height_m, evaluation_parameters.evaluation);
    if (!evaluation.success) continue;
    ++result.refined_pose_count;
    best_ratio_any = std::max(best_ratio_any, evaluation.inlier_ratio);
    if (!evaluation.would_track) continue;
    const Eigen::Vector2d refined_position = coarse.position + Eigen::Vector2d(evaluation.refined_dx_m, evaluation.refined_dy_m);
    if ((refined_position - center).norm() > parameters.radius_m) continue;
    InitialPoseSearchResult hit;
    hit.pose = {refined_position.x(), refined_position.y(), wrap_angle_rad(coarse.yaw_rad + evaluation.refined_dyaw_rad)};
    hit.height_m = *start_height_m + evaluation.refined_dz_m;
    hit.inlier_ratio = evaluation.inlier_ratio;
    hit.fit_score = coarse_score(*grid, structure_points, refined_position, hit.pose.yaw_rad, hit.height_m, scan_ground_in_base_m);
    const bool is_better = !best_hit || hit.fit_score > best_hit->fit_score ||
                           (hit.fit_score == best_hit->fit_score && hit.inlier_ratio > best_hit->inlier_ratio);
    if (is_better) best_hit = hit;
  }

  if (is_cancelled.load()) return finish(result, start, InitialPoseSearchOutcome::kCancelled, "cancelled during the refinement");
  if (best_hit) {
    result.pose = best_hit->pose;
    result.height_m = best_hit->height_m;
    result.inlier_ratio = best_hit->inlier_ratio;
    result.fit_score = best_hit->fit_score;
    return finish(result, start, InitialPoseSearchOutcome::kFound, "a pose reached the TRACKING criterion");
  }
  result.inlier_ratio = best_ratio_any;
  if (result.is_time_limit_reached) {
    return finish(result, start, InitialPoseSearchOutcome::kTimeLimit, "the time limit came before a pose reached the TRACKING criterion");
  }
  return finish(result, start, InitialPoseSearchOutcome::kNotReached, "no pose reached the TRACKING criterion");
}

}  // namespace lightnav_localization
