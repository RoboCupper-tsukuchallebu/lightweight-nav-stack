#include "lightnav_localization/initial_pose_search.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iterator>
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
// The heights of the grid are the map's z between these percentiles (a single stray point far above or below the
// map, an outlier of the mapping, must not move the levels away from the structure).
constexpr double kOccupancyLowestHeightPercentile = 0.01;
constexpr double kOccupancyHighestHeightPercentile = 0.99;
// The base height is estimated once per cell of this size (the estimate itself looks 8 m around).
constexpr double kBaseHeightCellSizeM = 2.0;

struct RefinedPose {
  PoseCandidate pose;
  double height_m = 0.0;
  double inlier_ratio = 0.0;
  double fit_score = 0.0;  // the coarse score measured at the refined pose
  bool is_hit = false;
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
  const bool is_margin_valid = std::isfinite(parameters.move_fit_margin) && parameters.move_fit_margin >= 0.0;
  return are_positive && is_margin_valid && parameters.refinement_count > 0 && parameters.refinement_max_iterations > 0 &&
         std::isfinite(parameters.occupancy_vertical_margin_m) && parameters.occupancy_vertical_margin_m >= 0.0;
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

// The map points within `radius_m` (horizontally) of `center`.
PointList crop_points_near(const PointList& points, const Eigen::Vector2d& center, double radius_m) {
  PointList cropped;
  for (const Eigen::Vector3f& point : points) {
    if (!point.allFinite()) continue;
    if ((point.head<2>().cast<double>() - center).norm() <= radius_m) cropped.push_back(point);
  }
  return cropped;
}

// The value at `fraction` (0 to 1) of the sorted values; reorders `values`.
double percentile_of(std::vector<float>& values, double fraction) {
  const auto index = static_cast<std::ptrdiff_t>(fraction * static_cast<double>(values.size() - 1));
  std::nth_element(values.begin(), values.begin() + index, values.end());
  return static_cast<double>(values[static_cast<std::size_t>(index)]);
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
    std::vector<float> heights;
    for (const Eigen::Vector3f& point : map_points) {
      if (point.allFinite() && grid.contains_horizontally(point.x(), point.y())) heights.push_back(point.z());
    }
    if (heights.size() < kMinimumStructurePointCount) return std::nullopt;
    const double lowest_z = percentile_of(heights, kOccupancyLowestHeightPercentile);
    const double highest_z = percentile_of(heights, kOccupancyHighestHeightPercentile);
    grid.minimum_z_ = lowest_z;
    grid.level_count_ = std::min(kMaximumOccupancyLevelCount,
                                 static_cast<std::size_t>(std::ceil((highest_z - lowest_z) / grid.voxel_m_)) + 1);
    if (grid.width_ * grid.width_ * grid.level_count_ > kMaximumOccupancyVoxelCount) return std::nullopt;
    grid.cells_.assign(grid.width_ * grid.width_ * grid.level_count_, 0);
    grid.mark_around_points(map_points, parameters);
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
  void mark_around_points(const PointList& map_points, const InitialPoseSearchParameters& parameters) {
    const long vertical_margin_voxels = static_cast<long>(std::ceil(parameters.occupancy_vertical_margin_m / voxel_m_));
    for (const Eigen::Vector3f& point : map_points) {
      if (!point.allFinite() || !contains_horizontally(point.x(), point.y())) continue;
      const long column = column_of(point.x());
      const long row = row_of(point.y());
      const long level = level_of(point.z());
      for (long row_offset = -1; row_offset <= 1; ++row_offset) {
        for (long column_offset = -1; column_offset <= 1; ++column_offset) {
          for (long level_offset = -vertical_margin_voxels; level_offset <= vertical_margin_voxels; ++level_offset) {
            mark(column + column_offset, row + row_offset, level + level_offset);
          }
        }
      }
    }
  }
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

// The height of the base at a position: the map's ground there (a low percentile of the heights of `height_points`,
// the map near the search area only) minus the scan's ground below the base, which is estimated once.
class BaseHeightEstimator {
 public:
  BaseHeightEstimator(PointList height_points, double scan_ground_in_base_m)
      : height_points_(std::move(height_points)), scan_ground_in_base_m_(scan_ground_in_base_m) {}

  // At the position itself (nullopt: too few map points near it).
  std::optional<double> at(const Eigen::Vector2d& position) const {
    const std::optional<double> map_ground_m = estimate_ground_height(height_points_, position);
    if (!map_ground_m) return std::nullopt;
    return *map_ground_m - scan_ground_in_base_m_;
  }

  // Once per kBaseHeightCellSizeM cell, at the center of the cell (for the many positions of the coarse grid).
  std::optional<double> at_cell(const Eigen::Vector2d& position) const {
    const std::pair<long, long> cell{static_cast<long>(std::floor(position.x() / kBaseHeightCellSizeM)),
                                     static_cast<long>(std::floor(position.y() / kBaseHeightCellSizeM))};
    const auto found = cell_heights_.find(cell);
    if (found != cell_heights_.end()) return found->second;
    const Eigen::Vector2d cell_center((static_cast<double>(cell.first) + 0.5) * kBaseHeightCellSizeM,
                                      (static_cast<double>(cell.second) + 0.5) * kBaseHeightCellSizeM);
    const std::optional<double> height_m = at(cell_center);
    cell_heights_.emplace(cell, height_m);
    return height_m;
  }

 private:
  PointList height_points_;
  double scan_ground_in_base_m_;
  mutable std::map<std::pair<long, long>, std::optional<double>> cell_heights_;  // the worker thread alone uses it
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

bool is_same_position(const Eigen::Vector2d& left, const Eigen::Vector2d& right, const InitialPoseSearchParameters& parameters) {
  return (left - right).norm() < parameters.distinct_translation_m;
}

// Two poses are the same peak when both the position and the yaw are close.
bool is_same_peak(const Eigen::Vector2d& left_position, double left_yaw_rad, const Eigen::Vector2d& right_position,
                  double right_yaw_rad, const InitialPoseSearchParameters& parameters) {
  return is_same_position(left_position, right_position, parameters) &&
         std::abs(wrap_angle_rad(left_yaw_rad - right_yaw_rad)) < parameters.distinct_yaw_rad;
}

// What the coarse and the fine stages share (all read only).
struct SearchContext {
  const PreparedTarget& target;
  const PointList& scan_in_base;
  const OccupancyGrid& grid;
  const PointList& structure_points;
  const BaseHeightEstimator& base_heights;
  const InitialPoseSearchParameters& parameters;  // evaluation.matcher.max_iterations is the refinement's
  double scan_ground_in_base_m;
  Eigen::Vector2d center;
};

// Scores every pose of the grid. Returns the reason to stop when the search has to stop first.
SearchStop score_grid(const SearchContext& context, const StopCheck& should_stop, std::vector<CoarsePose>& poses) {
  const InitialPoseSearchParameters& parameters = context.parameters;
  const auto step_count = static_cast<long>(std::floor(parameters.radius_m / parameters.position_step_m));
  const auto yaw_count = static_cast<long>(std::ceil(kFullTurnRad / parameters.yaw_step_rad - 1e-9));
  for (long column = -step_count; column <= step_count; ++column) {
    for (long row = -step_count; row <= step_count; ++row) {
      const Eigen::Vector2d position =
          context.center + parameters.position_step_m * Eigen::Vector2d(static_cast<double>(column), static_cast<double>(row));
      if ((position - context.center).norm() > parameters.radius_m) continue;
      const SearchStop stop = should_stop();
      if (stop != SearchStop::kContinue) return stop;
      const std::optional<double> base_height_m = context.base_heights.at_cell(position);
      if (!base_height_m) continue;
      for (long yaw_index = 0; yaw_index < yaw_count; ++yaw_index) {
        const double yaw_rad = -M_PI + static_cast<double>(yaw_index) * parameters.yaw_step_rad;
        poses.push_back({position, yaw_rad,
                         coarse_score(context.grid, context.structure_points, position, yaw_rad, *base_height_m,
                                      context.scan_ground_in_base_m)});
      }
    }
  }
  return SearchStop::kContinue;
}

// What the fine stage counts while it refines.
struct RefinementTally {
  std::size_t refined_pose_count = 0;
  double best_inlier_ratio = 0.0;  // of any refined pose, hit or not
  SearchStop stop = SearchStop::kContinue;
};

// Refines `start` by GICP. nullopt when the base height or the match is not available there.
std::optional<RefinedPose> refine_pose(const SearchContext& context, const PoseCandidate& start, RefinementTally& tally) {
  const std::optional<double> start_height_m = context.base_heights.at(Eigen::Vector2d(start.x, start.y));
  if (!start_height_m) return std::nullopt;
  const PoseEvaluationResult evaluation =
      evaluate_pose_candidate(context.target, context.scan_in_base, start, *start_height_m, context.parameters.evaluation);
  if (!evaluation.success) return std::nullopt;
  ++tally.refined_pose_count;
  tally.best_inlier_ratio = std::max(tally.best_inlier_ratio, evaluation.inlier_ratio);

  RefinedPose refined;
  refined.inlier_ratio = evaluation.inlier_ratio;
  refined.pose = start;
  refined.height_m = *start_height_m;
  if (evaluation.is_converged) {
    refined.pose.x += evaluation.refined_dx_m;
    refined.pose.y += evaluation.refined_dy_m;
    refined.pose.yaw_rad = wrap_angle_rad(start.yaw_rad + evaluation.refined_dyaw_rad);
    refined.height_m += evaluation.refined_dz_m;
  }
  const Eigen::Vector2d refined_position(refined.pose.x, refined.pose.y);
  refined.fit_score = coarse_score(context.grid, context.structure_points, refined_position, refined.pose.yaw_rad,
                                   refined.height_m, context.scan_ground_in_base_m);
  refined.is_hit = evaluation.would_track && (refined_position - context.center).norm() <= context.parameters.radius_m;
  return refined;
}

// Refines every start in order. Stops (and says why in the tally) when the stop check asks to.
std::vector<RefinedPose> refine_starts(const SearchContext& context, const std::vector<PoseCandidate>& starts,
                                       const StopCheck& should_stop, RefinementTally& tally) {
  std::vector<RefinedPose> refined_poses;
  for (const PoseCandidate& start : starts) {
    tally.stop = should_stop();
    if (tally.stop != SearchStop::kContinue) break;
    if (const std::optional<RefinedPose> refined = refine_pose(context, start, tally)) refined_poses.push_back(*refined);
  }
  return refined_poses;
}

// The hit with the best fit_score (a tie goes to the better inlier ratio); nullptr without a hit. `is_excluded` leaves out
// candidates.
template <typename Predicate>
const RefinedPose* best_hit(const std::vector<RefinedPose>& refined_poses, const Eigen::Vector2d& placed_position,
                            Predicate is_excluded) {
  const auto distance_to_placed = [&placed_position](const RefinedPose& refined) {
    return (Eigen::Vector2d(refined.pose.x, refined.pose.y) - placed_position).norm();
  };
  const RefinedPose* best = nullptr;
  for (const RefinedPose& refined : refined_poses) {
    if (!refined.is_hit || is_excluded(refined)) continue;
    bool is_better = best == nullptr || refined.fit_score > best->fit_score;
    if (best != nullptr && refined.fit_score == best->fit_score) {
      is_better = refined.inlier_ratio > best->inlier_ratio ||
                  (refined.inlier_ratio == best->inlier_ratio && distance_to_placed(refined) < distance_to_placed(*best));
    }
    if (is_better) best = &refined;
  }
  return best;
}

double seconds_since(Clock::time_point start) { return std::chrono::duration<double>(Clock::now() - start).count(); }

// Puts a refined pose in `result` as the answer, with how far it is from the placed pose.
void fill_answer(const RefinedPose& answer, const PlacedPose& placed, InitialPoseSearchResult& result) {
  result.pose = answer.pose;
  result.height_m = answer.height_m;
  result.inlier_ratio = answer.inlier_ratio;
  result.fit_score = answer.fit_score;
  result.moved_m = (Eigen::Vector2d(answer.pose.x, answer.pose.y) - Eigen::Vector2d(placed.x, placed.y)).norm();
  if (placed.yaw_rad) result.turned_rad = std::abs(wrap_angle_rad(answer.pose.yaw_rad - *placed.yaw_rad));
}

// Whether the refined placed pose is still the placed pose: a hit that stayed within the same peak (distinct_translation_m
// and distinct_yaw_rad) of where it was placed. A hit that GICP slid farther away (a pose placed 3 m and 90 deg off slides
// to the truth) is another place, not the placed pose: keeping "the placed pose" then would start where it was placed.
bool is_anchored_hit(const RefinedPose& refined, const PlacedPose& placed, const InitialPoseSearchParameters& parameters) {
  return refined.is_hit && placed.yaw_rad &&
         is_same_peak(Eigen::Vector2d(refined.pose.x, refined.pose.y), refined.pose.yaw_rad, Eigen::Vector2d(placed.x, placed.y),
                      *placed.yaw_rad, parameters);
}

// Fills `result` from the refined poses, by the decision in the header. `placed_refinements` are the refined poses that
// stand for the placed pose, `other_refinements` the refined poses of the other places.
InitialPoseSearchResult decide(const std::vector<RefinedPose>& placed_refinements, const std::vector<RefinedPose>& other_refinements,
                               const PlacedPose& placed, const InitialPoseSearchParameters& parameters,
                               double best_inlier_ratio, InitialPoseSearchResult result) {
  const Eigen::Vector2d placed_position(placed.x, placed.y);
  // A refined placed pose that slid away from where it was placed competes with the other places (below).
  std::vector<RefinedPose> anchored_refinements;
  std::vector<RefinedPose> other_candidates = other_refinements;
  for (const RefinedPose& refined : placed_refinements) {
    (is_anchored_hit(refined, placed, parameters) ? anchored_refinements : other_candidates).push_back(refined);
  }
  const RefinedPose* placed_hit = best_hit(anchored_refinements, placed_position, [](const RefinedPose&) { return false; });
  // Without a hit, the refined placed pose that fits best still gives the placed fit_score (for the log).
  const RefinedPose* placed_best = placed_hit;
  for (const RefinedPose& refined : placed_refinements) {
    if (placed_hit == nullptr && (placed_best == nullptr || refined.fit_score > placed_best->fit_score)) placed_best = &refined;
  }
  result.is_placed_pose_hit = placed_hit != nullptr;
  result.placed_fit_score = placed_best ? placed_best->fit_score : 0.0;

  // A hit at the same peak as the placed pose is the placed pose again (the next grid point), not another place.
  const RefinedPose* other_hit = best_hit(other_candidates, placed_position, [&](const RefinedPose& refined) {
    return placed_hit != nullptr && is_same_peak(Eigen::Vector2d(refined.pose.x, refined.pose.y), refined.pose.yaw_rad,
                                                 placed_position, *placed.yaw_rad, parameters);
  });
  result.best_other_fit_score = other_hit ? other_hit->fit_score : 0.0;

  const bool does_other_beat_placed = other_hit != nullptr && (placed_hit == nullptr || other_hit->fit_score > placed_hit->fit_score + parameters.move_fit_margin);
  if (does_other_beat_placed) {
    fill_answer(*other_hit, placed, result);
    result.outcome = InitialPoseSearchOutcome::kFound;
    result.message = placed_hit ? "another place fits the map better than the placed pose by more than the margin"
                                : "the placed pose did not stay where it was placed with a TRACKING-criterion fit; another place did";
    return result;
  }
  if (placed_hit != nullptr) {
    // The placed pose stays as it was placed; what GICP made of it only told that it fits.
    fill_answer(*placed_hit, placed, result);
    result.pose = {placed.x, placed.y, *placed.yaw_rad};
    result.moved_m = 0.0;
    result.turned_rad = 0.0;
    result.outcome = InitialPoseSearchOutcome::kKeptPlaced;
    result.message = "the placed pose reaches the TRACKING criterion and no other place beats it by the margin";
    return result;
  }
  result.inlier_ratio = best_inlier_ratio;
  result.outcome = InitialPoseSearchOutcome::kNotReached;
  result.message = "no pose reached the TRACKING criterion";
  return result;
}

// The decision for a placed position without a yaw but with an anchor radius (the GNSS fix; see the header). Every refined
// pose is classified by where it ended: within the anchor radius of the placed position it stands for the placed pose,
// outside it is another place.
InitialPoseSearchResult decide_around_anchor(const std::vector<RefinedPose>& refined_poses, const PlacedPose& placed,
                                             double anchor_radius_m, const InitialPoseSearchParameters& parameters,
                                             double best_inlier_ratio, InitialPoseSearchResult result) {
  const Eigen::Vector2d placed_position(placed.x, placed.y);
  const auto is_within_anchor = [&](const RefinedPose& refined) {
    return (Eigen::Vector2d(refined.pose.x, refined.pose.y) - placed_position).norm() <= anchor_radius_m;
  };
  const auto is_outside_anchor = [&](const RefinedPose& refined) { return !is_within_anchor(refined); };
  const RefinedPose* anchored_hit = best_hit(refined_poses, placed_position, is_outside_anchor);
  const RefinedPose* outside_hit = best_hit(refined_poses, placed_position, is_within_anchor);
  // Without a hit within the radius, the best fit there still gives the placed fit_score (for the log).
  double anchored_best_fit_score = 0.0;
  for (const RefinedPose& refined : refined_poses) {
    if (is_within_anchor(refined)) anchored_best_fit_score = std::max(anchored_best_fit_score, refined.fit_score);
  }
  result.is_placed_pose_hit = anchored_hit != nullptr;
  result.placed_fit_score = anchored_hit ? anchored_hit->fit_score : anchored_best_fit_score;
  result.best_other_fit_score = outside_hit ? outside_hit->fit_score : 0.0;

  const bool does_outside_beat_anchored =
      outside_hit != nullptr && (anchored_hit == nullptr || outside_hit->fit_score > anchored_hit->fit_score + parameters.move_fit_margin);
  if (does_outside_beat_anchored) {
    fill_answer(*outside_hit, placed, result);
    result.outcome = InitialPoseSearchOutcome::kFound;
    result.message = anchored_hit ? "a place outside the anchor radius fits the map better than the placed position by more than the margin"
                                  : "no hit within the anchor radius of the placed position; a place outside it did";
    return result;
  }
  if (anchored_hit != nullptr) {
    fill_answer(*anchored_hit, placed, result);
    result.is_answer_within_anchor = true;
    result.outcome = InitialPoseSearchOutcome::kFound;
    result.message = "a hit within the anchor radius of the placed position, and no place outside it beats it by the margin";
    return result;
  }
  result.inlier_ratio = best_inlier_ratio;
  result.outcome = InitialPoseSearchOutcome::kNotReached;
  result.message = "no pose reached the TRACKING criterion";
  return result;
}

// The coarse poses (best first, one per place) as the poses to start the refinement from.
std::vector<PoseCandidate> pick_starts(std::vector<CoarsePose> poses, const Eigen::Vector2d& placed_position,
                                       const InitialPoseSearchParameters& parameters) {
  std::vector<PoseCandidate> starts;
  for (const CoarsePose& pose : pick_refinement_candidates(std::move(poses), parameters.refinement_count, placed_position, parameters)) {
    starts.push_back({pose.position.x(), pose.position.y(), pose.yaw_rad});
  }
  return starts;
}

// The poses to refine around an anchored position: refinement_count inside the anchor radius, then refinement_count outside
// it (so that the anchored area is always looked at, however well a similar place outside it scores on the coarse grid).
std::vector<PoseCandidate> pick_anchored_starts(const std::vector<CoarsePose>& poses, const Eigen::Vector2d& placed_position,
                                                double anchor_radius_m, const InitialPoseSearchParameters& parameters) {
  std::vector<CoarsePose> inside;
  std::vector<CoarsePose> outside;
  for (const CoarsePose& pose : poses) {
    ((pose.position - placed_position).norm() <= anchor_radius_m ? inside : outside).push_back(pose);
  }
  std::vector<PoseCandidate> starts = pick_starts(std::move(inside), placed_position, parameters);
  const std::vector<PoseCandidate> outside_starts = pick_starts(std::move(outside), placed_position, parameters);
  starts.insert(starts.end(), outside_starts.begin(), outside_starts.end());
  return starts;
}

}  // namespace

std::vector<CoarsePose> pick_refinement_candidates(std::vector<CoarsePose> poses, std::size_t count,
                                                   const Eigen::Vector2d& placed_position,
                                                   const InitialPoseSearchParameters& parameters) {
  std::stable_sort(poses.begin(), poses.end(), [&placed_position](const CoarsePose& left, const CoarsePose& right) {
    if (left.score != right.score) return left.score > right.score;
    return (left.position - placed_position).squaredNorm() < (right.position - placed_position).squaredNorm();
  });
  std::vector<CoarsePose> picked;
  const auto is_new_place = [&](const CoarsePose& pose) {
    return std::none_of(picked.begin(), picked.end(), [&](const CoarsePose& earlier) {
      return is_same_position(pose.position, earlier.position, parameters);
    });
  };
  for (const CoarsePose& pose : poses) {
    if (picked.size() >= count) return picked;
    if (is_new_place(pose)) picked.push_back(pose);
  }
  const auto is_new_peak = [&](const CoarsePose& pose) {
    return std::none_of(picked.begin(), picked.end(), [&](const CoarsePose& earlier) {
      return is_same_peak(pose.position, pose.yaw_rad, earlier.position, earlier.yaw_rad, parameters);
    });
  };
  for (const CoarsePose& pose : poses) {
    if (picked.size() >= count) break;
    if (is_new_peak(pose)) picked.push_back(pose);
  }
  return picked;
}

InitialPoseSearchResult search_initial_pose(const PreparedTarget& target, const PointList& map_points,
                                            const PointList& scan_in_base, const PlacedPose& placed,
                                            const InitialPoseSearchParameters& parameters, const StopCheck& should_stop) {
  const Clock::time_point start = Clock::now();
  InitialPoseSearchResult result;
  result.has_placed_yaw = placed.yaw_rad.has_value();
  const auto finish = [&](InitialPoseSearchResult finished, InitialPoseSearchOutcome outcome, const std::string& message) {
    finished.outcome = outcome;
    if (!message.empty()) finished.message = message;
    finished.elapsed_sec = seconds_since(start);
    return finished;
  };
  const auto cannot_search = [&](const std::string& message) { return finish(result, InitialPoseSearchOutcome::kCannotSearch, message); };
  // Why the search ended early; the time limit leaves the placed pose where it is, whatever was found before.
  const auto stopped = [&](SearchStop stop, const std::string& stage) {
    if (stop == SearchStop::kCancelled) return finish(result, InitialPoseSearchOutcome::kCancelled, "cancelled during " + stage);
    result.is_time_limit_reached = true;
    return finish(result, InitialPoseSearchOutcome::kTimeLimit, "the time limit came during " + stage);
  };

  if (!are_parameters_valid(parameters)) return cannot_search("invalid initial pose search parameters");
  if (!std::isfinite(placed.x) || !std::isfinite(placed.y) || (placed.yaw_rad && !std::isfinite(*placed.yaw_rad))) {
    return cannot_search("the placed pose is not finite");
  }
  if (placed.anchor_radius_m && !(std::isfinite(*placed.anchor_radius_m) && *placed.anchor_radius_m > 0.0)) {
    return cannot_search("the anchor radius is not a positive finite number");
  }
  if (!target.is_valid()) return cannot_search("not enough map points near the placed position");
  InitialPoseSearchParameters search_parameters = parameters;
  search_parameters.evaluation.matcher.max_iterations = parameters.refinement_max_iterations;
  const double scan_ground_in_base_m = estimate_ground_height(scan_in_base, Eigen::Vector2d::Zero()).value_or(0.0);
  const PointList structure_points = select_structure_points(scan_in_base, scan_ground_in_base_m, parameters);
  if (structure_points.size() < kMinimumStructurePointCount) {
    return cannot_search("the scan has too few points above the ground to search with");
  }
  if (const SearchStop stop = should_stop(); stop != SearchStop::kContinue) return stopped(stop, "the preparation");

  const Eigen::Vector2d center(placed.x, placed.y);
  const std::optional<OccupancyGrid> grid =
      OccupancyGrid::build(map_points, center, parameters.radius_m + parameters.coarse_range_m, parameters);
  if (!grid) return cannot_search("the map near the placed position is empty or too tall for the occupancy grid");
  // The heights come from the map near the search area only (the target is 100 m around, a scan of every cell of it is slow).
  const double height_crop_radius_m = parameters.radius_m + kBaseHeightCellSizeM + kPoseEvaluationHeightRadiusM;
  BaseHeightEstimator base_heights(crop_points_near(map_points, center, height_crop_radius_m), scan_ground_in_base_m);
  const SearchContext context{target, scan_in_base, *grid, structure_points, base_heights, search_parameters, scan_ground_in_base_m, center};

  std::vector<CoarsePose> coarse_poses;
  const SearchStop coarse_stop = score_grid(context, should_stop, coarse_poses);
  result.coarse_pose_count = coarse_poses.size();
  if (coarse_stop != SearchStop::kContinue) return stopped(coarse_stop, "the coarse search");
  if (coarse_poses.empty()) return cannot_search("no pose of the search area has map points near it");

  // The anchor radius only counts without a yaw (a placed yaw has its own placed pose to refine).
  const bool is_anchored = !placed.yaw_rad && placed.anchor_radius_m.has_value();
  const double anchor_radius_m = is_anchored ? *placed.anchor_radius_m : 0.0;
  RefinementTally tally;
  // The placed pose itself (there is none without a placed yaw).
  std::vector<PoseCandidate> placed_starts;
  if (placed.yaw_rad) placed_starts.push_back({placed.x, placed.y, *placed.yaw_rad});
  const std::vector<RefinedPose> placed_refinements = refine_starts(context, placed_starts, should_stop, tally);
  const std::vector<PoseCandidate> other_starts = is_anchored
                                                      ? pick_anchored_starts(coarse_poses, center, anchor_radius_m, parameters)
                                                      : pick_starts(std::move(coarse_poses), center, parameters);
  std::vector<RefinedPose> other_refinements;
  if (tally.stop == SearchStop::kContinue) other_refinements = refine_starts(context, other_starts, should_stop, tally);
  result.refined_pose_count = tally.refined_pose_count;
  result.inlier_ratio = tally.best_inlier_ratio;
  if (tally.stop != SearchStop::kContinue) return stopped(tally.stop, "the refinement");
  // GICP is not interrupted: a deadline that passed during the last one still counts as the time limit.
  if (const SearchStop stop = should_stop(); stop != SearchStop::kContinue) return stopped(stop, "the last refinement");

  InitialPoseSearchResult decided =
      is_anchored ? decide_around_anchor(other_refinements, placed, anchor_radius_m, parameters, tally.best_inlier_ratio, result)
                      : decide(placed_refinements, other_refinements, placed, parameters, tally.best_inlier_ratio, result);
  return finish(decided, decided.outcome, "");
}

InitialPoseSearchResult search_initial_pose(const PreparedTarget& target, const PointList& map_points,
                                            const PointList& scan_in_base, const PlacedPose& placed,
                                            const InitialPoseSearchParameters& parameters, Clock::time_point deadline,
                                            const std::atomic<bool>& is_cancelled) {
  const StopCheck should_stop = [deadline, &is_cancelled]() {
    if (is_cancelled.load()) return SearchStop::kCancelled;
    return Clock::now() >= deadline ? SearchStop::kTimeLimit : SearchStop::kContinue;
  };
  return search_initial_pose(target, map_points, scan_in_base, placed, parameters, should_stop);
}

}  // namespace lightnav_localization
