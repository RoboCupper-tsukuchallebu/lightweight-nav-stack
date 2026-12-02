#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

#include "lightnav_controller/types.hpp"

namespace lightnav_controller {

// Inflated occupancy grid in base_link (nav_msgs/OccupancyGrid layout: row
// major, cell (column, row) covers origin + [column, column + 1) * resolution).
struct LocalGrid {
  std::size_t width_cells{0};
  std::size_t height_cells{0};
  double resolution_m{0.1};
  double origin_x_m{0.0};
  double origin_y_m{0.0};
  std::vector<std::int8_t> cells;  // 0 free, >= occupied_threshold occupied

  // A point outside the grid is treated as free: nothing is known there and
  // the obstacle monitor already stops the robot on its own stop zone.
  bool isOccupiedInBody(double body_x_m, double body_y_m) const;
};

struct AvoidParameters {
  double v_avoid_mps{0.25};
  double w_max_rps{0.4};
  int arc_candidate_count{15};
  double arc_length_m{2.0};
  double arc_step_m{0.1};
  double max_path_deviation_m{std::numeric_limits<double>::quiet_NaN()};
  double w_path{1.0};
  double w_heading{0.5};
  double w_smooth{0.2};
  double avoid_trigger_m{2.5};
  double avoid_release_m{3.0};
  double rejoin_distance_m{0.5};
  double avoid_release_hold_s{1.0};
  double stuck_timeout_s{10.0};
  double stuck_rotate_after_s{2.0};
  double w_rotate_rps{0.3};
  double goal_tolerance_m{0.3};
  double k_end_per_s{0.5};
  // Two-segment candidates (read-only after construction). When enabled and no
  // single arc is feasible, candidates whose first segment is the arc prefix of
  // length arc_length_m - arc_second_segment_length_m and whose second segment
  // is straight or has the opposite curvature are tried. The total length stays
  // arc_length_m. Requires 0 < arc_second_segment_length_m < arc_length_m.
  bool arc_second_segment_enabled{false};
  double arc_second_segment_length_m{0.4};
};

struct ArcCandidate {
  double curvature_per_m{0.0};
  bool is_feasible{false};
  double score{0.0};
  const char* rejection_reason{""};
  // Two-segment candidate: curvature_per_m applies for first_segment_length_m,
  // then second_curvature_per_m for second_segment_length_m. The command always
  // uses the first curvature. Single arcs keep has_second_segment false.
  bool has_second_segment{false};
  double first_segment_length_m{0.0};
  double second_curvature_per_m{0.0};
  double second_segment_length_m{0.0};
};

// Position on an arc in the robot body frame.
Point2D arcPointInBody(double curvature_per_m, double arc_length_m);

// Position travelled_m along the candidate (single arc or two segments).
Point2D candidatePointInBody(const ArcCandidate& candidate, double travelled_m);

// Length of the candidate; single arcs use single_arc_length_m.
double candidateLengthM(const ArcCandidate& candidate, double single_arc_length_m);

// True when both describe the same single arc or the same two-segment shape.
bool isSameCandidate(const ArcCandidate& first, const ArcCandidate& second);

// Pure function: scores every candidate arc. Single arcs come first, followed by
// the two-segment candidates when arc_second_segment_enabled. Infeasible when a sample hits an
// occupied cell or the end point is farther than max_path_deviation_m from the
// path. The grid is in the body frame, the path and pose in the map frame.
std::vector<ArcCandidate> evaluateArcCandidates(const LocalGrid& grid, const Pose2D& pose,
                                                const std::vector<Point2D>& path_points,
                                                std::size_t closest_index,
                                                double previous_curvature_per_m,
                                                const AvoidParameters& parameters);

// Lowest-score feasible single arc; when none is feasible, the lowest-score
// feasible two-segment candidate; nullopt when none is feasible.
std::optional<ArcCandidate> selectBestCandidate(const std::vector<ArcCandidate>& candidates);

struct AvoidContext {
  Pose2D pose;
  const std::vector<Point2D>& path_points;
  std::size_t closest_index{0};
  bool is_grid_fresh{false};
  const LocalGrid* grid{nullptr};
  double now_s{0.0};
  double remaining_distance_m{std::numeric_limits<double>::infinity()};
  bool is_stop_zone_occupied{false};
  bool is_obstacle_status_fresh{true};
};

// Priority 1 layer.
class AvoidLayer {
 public:
  AvoidLayer() = default;
  AvoidLayer(const AvoidLayer&) = delete;
  AvoidLayer& operator=(const AvoidLayer&) = delete;
  virtual ~AvoidLayer() = default;

  virtual LayerOutput compute(const AvoidContext& context) = 0;
};

// Never asserts; used by tests that only exercise the follow layer.
class NullAvoidLayer final : public AvoidLayer {
 public:
  LayerOutput compute(const AvoidContext&) override { return LayerOutput{}; }
};

// Candidate-arc avoidance with trigger/release hysteresis and stuck detection.
// Asserts with reason kBlocked while no arc is feasible, kStuck after
// stuck_timeout_s of waiting.
class ArcAvoidLayer final : public AvoidLayer {
 public:
  explicit ArcAvoidLayer(const AvoidParameters& parameters);
  void updateParameters(const AvoidParameters& parameters) { parameters_ = parameters; }

  LayerOutput compute(const AvoidContext& context) override;

  bool isAvoiding() const { return is_avoiding_; }
  void resetWaiting() { waiting_since_s_.reset(); }
  // Keeps the current waiting start through an expected interruption that ends before until_s
  // (the stale report after the obstacle memory clear, during which the grid is also missing),
  // so STUCK and its rotation are not delayed by it. The next wait before until_s resumes from
  // the kept start without flipping the rotation direction; after until_s it is dropped.
  void holdWaitingUntil(double until_s);
  const std::vector<ArcCandidate>& candidates() const { return candidates_; }
  const std::optional<ArcCandidate>& selectedCandidate() const { return selected_candidate_; }

 private:
  void reset();
  bool isPathEndOccupied(const LocalGrid& grid, const AvoidContext& context) const;
  LayerOutput makeWaiting(double now_s, StopReason reason);

  std::vector<ArcCandidate> candidates_;
  std::optional<ArcCandidate> selected_candidate_;
  AvoidParameters parameters_;
  bool is_avoiding_{false};
  std::optional<double> release_since_s_;
  std::optional<double> waiting_since_s_;
  std::optional<double> held_waiting_since_s_;
  double hold_until_s_{0.0};
  double previous_curvature_per_m_{0.0};
  double rotation_sign_{-1.0};
};

}  // namespace lightnav_controller
