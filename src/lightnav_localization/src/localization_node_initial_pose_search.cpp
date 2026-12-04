// Issue #141: ~/set_initial_pose looks for the real pose around the placed one. See the declarations in
// localization_node.hpp. The search itself is the ROS-free search_initial_pose (initial_pose_search.cpp); this file
// is the plumbing: when to start, the worker thread, applying the answer, the status text.

#include <chrono>
#include <cmath>
#include <exception>
#include <future>
#include <memory>
#include <string>
#include <system_error>
#include <utility>

#include <diagnostic_msgs/msg/key_value.hpp>

#include "lightnav_localization/localization_node.hpp"
#include "lightnav_localization/text_format.hpp"

namespace lightnav_localization {
namespace {

// A scan older than this (node clock) no longer shows where the robot is (the same limit as the evaluation).
constexpr double kInitialPoseSearchScanMaxAgeSec = 1.0;
// How long the last search stays in last_error. The diagnostics keep its values.
constexpr double kInitialPoseSearchNoteHoldSec = 30.0;
constexpr double kDegreesPerRadian = 57.29577951308232;

double yaw_of_pose(const Eigen::Isometry3d& pose) { return std::atan2(pose.linear()(1, 0), pose.linear()(0, 0)); }

const char* outcome_name(InitialPoseSearchOutcome outcome) {
  switch (outcome) {
    case InitialPoseSearchOutcome::kFound:
      return "found";
    case InitialPoseSearchOutcome::kKeptPlaced:
      return "kept_placed";
    case InitialPoseSearchOutcome::kNotReached:
      return "not_reached";
    case InitialPoseSearchOutcome::kTimeLimit:
      return "time_limit";
    case InitialPoseSearchOutcome::kCancelled:
      return "cancelled";
    case InitialPoseSearchOutcome::kCannotSearch:
      return "cannot_search";
  }
  return "unknown";
}

}  // namespace

double LocalizationNode::effective_initial_pose_search_inlier_ratio_min() const {
  return initial_pose_search_inlier_ratio_min_ > 0.0 ? initial_pose_search_inlier_ratio_min_
                                                     : localizer_parameters_.map_matcher.inlier_ratio_min;
}

bool LocalizationNode::has_fresh_evaluation_scan() const {
  if (!latest_evaluation_scan_) return false;
  return get_clock()->now().seconds() - latest_evaluation_scan_stamp_sec_ <= kInitialPoseSearchScanMaxAgeSec;
}

std::optional<Eigen::Isometry3d> LocalizationNode::odometry_at_stamp(double stamp_sec) const {
  return alignment_odom_buffer_.interpolate(stamp_sec);
}

void LocalizationNode::begin_initial_pose_search() {
  is_initial_pose_search_pending_ = true;
  ++initial_pose_search_request_id_;
  initial_pose_search_note_.clear();
  initial_pose_search_scan_odometry_.reset();  // of the scan of a worker of this request, once one starts
  initial_pose_search_deadline_ = std::chrono::steady_clock::now() +
                                  std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                      std::chrono::duration<double>(initial_pose_search_time_limit_sec_));
  maybe_start_initial_pose_search();
}

void LocalizationNode::cancel_initial_pose_search() {
  is_initial_pose_search_pending_ = false;
  is_initial_pose_search_from_gnss_ = false;  // 取り消された探索は失敗には数えない（ビューアが置き直したときなど）
  ++initial_pose_search_request_id_;
  if (initial_pose_search_cancel_flag_) initial_pose_search_cancel_flag_->store(true);
}

void LocalizationNode::maybe_start_initial_pose_search() {
  if (!is_initial_pose_search_pending_ || is_initial_pose_search_running()) return;
  if (pose_evaluation_future_.valid()) return;  // one worker at a time: the robot's CPU is small
  if (!initial_position_) return;
  if (map_points_.empty()) {
    InitialPoseSearchResult result;
    result.message = "no prior map is loaded";
    finish_initial_pose_search(result);
    return;
  }
  if (!has_fresh_evaluation_scan()) return;
  if (std::chrono::steady_clock::now() >= initial_pose_search_deadline_) return;  // poll_initial_pose_search gives up

  // GNSS の fix が始めた探索は、アンカー半径も渡す（半径の内側の当たりを「置いた姿勢と同じ」に扱わせる）。
  std::optional<double> anchor_radius_m;
  if (is_initial_pose_search_from_gnss_) anchor_radius_m = gnss_auto_init_anchor_radius_m_;
  const PlacedPose placed{initial_position_->x(), initial_position_->y(), initial_yaw_, anchor_radius_m};
  const Eigen::Vector2d placed_position(placed.x, placed.y);
  // The same rule as the evaluation: the target of the prior map is kept until the pose moves away from its centre.
  const bool can_reuse_target =
      pose_evaluation_target_ && pose_evaluation_target_generation_ == map_generation_ &&
      (placed_position - pose_evaluation_target_center_).norm() < localizer_parameters_.map_submap_rebuild_distance_m;
  // One pass over the map on this thread (a few ms for a million points): the worker must not read map_points_, which
  // reload_map / use_map replace. The search needs the points even when the target is reused.
  PoseEvaluationMapCrop crop = crop_map_for_pose_evaluation(map_points_, placed_position, true);
  const PreparedTarget reused_target = can_reuse_target ? *pose_evaluation_target_ : PreparedTarget();
  InitialPoseSearchParameters parameters = initial_pose_search_parameters_;
  parameters.evaluation.matcher = localizer_parameters_.map_matcher;
  parameters.evaluation.matcher.inlier_ratio_min = effective_initial_pose_search_inlier_ratio_min();
  parameters.evaluation.scan_voxel_size_m = localizer_parameters_.voxel_size_m;
  const std::shared_ptr<const PointList> scan = latest_evaluation_scan_;
  const std::chrono::steady_clock::time_point deadline = initial_pose_search_deadline_;
  const std::function<void()> hook = initial_pose_search_hook_for_test_;
  const auto cancel_flag = std::make_shared<std::atomic<bool>>(false);

  try {
    initial_pose_search_future_ = std::async(
        std::launch::async,
        [crop = std::move(crop), reused_target, can_reuse_target, scan, placed, parameters, deadline, hook, cancel_flag]() {
          if (hook) hook();
          InitialPoseSearchOutput output;
          output.target_center = Eigen::Vector2d(placed.x, placed.y);
          output.is_reused_target = can_reuse_target;
          try {
            output.target =
                can_reuse_target ? reused_target : PreparedTarget(crop.target_points, parameters.evaluation.matcher);
            output.result = search_initial_pose(output.target, crop.target_points, *scan, placed, parameters, deadline, *cancel_flag);
          } catch (const std::exception& exception) {
            output.result = InitialPoseSearchResult{};
            output.result.message = std::string("the search failed: ") + exception.what();
          }
          return output;
        });
  } catch (const std::system_error& error) {
    InitialPoseSearchResult result;
    result.message = std::string("the search could not start: ") + error.what();
    finish_initial_pose_search(result);
    return;
  }
  initial_pose_search_cancel_flag_ = cancel_flag;
  initial_pose_search_future_request_id_ = initial_pose_search_request_id_;
  initial_pose_search_future_map_generation_ = map_generation_;
  initial_pose_search_scan_stamp_sec_ = latest_evaluation_scan_stamp_sec_;
  initial_pose_search_scan_odometry_ = odometry_at_stamp(latest_evaluation_scan_stamp_sec_);
  RCLCPP_INFO(get_logger(), "initial pose search: around (%.2f, %.2f), radius %.1f m, whole circle of yaw, time limit %.1f s",
              placed.x, placed.y, parameters.radius_m, initial_pose_search_time_limit_sec_);
}

void LocalizationNode::poll_initial_pose_search() {
  if (initial_pose_search_future_.valid()) {
    if (initial_pose_search_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      InitialPoseSearchOutput output = initial_pose_search_future_.get();
      initial_pose_search_future_ = std::future<InitialPoseSearchOutput>();
      const bool is_map_current = initial_pose_search_future_map_generation_ == map_generation_;
      if (!output.is_reused_target && output.target.is_valid() && is_map_current) {
        pose_evaluation_target_ = output.target;
        pose_evaluation_target_center_ = output.target_center;
        pose_evaluation_target_generation_ = map_generation_;
      }
      const bool is_current = is_initial_pose_search_pending_ && is_map_current &&
                              initial_pose_search_future_request_id_ == initial_pose_search_request_id_;
      if (is_current) {
        finish_initial_pose_search(output.result);
        return;
      }
      // An answer to an older pose or map: dropped; a newer pending search starts below.
    } else {
      return;
    }
  }
  if (!is_initial_pose_search_pending_) return;
  maybe_start_initial_pose_search();
  if (is_initial_pose_search_pending_ && !is_initial_pose_search_running() &&
      std::chrono::steady_clock::now() >= initial_pose_search_deadline_) {
    InitialPoseSearchResult result;
    result.outcome = InitialPoseSearchOutcome::kTimeLimit;
    result.message = "no usable scan came within the time limit";
    finish_initial_pose_search(result);
  }
}

std::optional<Eigen::Isometry3d> LocalizationNode::motion_since_initial_pose_search_scan() const {
  if (!initial_pose_search_scan_odometry_ || !has_wheel_odom_) return std::nullopt;
  return initial_pose_search_scan_odometry_->inverse() * last_odom_to_base_;
}

void LocalizationNode::finish_initial_pose_search(const InitialPoseSearchResult& result) {
  const bool is_from_gnss = is_initial_pose_search_from_gnss_;
  is_initial_pose_search_pending_ = false;
  is_initial_pose_search_from_gnss_ = false;
  last_initial_pose_search_result_ = result;
  initial_pose_search_note_until_ = std::chrono::steady_clock::now() +
                                    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                        std::chrono::duration<double>(kInitialPoseSearchNoteHoldSec));
  const std::string effort = std::to_string(result.coarse_pose_count) + " coarse and " +
                             std::to_string(result.refined_pose_count) + " refined poses in " +
                             format_fixed(result.elapsed_sec, 2) + " s";
  if (is_from_gnss) {
    // GNSS が始めた探索は、置いた姿勢が無い。当たったときだけ始め、それ以外は何も置かない（置いた姿勢のまま始めない）。
    finish_gnss_auto_initialization(result);
  } else if (result.is_found() && initial_position_) {
    apply_found_initial_pose(result, effort);
  } else if (result.outcome == InitialPoseSearchOutcome::kKeptPlaced && initial_position_ && initial_yaw_) {
    keep_placed_initial_pose(result, effort);
  } else {
    keep_placed_pose_after_failed_search(result, effort);
  }
  // Without a yaw (a placed position only) and no yaw from the search, the existing yaw alignment takes over at the
  // placed position.
  try_start_initialization();
  publish_status();
}

std::string LocalizationNode::describe_initial_pose_search_fit(const InitialPoseSearchResult& result) const {
  return "fit " + format_fixed(result.fit_score, 3) + " (placed pose " + format_fixed(result.placed_fit_score, 3) +
         (result.is_placed_pose_hit ? ", reaches the criterion" : ", does not reach the criterion") + "; best other place " +
         format_fixed(result.best_other_fit_score, 3) + "; margin " + format_fixed(initial_pose_search_parameters_.move_fit_margin, 2) +
         "), inlier ratio " + format_fixed(result.inlier_ratio, 2) + " (criterion " +
         format_fixed(effective_initial_pose_search_inlier_ratio_min(), 2) + ")";
}

// 探索が見つけた姿勢を初期姿勢にする（スキャンの時刻から今までの車輪 odom の進みを掛けてから）。置いた姿勢の探索と GNSS の自動の初期化が使う。
std::string LocalizationNode::adopt_found_initial_pose(const InitialPoseSearchResult& result) {
  Eigen::Isometry3d found = Eigen::Isometry3d::Identity();
  found.translation() = Eigen::Vector3d(result.pose.x, result.pose.y, result.height_m);
  found.linear() = Eigen::AngleAxisd(result.pose.yaw_rad, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  // The pose was found for the scan, which is older than now (the wait for the scan and the search take seconds, and
  // a rosbag keeps playing): carry it to the present by the wheel odometry since the scan.
  std::string carried_text;
  if (const std::optional<Eigen::Isometry3d> motion_since_scan = motion_since_initial_pose_search_scan()) {
    found = found * *motion_since_scan;
    carried_text = ", started at (" + format_fixed(found.translation().x(), 2) + ", " + format_fixed(found.translation().y(), 2) +
                   ") after carrying it " + format_fixed(motion_since_scan->translation().head<2>().norm(), 2) +
                   " m by the wheel odometry since the scan";
  }
  initial_position_ = found.translation();
  initial_yaw_ = yaw_of_pose(found);
  initial_position_from_gps_ = false;
  return carried_text;
}

// Starts from another place that fits the map better than the placed pose (or the placed pose did not reach the criterion).
// A success is not an error: it goes to the log and the diagnostics, not to last_error.
void LocalizationNode::apply_found_initial_pose(const InitialPoseSearchResult& result, const std::string& effort) {
  const std::string carried_text = adopt_found_initial_pose(result);
  // How far the search moved the placed pose is the search's own (at the time of the scan, before the robot's own motion
  // is added). Without a placed yaw there is no turn to report.
  const std::string turned_text =
      result.has_placed_yaw ? " and " + format_fixed(result.turned_rad * kDegreesPerRadian, 0) + " deg" : " (the yaw was not placed)";
  RCLCPP_INFO(get_logger(),
              "initial pose search: moved the placed pose to another place that fits better, %s m%s from the placed pose, to (%.2f, %.2f), yaw %.3f rad: %s; %s%s",
              format_fixed(result.moved_m, 1).c_str(), turned_text.c_str(), result.pose.x, result.pose.y, result.pose.yaw_rad,
              describe_initial_pose_search_fit(result).c_str(), effort.c_str(), carried_text.c_str());
}

// The placed pose is the pose of the robot when it was placed, about the time of the scan that the search matched. The
// robot may have moved since (a rosbag keeps playing while the search runs): a placed pose that stays is carried by the
// wheel odometry since the scan, like a pose that was found.
void LocalizationNode::carry_placed_pose_to_present(double yaw_rad) {
  if (!initial_position_) return;
  Eigen::Isometry3d placed_pose = Eigen::Isometry3d::Identity();
  placed_pose.translation() = *initial_position_;
  placed_pose.linear() = Eigen::AngleAxisd(yaw_rad, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  if (const std::optional<Eigen::Isometry3d> motion_since_scan = motion_since_initial_pose_search_scan()) {
    placed_pose = placed_pose * *motion_since_scan;
  }
  initial_position_ = Eigen::Vector3d(placed_pose.translation().x(), placed_pose.translation().y(), initial_position_->z());
  initial_yaw_ = yaw_of_pose(placed_pose);
}

// The placed pose reaches the criterion and no other place beats it by the margin: it stays as it was placed (#138), carried
// to the present. A success: the log and the diagnostics only.
void LocalizationNode::keep_placed_initial_pose(const InitialPoseSearchResult& result, const std::string& effort) {
  carry_placed_pose_to_present(*initial_yaw_);
  RCLCPP_INFO(get_logger(), "initial pose search: kept the placed pose (no other place beats it); %s; %s",
              describe_initial_pose_search_fit(result).c_str(), effort.c_str());
}

std::string LocalizationNode::describe_initial_pose_search_failure(const InitialPoseSearchResult& result) const {
  if (result.outcome == InitialPoseSearchOutcome::kNotReached) {
    return "no pose reached the inlier ratio " + format_fixed(effective_initial_pose_search_inlier_ratio_min(), 2) + " (best " +
           format_fixed(result.inlier_ratio, 2) + ")";
  }
  if (result.outcome == InitialPoseSearchOutcome::kTimeLimit) {
    return result.message + " (limit " + format_fixed(initial_pose_search_time_limit_sec_, 1) + " s)";
  }
  return result.message;
}

// No hit, the time limit, no scan, outside the map: the placed pose stays. This is the case that someone should look at, so
// it is in last_error for a while.
void LocalizationNode::keep_placed_pose_after_failed_search(const InitialPoseSearchResult& result, const std::string& effort) {
  const std::string reason = describe_initial_pose_search_failure(result);
  initial_pose_search_note_ = "initial pose search: kept the placed pose (" + reason + ")";
  if (initial_yaw_) carry_placed_pose_to_present(*initial_yaw_);  // without a yaw the existing yaw alignment decides
  RCLCPP_WARN(get_logger(), "%s; %s", initial_pose_search_note_.c_str(), effort.c_str());
}

void LocalizationNode::abort_initial_pose_search() {
  // GNSS が始めた探索の位置（アンテナ、yaw 無し）は置いた位置ではない。残すと、再び activate したときに yaw 合わせが
  // 勝手に走り、GNSS の試し直しも「初期位置がある」で止まる。ビューアが置いた位置は消さない。
  if (is_initial_pose_search_from_gnss_) {
    initial_position_.reset();
    initial_yaw_.reset();
  }
  cancel_initial_pose_search();  // before the wait: the worker ends at its next check instead of at its deadline
  if (initial_pose_search_future_.valid()) {
    initial_pose_search_future_.wait();
    initial_pose_search_future_ = std::future<InitialPoseSearchOutput>();
  }
}

void LocalizationNode::add_initial_pose_search_status_values(diagnostic_msgs::msg::DiagnosticStatus& status) const {
  const auto add = [&status](const std::string& key, const std::string& value) {
    diagnostic_msgs::msg::KeyValue entry;
    entry.key = key;
    entry.value = value;
    status.values.push_back(entry);
  };
  add("initial_pose_search_enabled", is_initial_pose_search_enabled_ ? "true" : "false");
  add("initial_pose_search_pending", is_initial_pose_search_pending_ ? "true" : "false");
  if (!last_initial_pose_search_result_) return;
  const InitialPoseSearchResult& result = *last_initial_pose_search_result_;
  add("initial_pose_search_result", outcome_name(result.outcome));
  add("initial_pose_search_inlier_ratio", format_fixed(result.inlier_ratio, 3));
  add("initial_pose_search_placed_pose_hit", result.is_placed_pose_hit ? "true" : "false");
  add("initial_pose_search_placed_fit_score", format_fixed(result.placed_fit_score, 3));
  add("initial_pose_search_best_other_fit_score", format_fixed(result.best_other_fit_score, 3));
  add("initial_pose_search_fit_margin", format_fixed(initial_pose_search_parameters_.move_fit_margin, 3));
  add("initial_pose_search_seconds", format_fixed(result.elapsed_sec, 3));
  add("initial_pose_search_coarse_poses", std::to_string(result.coarse_pose_count));
  add("initial_pose_search_refined_poses", std::to_string(result.refined_pose_count));
  if (result.is_found()) {
    add("initial_pose_search_moved_m", format_fixed(result.moved_m, 3));
    if (result.has_placed_yaw) add("initial_pose_search_turned_deg", format_fixed(result.turned_rad * kDegreesPerRadian, 1));
    add("initial_pose_search_x", format_fixed(result.pose.x, 3));
    add("initial_pose_search_y", format_fixed(result.pose.y, 3));
    add("initial_pose_search_yaw_rad", format_fixed(result.pose.yaw_rad, 4));
  }
}

}  // namespace lightnav_localization
