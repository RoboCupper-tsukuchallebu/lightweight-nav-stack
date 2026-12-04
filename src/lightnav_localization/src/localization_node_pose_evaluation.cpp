// Issue #140: ~/evaluate_initial_pose of LocalizationNode. Read-only: it never changes the state, the estimate,
// the odometry or the map. The refinement runs on a worker thread that only reads copies made here, so the
// single-threaded executor keeps serving the wheel, the scans and the TF while it runs (about 1 s on the robot).

#include <chrono>
#include <cmath>
#include <exception>
#include <future>
#include <memory>
#include <string>
#include <system_error>
#include <utility>

#include "lightnav_localization/localization_node.hpp"

namespace lightnav_localization {
namespace {

// A scan older than this (node clock) no longer shows where the robot is.
constexpr double kPoseEvaluationScanMaxAgeSec = 1.0;

}  // namespace

std::string LocalizationNode::pose_evaluation_refusal(const EvaluatePose::Request& request) const {
  if (!is_active()) return "localization node is not active";
  if (is_mapping()) return "evaluate_initial_pose is not available in mapping mode";
  if (pose_evaluation_future_.valid() || is_initial_pose_search_running()) return "busy";
  if (!std::isfinite(request.x) || !std::isfinite(request.y) || !std::isfinite(request.yaw)) {
    return "x, y and yaw must be finite";
  }
  if (map_points_.empty()) return "no prior map is loaded";
  if (!latest_evaluation_scan_) return "no deskewed scan yet (waiting for the scan, the wheel odometry and the TF)";
  const double scan_age_sec = get_clock()->now().seconds() - latest_evaluation_scan_stamp_sec_;
  if (scan_age_sec > kPoseEvaluationScanMaxAgeSec) {
    return "the latest deskewed scan is " + std::to_string(scan_age_sec) + " s old";
  }
  return "";
}

void LocalizationNode::handle_evaluate_initial_pose(const std::shared_ptr<rmw_request_id_t> request_header,
                                                    const std::shared_ptr<EvaluatePose::Request> request) {
  const std::string refusal = pose_evaluation_refusal(*request);
  if (!refusal.empty()) {
    EvaluatePose::Response response;
    response.success = false;
    response.message = refusal;
    send_pose_evaluation_response(*request_header, response);
    return;
  }

  const PoseCandidate candidate{request->x, request->y, request->yaw};
  const Eigen::Vector2d candidate_position(request->x, request->y);
  // The Localizer keeps its prior-map target until the estimate moves map_submap_rebuild_distance_m away from
  // its centre; the evaluation reuses its own target on the same rule.
  const bool can_reuse_target =
      pose_evaluation_target_ && pose_evaluation_target_generation_ == map_generation_ &&
      (candidate_position - pose_evaluation_target_center_).norm() <
          localizer_parameters_.map_submap_rebuild_distance_m;
  // One pass over the map on this thread (a few ms for a million points): the worker must not read map_points_,
  // which reload_map / use_map replace.
  PoseEvaluationMapCrop crop = crop_map_for_pose_evaluation(map_points_, candidate_position, !can_reuse_target);
  const PreparedTarget reused_target = can_reuse_target ? *pose_evaluation_target_ : PreparedTarget();
  PoseEvaluationParameters parameters;
  parameters.matcher = localizer_parameters_.map_matcher;
  parameters.scan_voxel_size_m = localizer_parameters_.voxel_size_m;
  std::shared_ptr<const PointList> scan = latest_evaluation_scan_;
  std::function<void()> hook = pose_evaluation_hook_for_test_;

  try {
    pose_evaluation_future_ = std::async(
        std::launch::async,
        [crop = std::move(crop), reused_target, can_reuse_target, scan, candidate, parameters, hook]() {
          if (hook) hook();
          PoseEvaluationOutput output;
          output.target_center = Eigen::Vector2d(candidate.x, candidate.y);
          output.is_reused_target = can_reuse_target;
          try {
            output.target = can_reuse_target ? reused_target : PreparedTarget(crop.target_points, parameters.matcher);
            const std::optional<double> start_height =
                estimate_candidate_base_height(crop.height_points, Eigen::Vector2d(candidate.x, candidate.y), *scan);
            if (!start_height) {
              output.result.message = "not enough map points within " +
                                       std::to_string(kPoseEvaluationHeightRadiusM) + " m of (x, y)";
              return output;
            }
            output.result = evaluate_pose_candidate(output.target, *scan, candidate, *start_height, parameters);
          } catch (const std::exception& exception) {
            output.result = PoseEvaluationResult{};
            output.result.message = std::string("evaluation failed: ") + exception.what();
          }
          return output;
        });
  } catch (const std::system_error& error) {
    EvaluatePose::Response response;
    response.success = false;
    response.message = std::string("evaluation could not start: ") + error.what();
    send_pose_evaluation_response(*request_header, response);
    return;
  }
  pose_evaluation_request_header_ = request_header;
  pose_evaluation_map_generation_ = map_generation_;
}

void LocalizationNode::send_pose_evaluation_response(rmw_request_id_t request_header,
                                                     EvaluatePose::Response response) {
  if (!evaluate_initial_pose_service_) return;
  try {
    evaluate_initial_pose_service_->send_response(request_header, response);
  } catch (const std::exception& exception) {
    // The client may be gone (it timed out); nothing else depends on this answer.
    RCLCPP_WARN(get_logger(), "evaluate_initial_pose: could not send the response: %s", exception.what());
  }
}

void LocalizationNode::poll_pose_evaluation() {
  if (!pose_evaluation_future_.valid()) return;
  if (pose_evaluation_future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
  PoseEvaluationOutput output = pose_evaluation_future_.get();
  const std::shared_ptr<rmw_request_id_t> request_header = std::move(pose_evaluation_request_header_);
  pose_evaluation_request_header_.reset();

  EvaluatePose::Response response;
  if (pose_evaluation_map_generation_ != map_generation_) {
    response.success = false;
    response.message = "the map changed during the evaluation";
  } else {
    if (!output.is_reused_target && output.target.is_valid()) {
      pose_evaluation_target_ = output.target;
      pose_evaluation_target_center_ = output.target_center;
      pose_evaluation_target_generation_ = map_generation_;
    }
    const PoseEvaluationResult& result = output.result;
    response.success = result.success;
    response.message = result.message;
    response.inlier_ratio = static_cast<float>(result.inlier_ratio);
    response.refined_dx = static_cast<float>(result.refined_dx_m);
    response.refined_dy = static_cast<float>(result.refined_dy_m);
    response.refined_dyaw = static_cast<float>(result.refined_dyaw_rad);
    response.would_track = result.would_track;
  }
  if (request_header) send_pose_evaluation_response(*request_header, response);
}

void LocalizationNode::abort_pose_evaluation(const std::string& reason) {
  if (!pose_evaluation_future_.valid()) return;
  pose_evaluation_future_.wait();
  pose_evaluation_future_ = std::future<PoseEvaluationOutput>();
  const std::shared_ptr<rmw_request_id_t> request_header = std::move(pose_evaluation_request_header_);
  pose_evaluation_request_header_.reset();
  if (!request_header) return;
  EvaluatePose::Response response;
  response.success = false;
  response.message = reason;
  send_pose_evaluation_response(*request_header, response);
}

}  // namespace lightnav_localization
