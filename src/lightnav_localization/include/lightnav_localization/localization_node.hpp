#pragma once

#include <chrono>

#include <Eigen/Geometry>
#include <builtin_interfaces/msg/time.hpp>
#include <atomic>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <lightnav_msgs/msg/localization_status.hpp>
#include <lightnav_msgs/srv/evaluate_pose.hpp>
#include <lightnav_msgs/srv/save_map.hpp>
#include <lightnav_msgs/srv/set_initial_pose.hpp>
#include <lightnav_msgs/srv/use_map.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include "lightnav_localization/gps_input.hpp"
#include "lightnav_localization/gyro_yaw.hpp"
#include "lightnav_localization/initial_alignment.hpp"
#include "lightnav_localization/initial_pose_search.hpp"
#include "lightnav_localization/localizer.hpp"
#include "lightnav_localization/map_builder.hpp"
#include "lightnav_localization/map_metadata.hpp"
#include "lightnav_localization/pcd_io.hpp"
#include "lightnav_localization/pose_buffer.hpp"
#include "lightnav_localization/pose_evaluation.hpp"
#include "lightnav_localization/visualization.hpp"

namespace lightnav_localization {

// The yaw change the node passes to Localizer::on_wheel_odom (Issue #92 section 3.3). While the
// consistency is disabled_inconsistent nothing is passed, whatever the gyro integrated.
inline std::optional<double> gyro_yaw_delta_for_localizer(
    GyroConsistencyState consistency, const std::optional<double>& integrated_delta_rad) {
  if (consistency == GyroConsistencyState::kDisabledInconsistent) return std::nullopt;
  return integrated_delta_rad;
}

// Lifecycle node for localization mode (Issue #29). The ROS-free pipeline lives in Localizer; this
// class owns parameter/TF/message plumbing, the initial alignment and the status/TF publications.
class LocalizationNode : public rclcpp_lifecycle::LifecycleNode {
 public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  explicit LocalizationNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~LocalizationNode() override;

  void set_map_match_hook_for_test(std::function<void(MatchResult&)> hook) {
    if (localizer_) localizer_->set_map_match_hook(std::move(hook));
  }
  // Issue #92 test seams of the Localizer. The node keeps them and gives them to every Localizer it
  // builds (set_initial_pose / reload_map / a rebuild), so they survive a rebuild.
  void set_lidar_match_hook_for_test(std::function<void(MatchResult&)> hook) {
    lidar_match_hook_for_test_ = hook;
    if (localizer_) localizer_->set_lidar_match_hook_for_test(std::move(hook));
  }
  void set_scan_processing_hook_for_test(std::function<void()> hook) {
    scan_processing_hook_for_test_ = hook;
    if (localizer_) localizer_->set_scan_processing_hook_for_test(std::move(hook));
  }
  // The QoS the IMU subscription was created with (nullopt without one). The graph does not report the
  // depth the same way on every RMW, so a test reads it here.
  std::optional<rclcpp::QoS> imu_subscription_qos_for_test() const {
    if (!imu_subscription_) return std::nullopt;
    return imu_subscription_qos_;
  }
  // Issue #140: called at the start of every ~/evaluate_initial_pose worker (on the worker thread), to hold it.
  void set_pose_evaluation_hook_for_test(std::function<void()> hook) { pose_evaluation_hook_for_test_ = std::move(hook); }
  // Issue #141: called at the start of every initial pose search worker (on the worker thread), to hold it.
  void set_initial_pose_search_hook_for_test(std::function<void()> hook) {
    initial_pose_search_hook_for_test_ = std::move(hook);
  }
  void inject_optimization_failure_for_test() {
    if (localizer_) localizer_->inject_optimization_failure_for_test();
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State& state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State& state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State& state) override;

 private:
  void declare_parameters();
  bool read_parameters(std::string& error);
  bool read_imu_parameters(std::string& error);
  bool load_map_data(std::string& error);
  void reset_runtime_state();
  bool is_active() const;
  bool is_mapping() const { return mode_ == "mapping"; }

  void handle_wheel_odom(const nav_msgs::msg::Odometry::SharedPtr message);
  void handle_point_cloud(const sensor_msgs::msg::PointCloud2::SharedPtr message);
  void handle_nav_sat_fix(const sensor_msgs::msg::NavSatFix::SharedPtr message);
  // Issue #92: hands one IMU sample to the GyroYawTracker. Not called when imu_topic is empty.
  void handle_imu(const sensor_msgs::msg::Imu::SharedPtr message);
  void ingest_imu_sample(const sensor_msgs::msg::Imu& message);
  // First step of the wheel callback: takes every IMU message that is already queued (the executor
  // serves the queued wheel samples before the IMU ones, and a scan can block this thread for tens of ms).
  void drain_imu_subscription();
  // Yaw change from the previous wheel sample to this one; nullopt = "no increment" (wheel yaw is used).
  std::optional<double> compute_gyro_yaw_delta(double stamp_sec) const;
  // Keeps the consistency state and the outvote count of the Localizer that is about to be discarded.
  void remember_gyro_fusion_state();
  // Looks up the TF base_frame -> imu frame once and gives its up axis to the tracker. The TF is only
  // compared with the gravity-based up axis, never used to compute the yaw.
  void try_resolve_imu_expected_up_axis(const std::string& imu_frame, double stamp_sec);
  bool is_imu_enabled() const { return !imu_topic_.empty(); }
  void handle_watchdog();
  void handle_set_initial_pose(
      const std::shared_ptr<lightnav_msgs::srv::SetInitialPose::Request> request,
      std::shared_ptr<lightnav_msgs::srv::SetInitialPose::Response> response);
  // Issue #140 ~/evaluate_initial_pose (localization_node_pose_evaluation.cpp). Deferred response: the refinement
  // runs on a worker thread with copies of its inputs, and handle_watchdog sends the answer when it is done.
  using EvaluatePose = lightnav_msgs::srv::EvaluatePose;
  void handle_evaluate_initial_pose(const std::shared_ptr<rmw_request_id_t> request_header,
                                    const std::shared_ptr<EvaluatePose::Request> request);
  // Refusal reason for a new evaluation, empty when one may start.
  std::string pose_evaluation_refusal(const EvaluatePose::Request& request) const;
  // By value: rclcpp's send_response takes non-const references.
  void send_pose_evaluation_response(rmw_request_id_t request_header, EvaluatePose::Response response);
  // Sends the answer of a finished evaluation (no-op while it runs or when none runs).
  void poll_pose_evaluation();
  // Waits for a running evaluation and answers it with success = false (deactivate / cleanup / shutdown).
  void abort_pose_evaluation(const std::string& reason);
  // Issue #141 (localization_node_initial_pose_search.cpp): ~/set_initial_pose looks for the real pose around the
  // placed one before the localization starts. The placed pose is only held (initialization is withheld) until the
  // search ends; a hit replaces it, anything else (no hit, time limit, no scan) starts from the placed pose.
  // The search runs on a worker thread that only reads copies made here, so the node keeps answering meanwhile.
  struct InitialPoseSearchOutput {
    InitialPoseSearchResult result;
    PreparedTarget target;  // the target it matched against (kept for the next evaluation or search nearby)
    Eigen::Vector2d target_center = Eigen::Vector2d::Zero();
    bool is_reused_target = false;
  };
  // Starts waiting for the search for the pose that handle_set_initial_pose just stored.
  void begin_initial_pose_search();
  // Forgets a pending search (reload_map, a new initial pose, cleanup) and tells a running worker to stop; its answer
  // is dropped.
  void cancel_initial_pose_search();
  bool is_initial_pose_search_running() const { return initial_pose_search_future_.valid(); }
  // Launches the worker when the placed pose waits, a fresh scan is there and nothing else runs.
  void maybe_start_initial_pose_search();
  // Applies the answer of a finished worker, and gives up (starts from the placed pose) once the deadline passed
  // with no worker running. Called by handle_watchdog.
  void poll_initial_pose_search();
  // Ends the wait: the held pose moves to another place that beats it by the margin, or stays (a success goes to the log
  // and the diagnostics, a search that found nothing also to last_error), then the localization starts (or waits for the
  // yaw alignment).
  void finish_initial_pose_search(const InitialPoseSearchResult& result);
  void apply_found_initial_pose(const InitialPoseSearchResult& result, const std::string& effort);
  void keep_placed_initial_pose(const InitialPoseSearchResult& result, const std::string& effort);
  void keep_placed_pose_after_failed_search(const InitialPoseSearchResult& result, const std::string& effort);
  // Carries the held pose (placed when the scan was taken) to the present by the wheel odometry since the scan.
  void carry_placed_pose_to_present(double yaw_rad);
  std::string describe_initial_pose_search_fit(const InitialPoseSearchResult& result) const;
  // How far the robot has moved by the wheel odometry since the scan that the search matched (nullopt without both).
  std::optional<Eigen::Isometry3d> motion_since_initial_pose_search_scan() const;
  // Waits for a running worker and forgets the search (deactivate / cleanup / shutdown).
  void abort_initial_pose_search();
  // 探索が見つけた姿勢を、スキャンの時刻から今までの車輪 odom で今に運び、初期姿勢として入れる。運んだ量の説明を返す。
  std::string adopt_found_initial_pose(const InitialPoseSearchResult& result);
  // 見つからなかった探索の理由の文（置いた姿勢のまま始める経路と、GNSS の自動の初期化が使う）。
  std::string describe_initial_pose_search_failure(const InitialPoseSearchResult& result) const;
  // 探索に使える新しいスキャン（deskew 済み、1 s 以内）があるか。
  bool has_fresh_evaluation_scan() const;
  // Issue #141: GNSS の fix から初期位置を自動で決める（localization_node_gnss_auto_init.cpp）。対象は RTK の Fix・Float
  // だけ。fix の位置（アンテナ）を「置いた位置」、yaw 無しとして、置いた姿勢のまわりの探索（半径・全周）に渡す。
  // 当たりが決まれば始める。失敗したら何も置かず（yaw 合わせへは落とさない）、間隔を空けて次の fix で試す。
  void maybe_start_gnss_auto_initialization(const GpsFix& fix);
  // fix の status ごとのアンカー半径: Fix はレバーアームの水平の長さ + 余裕、Float は固定。
  double gnss_auto_init_anchor_radius_m(int fix_status) const;
  // GNSS が始めた探索の答え: 当たりなら初期姿勢にする。それ以外は取り消して次の試しの時刻を決める。
  void finish_gnss_auto_initialization(const InitialPoseSearchResult& result);
  // 地図の読み直し・実行状態のリセット・ビューアで置き直したときに、GNSS の自動の初期化の記録を空にする。
  void reset_gnss_auto_initialization();
  std::string describe_gnss_auto_initialization_state() const;
  void add_gnss_auto_init_status_values(diagnostic_msgs::msg::DiagnosticStatus& status) const;
  // The wheel odometry pose of the scan that the running search matched, to carry its result to the present.
  std::optional<Eigen::Isometry3d> odometry_at_stamp(double stamp_sec) const;
  // The inlier ratio a hit needs: initial_pose_search_inlier_ratio_min, or map_inlier_ratio_min when that is 0.
  double effective_initial_pose_search_inlier_ratio_min() const;
  void add_initial_pose_search_status_values(diagnostic_msgs::msg::DiagnosticStatus& status) const;
  void handle_reload_map(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                         std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  // Loads map_file / map_yaml again and restarts the localization on it (reload_map, use_map).
  bool reload_map_from_disk(std::string& message);
  void handle_save_map(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                       std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  void handle_save_map_with_options(const std::shared_ptr<lightnav_msgs::srv::SaveMap::Request> request,
                                    std::shared_ptr<lightnav_msgs::srv::SaveMap::Response> response);
  void handle_use_map(const std::shared_ptr<lightnav_msgs::srv::UseMap::Request> request,
                      std::shared_ptr<lightnav_msgs::srv::UseMap::Response> response);
  // Issue #134: the result of one save of the map being recorded.
  struct MapSaveOutcome {
    bool success = false;
    std::string message;
    std::filesystem::path saved_directory;  // empty when nothing was saved
    // true when Localizer::save_map wrote the map now (also when the overwrite then failed to replace the active
    // map: the map stays in saved_directory); false when it had already been saved and was only reported or copied
    bool did_save_now = false;
  };
  // Saves into a new directory of the saved maps (named, or map-YYYYMMDD-HHMM when `name` is empty), or with
  // `should_overwrite` into the active map directory after moving the current one aside. See SaveMap.srv.
  MapSaveOutcome save_map_as_requested(const std::string& name, bool should_overwrite, bool should_close_loops);
  // Writes the map being recorded into `output_directory` (the three stages of Localizer::save_map).
  bool save_mapping_outputs(const std::filesystem::path& output_directory, std::string& message,
                            bool should_close_loops);
  bool is_map_already_saved() const;
  // map_output_dir in mapping mode, the directory of map_file in localization mode.
  std::filesystem::path active_map_directory() const;
  std::filesystem::path saved_maps_directory() const;
  // on_deactivate / on_shutdown: saves once, unless save_map already saved and no keyframe was added since.
  void stop_mapping_recording_after_save_map();
  void save_mapping_outputs_on_stop(const char* phase);

  bool resolve_lidar_extrinsic(const sensor_msgs::msg::PointCloud2& cloud, std::string& error);
  bool resolve_gps_extrinsic(std::string& error);
  bool try_start_initialization();
  void maybe_start_mapping();
  void maybe_align_initial_yaw();
  void add_alignment_scan(const PointList& scan);
  void handle_pending_scans();
  GpsFix to_gps_fix(const sensor_msgs::msg::NavSatFix& message) const;
  // False (with last_error and a throttled WARN) while the fix reports a std above the limit.
  bool accepts_reported_std_for_start(const GpsFix& fix);
  bool is_usable_initial_fix(const GpsFix& fix) const;
  bool is_usable_mapping_fix(const GpsFix& fix) const;
  // Remembers the status and sigma of the newest fix before gps_min_status can drop it.
  void record_received_gps(const GpsFix& fix, const sensor_msgs::msg::NavSatFix& message);
  // gps_min_interval_s: true when this fix may go to the Localizer (and then becomes the reference).
  bool is_gps_due(double stamp_sec);

  struct PendingScan {
    builtin_interfaces::msg::Time stamp;
    double stamp_sec = 0.0;
    float earliest_offset_sec = 0.0F;
    float latest_offset_sec = 0.0F;
    std::vector<TimedPoint> points;
  };

  void publish_output(const LocalizerOutput& output, const rclcpp::Time& stamp,
                      const Eigen::Isometry3d& odom_to_base);
  void publish_status();
  // Logs entering LOST and leaving it without a new initial pose, and counts the recoveries (Issue #138).
  void log_lost_transition(LocalizationState previous, LocalizationState current);
  void publish_aligned_scan(const PointList& points_in_base, const rclcpp::Time& stamp);
  diagnostic_msgs::msg::DiagnosticStatus build_gnss_status(bool has_localizer) const;
  diagnostic_msgs::msg::DiagnosticStatus build_state_status(const rclcpp::Time& now, bool has_localizer);
  diagnostic_msgs::msg::DiagnosticStatus build_map_match_status(const rclcpp::Time& now, bool has_localizer) const;
  diagnostic_msgs::msg::DiagnosticStatus build_errors_status(bool has_localizer) const;
  diagnostic_msgs::msg::DiagnosticStatus build_performance_status(bool has_localizer);
  diagnostic_msgs::msg::DiagnosticStatus build_imu_status(bool has_localizer) const;
  double sample_cpu_percent();
  void publish_diagnostics(const rclcpp::Time& now);
  // Live preview for Foxglove / RViz (visualization_enabled). Mapping: the scans placed by the online
  // poses; localization: the prior map. Not the batch-optimized map that save_map writes.
  void accumulate_visualization_scan(const PointList& points_in_base);
  void publish_prior_map_cloud();
  void publish_visualization(const rclcpp::Time& now);
  std::string composed_last_error() const;

  // Parameters.
  std::string mode_;
  std::string map_file_;
  std::string map_yaml_;
  std::string map_output_dir_;
  std::string saved_maps_dir_;  // empty: "maps" next to the active map directory (Issue #134)
  double map_voxel_size_m_ = 0.2;
  double keyframe_cloud_voxel_m_ = 0.25;
  int batch_max_iterations_ = 100;
  double init_travel_m_ = 3.0;
  bool allow_mapping_without_gps_ = false;
  std::string map_frame_;
  std::string odom_frame_;
  std::string base_frame_;
  std::string gps_frame_;
  std::string wheel_odom_topic_;
  std::string points_topic_;
  std::string gps_topic_;
  // Issue #92 external IMU. An empty imu_topic_ disables everything (no subscription, no tracker, no
  // diagnostics entry), which keeps the node exactly as it was without the IMU.
  std::string imu_topic_;
  GyroYawParameters gyro_yaw_parameters_;
  bool publish_tf_ = true;
  double status_rate_hz_ = 2.0;
  double diagnostics_cpu_warn_percent_ = 200.0;
  double diagnostics_memory_warn_mb_ = 2048.0;
  std::chrono::steady_clock::time_point last_cpu_time_{};
  double last_cpu_usage_sec_ = 0.0;
  bool has_cpu_sample_ = false;
  bool visualization_enabled_ = true;
  double visualization_rate_hz_ = 0.5;
  double visualization_voxel_m_ = 0.2;
  int visualization_max_points_ = 1000000;
  double path_min_step_m_ = 0.1;
  int path_max_poses_ = 20000;
  double init_gps_max_std_m_ = 3.0;
  double init_gps_reported_std_max_m_ = 0.0;  // 0 = off
  bool is_waiting_for_reported_std_ = false;
  int gps_min_status_ = -1;  // NavSatStatus value; fixes below it never reach the Localizer
  double gps_min_interval_s_ = 0.0;
  int num_threads_ = 4;
  LocalizerParameters localizer_parameters_;
  InitialAlignmentParameters alignment_parameters_;

  // Map and GPS origin.
  PointList map_points_;
  MapMetadata map_metadata_;
  std::optional<GpsOrigin> gps_origin_;
  std::optional<GpsConverter> gps_converter_;
  bool map_has_no_gps_origin_ = false;
  bool is_preliminary_map_ = false;  // the loaded map.yaml says batch_optimized: false

  // Localizer and initial alignment.
  std::unique_ptr<Localizer> localizer_;
  bool is_localizer_initialized_ = false;
  bool has_localizer_wheel_ = false;
  double first_localizer_wheel_stamp_sec_ = 0.0;
  std::optional<Eigen::Vector3d> initial_position_;
  std::optional<double> initial_yaw_;
  bool initial_position_from_gps_ = false;
  // The position was placed with ~/set_initial_pose (Issue #138: the yaw search must not move it).
  bool initial_position_from_service_ = false;
  bool set_initial_pose_keeps_position_ = true;
  // Issue #141: ~/set_initial_pose searches around the placed pose (initial_pose_search_* parameters).
  bool is_initial_pose_search_enabled_ = true;
  InitialPoseSearchParameters initial_pose_search_parameters_;
  double initial_pose_search_time_limit_sec_ = 8.0;
  double initial_pose_search_inlier_ratio_min_ = 0.0;  // 0: map_inlier_ratio_min, the TRACKING criterion
  // Issue #141: GNSS の自動の初期化（gnss_auto_init_* パラメータ）。
  bool is_gnss_auto_init_enabled_ = true;
  int gnss_auto_init_min_status_ = 1;  // NavSatStatus: 1 = Float、2 = Fix。0（単独測位）は設定できない
  double gnss_auto_init_retry_interval_sec_ = 10.0;
  // 探索で fix の位置を「置いた姿勢」とみなす半径（base の位置の fix からの距離）。Fix: レバーアームの水平の長さ + この余裕。
  double gnss_auto_init_fix_anchor_margin_m_ = 0.5;
  double gnss_auto_init_float_anchor_radius_m_ = 2.0;  // Float: 固定の半径
  bool mapping_has_gps_origin_ = false;
  bool mapping_interrupted_ = false;
  // Keyframe count right after a successful save_map call (Issue #43 D7 (2)).
  std::optional<std::size_t> keyframe_count_at_save_map_;
  // Where that save_map put the map (Issue #134): a later save with a name or with overwrite copies it.
  std::filesystem::path last_saved_map_directory_;
  std::string mapping_recording_stopped_note_;
  bool has_mapping_activation_time_ = false;
  double mapping_activation_sec_ = 0.0;
  std::optional<Eigen::Isometry3d> mapping_reference_odom_;
  std::optional<Eigen::Vector3d> mapping_reference_enu_;
  std::optional<Eigen::Vector3d> latest_mapping_gps_enu_;
  std::deque<PointList> alignment_scans_;
  std::optional<PreparedTarget> alignment_target_;
  Eigen::Vector3d alignment_target_center_ = Eigen::Vector3d::Zero();
  double last_alignment_attempt_sec_ = -1e9;

  // Extrinsics read from TF after activation.
  bool has_lidar_to_base_ = false;
  Eigen::Isometry3d lidar_to_base_ = Eigen::Isometry3d::Identity();
  bool has_gps_antenna_to_base_ = false;
  Eigen::Vector3d gps_antenna_in_base_ = Eigen::Vector3d::Zero();

  // IMU input (Issue #92). The tracker lives from on_configure to on_cleanup, across Localizer rebuilds.
  std::unique_ptr<GyroYawTracker> gyro_yaw_tracker_;
  std::string imu_frame_;
  bool has_imu_expected_up_axis_ = false;
  double last_imu_tf_attempt_sec_ = -1e9;
  // Consistency state and outvote total that survive a Localizer rebuild (reload_map). Back to
  // kUnverified and 0 by on_configure / on_cleanup (reset_runtime_state).
  GyroConsistencyState carried_gyro_consistency_ = GyroConsistencyState::kUnverified;
  std::size_t carried_gyro_outvoted_total_ = 0;
  std::optional<double> previous_wheel_stamp_sec_;
  std::function<void(MatchResult&)> lidar_match_hook_for_test_;
  std::function<void()> scan_processing_hook_for_test_;

  // ~/evaluate_initial_pose (Issue #140). Only the executor thread touches these; the worker gets copies.
  struct PoseEvaluationOutput {
    PoseEvaluationResult result;
    PreparedTarget target;  // the target it matched against (kept for the next evaluation nearby)
    Eigen::Vector2d target_center = Eigen::Vector2d::Zero();
    bool is_reused_target = false;
  };
  std::shared_ptr<const PointList> latest_evaluation_scan_;  // latest deskewed scan, base frame
  double latest_evaluation_scan_stamp_sec_ = 0.0;
  std::future<PoseEvaluationOutput> pose_evaluation_future_;
  std::shared_ptr<rmw_request_id_t> pose_evaluation_request_header_;
  std::uint64_t pose_evaluation_map_generation_ = 0;  // map_generation_ when the running evaluation started
  std::uint64_t map_generation_ = 0;                  // incremented by every load_map_data
  std::optional<PreparedTarget> pose_evaluation_target_;
  Eigen::Vector2d pose_evaluation_target_center_ = Eigen::Vector2d::Zero();
  std::uint64_t pose_evaluation_target_generation_ = 0;
  std::function<void()> pose_evaluation_hook_for_test_;

  // Initial pose search (Issue #141). Only the executor thread touches these; the worker gets copies.
  bool is_initial_pose_search_pending_ = false;  // the placed pose is held until the search ends
  std::chrono::steady_clock::time_point initial_pose_search_deadline_;
  std::uint64_t initial_pose_search_request_id_ = 0;  // incremented by every new initial pose and every cancel
  std::future<InitialPoseSearchOutput> initial_pose_search_future_;
  // Set by cancel_initial_pose_search so that a running worker ends at its next check (not to hold the CPU for a pose
  // that is already replaced); one flag per worker.
  std::shared_ptr<std::atomic<bool>> initial_pose_search_cancel_flag_;
  std::uint64_t initial_pose_search_future_request_id_ = 0;
  std::uint64_t initial_pose_search_future_map_generation_ = 0;
  double initial_pose_search_scan_stamp_sec_ = 0.0;  // the scan the running worker matches
  std::optional<Eigen::Isometry3d> initial_pose_search_scan_odometry_;  // wheel odometry pose at that stamp
  std::string initial_pose_search_note_;  // what the last search did; shown in last_error for a while
  std::chrono::steady_clock::time_point initial_pose_search_note_until_;
  std::optional<InitialPoseSearchResult> last_initial_pose_search_result_;
  std::function<void()> initial_pose_search_hook_for_test_;

  // GNSS の自動の初期化の実行状態（Issue #141）。executor のスレッドだけが触る。
  enum class GnssAutoInitOutcome { kNone, kDecided, kFailed };
  bool is_initial_pose_search_from_gnss_ = false;  // 走っている（待っている）探索は、GNSS の fix が始めたもの
  int gnss_auto_init_fix_status_ = -1;  // 最後に探索を始めた fix の NavSatStatus
  double gnss_auto_init_anchor_radius_m_ = 0.0;  // 最後に探索を始めたときのアンカー半径（status とレバーアームで決まる）
  bool is_gnss_auto_init_answer_within_anchor_ = false;  // 決まった答えは、アンカー半径の内側（fix が正しかった）か
  std::size_t gnss_auto_init_attempt_count_ = 0;
  GnssAutoInitOutcome gnss_auto_init_outcome_ = GnssAutoInitOutcome::kNone;
  double gnss_auto_init_moved_m_ = 0.0;  // 決まったとき、fix の位置から動いた距離
  std::chrono::steady_clock::time_point gnss_auto_init_next_attempt_;  // これより前には次の探索を始めない
  std::string gnss_auto_init_note_;  // 最後の結果（決まった・決まらなかった）。last_error に少しのあいだ出す
  std::chrono::steady_clock::time_point gnss_auto_init_note_until_;
  std::string initial_pose_source_;  // 今の初期姿勢を決めたもの: "gnss" か "service"（空: まだ無い）

  // Wheel input and the node-side buffer used for initial alignment/debug deskew.
  bool has_wheel_odom_ = false;
  rclcpp::Time last_wheel_stamp_;
  Eigen::Isometry3d last_odom_to_base_ = Eigen::Isometry3d::Identity();
  PoseBuffer alignment_odom_buffer_;
  std::deque<PendingScan> pending_scans_;

  // Last published output (for status fields and the debug aligned scan).
  std::optional<LocalizerOutput> last_output_;
  std::optional<Eigen::Isometry3d> last_output_map_to_base_;
  rclcpp::Time last_output_stamp_;

  // Diagnostics.
  std::string node_error_;
  uint8_t received_gps_status_ = 255;  // NavSatStatus of the newest fix (-1 -> 255)
  float received_gps_std_m_ = 0.0F;
  std::optional<double> last_passed_gps_stamp_sec_;
  rclcpp::Time last_diagnostics_publish_time_;
  bool has_diagnostics_publish_time_ = false;
  LocalizationState last_status_state_ = LocalizationState::kInitializing;
  std::size_t lost_recoveries_total_ = 0;  // LOST left by a map match or GPS fix (Issue #138)
  bool is_lost_since_initialization_ = false;  // LOST and not yet left again
  rclcpp::Time last_status_publish_time_;
  bool has_status_publish_time_ = false;

  // Visualization state (null while visualization_enabled is false).
  std::unique_ptr<VoxelMapAccumulator> visualization_map_;
  std::unique_ptr<PathRecorder> visualization_path_;
  std::uint64_t published_map_version_ = 0;
  std::uint64_t published_path_version_ = 0;
  rclcpp::Time last_visualization_publish_time_;
  bool has_visualization_publish_time_ = false;

  // ROS entities.
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher_;
  rclcpp_lifecycle::LifecyclePublisher<lightnav_msgs::msg::LocalizationStatus>::SharedPtr
      status_publisher_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr
      aligned_scan_publisher_;
  rclcpp_lifecycle::LifecyclePublisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
      diagnostics_publisher_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr
      map_cloud_publisher_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr path_publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheel_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr points_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  rclcpp::QoS imu_subscription_qos_{rclcpp::SensorDataQoS()};
  rclcpp::Service<lightnav_msgs::srv::SetInitialPose>::SharedPtr set_initial_pose_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reload_map_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_map_service_;
  rclcpp::Service<lightnav_msgs::srv::SaveMap>::SharedPtr save_map_with_options_service_;
  rclcpp::Service<lightnav_msgs::srv::UseMap>::SharedPtr use_map_service_;
  rclcpp::Service<EvaluatePose>::SharedPtr evaluate_initial_pose_service_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

}  // namespace lightnav_localization
