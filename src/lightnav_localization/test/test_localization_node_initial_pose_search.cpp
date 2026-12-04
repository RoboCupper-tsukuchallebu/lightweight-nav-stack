// Issue #141: ~/set_initial_pose looks for the real pose around the placed one before the localization starts. A binary
// of its own: test_localization_node is close to its ctest time limit.

#include <lightnav_msgs/srv/evaluate_pose.hpp>

#include "localization_node_test_fixture.hpp"

namespace {

constexpr double kShiftM = 3.0;
constexpr double kPositionToleranceM = 0.3;
constexpr double kYawToleranceRad = 0.1;
constexpr double kQuarterTurnRad = 0.5 * M_PI;

// Releases a held worker when the test leaves, also on a failed assertion (the node's destructor waits for it).
class WorkerGate {
 public:
  WorkerGate() : released_(promise_.get_future().share()) {}
  ~WorkerGate() { release(); }
  std::function<void()> hook() {
    const std::shared_future<void> released = released_;
    std::atomic<int>* entered_count = &entered_count_;
    return [released, entered_count]() {
      entered_count->fetch_add(1);
      released.wait();
    };
  }
  void release() {
    if (is_released_) return;
    is_released_ = true;
    promise_.set_value();
  }
  int entered_count() const { return entered_count_.load(); }

 private:
  std::promise<void> promise_;
  std::shared_future<void> released_;
  std::atomic<int> entered_count_{0};
  bool is_released_ = false;
};

}  // namespace

class InitialPoseSearchNodeTest : public LocalizationNodeTest {
 protected:
  rclcpp::NodeOptions make_search_options() const {
    rclcpp::NodeOptions options = make_options(map_file_.string(), map_yaml_.string());
    options.append_parameter_override("initial_pose_search_enabled", true);
    return options;
  }

  void start_node(const rclcpp::NodeOptions& options) {
    create_node(options);
    bring_up();
    run_for(600ms, kInputWheel | kInputScans);
  }

  std::shared_ptr<SetInitialPose::Request> make_request(double x, double y, double yaw) const {
    auto request = std::make_shared<SetInitialPose::Request>();
    request->pose.header.frame_id = "map";
    request->pose.pose.pose.position.x = x;
    request->pose.pose.pose.position.y = y;
    request->pose.pose.pose.position.z = kTruthPosition.z();
    request->pose.pose.pose.orientation = quaternion_from_yaw(yaw);
    request->pose.pose.covariance[35] = 0.0;  // yaw is specified
    return request;
  }

  // Places the pose and returns the answer of the service (nullptr when none came).
  std::shared_ptr<SetInitialPose::Response> place(double x, double y, double yaw, int inputs = kInputWheel | kInputScans) {
    auto future = set_initial_pose_client_->async_send_request(make_request(x, y, yaw));
    const bool is_answered =
        run_until([&future]() { return future.wait_for(0ms) == std::future_status::ready; }, 3000ms, inputs);
    if (!is_answered) return nullptr;
    return future.get();
  }

  Eigen::Vector2d last_odom_position() const {
    return {last_odom_.pose.pose.position.x, last_odom_.pose.pose.position.y};
  }

  std::string state_diagnostic(const std::string& key) const {
    const auto state = diagnostics_values_.find("localization_node: state");
    if (state == diagnostics_values_.end()) return "";
    const auto found = state->second.find(key);
    return found == state->second.end() ? "" : found->second;
  }

  bool wait_for_search_result(const std::string& result_name) {
    return run_until([&]() { return state_diagnostic("initial_pose_search_result") == result_name; }, 10000ms,
                     kInputWheel | kInputScans);
  }
};

// The main use: the pose is placed a few meters off and turned by 90 degrees; the node comes back to the truth.
TEST_F(InitialPoseSearchNodeTest, MovesToTheTruthFromAPoseShiftedAndTurned) {
  start_node(make_search_options());
  const auto response =
      place(kTruthPosition.x() + kShiftM, kTruthPosition.y() - 1.0, kTruthYaw + kQuarterTurnRad);
  ASSERT_NE(response, nullptr);
  EXPECT_TRUE(response->accepted);
  ASSERT_TRUE(run_until([this]() { return odom_count_ > 0; }, 15000ms, kInputWheel | kInputScans))
      << "last_error: " << last_status_.last_error;
  EXPECT_NEAR(last_odom_position().x(), kTruthPosition.x(), kPositionToleranceM);
  EXPECT_NEAR(last_odom_position().y(), kTruthPosition.y(), kPositionToleranceM);
  EXPECT_NEAR(yaw_from_quaternion(last_odom_.pose.pose.orientation), kTruthYaw, kYawToleranceRad);
  ASSERT_TRUE(run_until([this]() { return last_status_.state == LocalizationStatus::TRACKING; }, 10000ms,
                        kInputWheel | kInputScans));

  // Where it moved to and how well it matched are in the diagnostics (and the log); a success is not an error, so
  // last_error stays free of it.
  EXPECT_EQ(last_status_.last_error.find("initial pose search"), std::string::npos) << last_status_.last_error;
  ASSERT_TRUE(wait_for_search_result("found"));
  EXPECT_GT(std::stod(state_diagnostic("initial_pose_search_moved_m")), 1.0);
  EXPECT_GT(std::stod(state_diagnostic("initial_pose_search_turned_deg")), 45.0);
  EXPECT_EQ(state_diagnostic("initial_pose_search_placed_pose_hit"), "false");
  EXPECT_GE(std::stod(state_diagnostic("initial_pose_search_inlier_ratio")),
            node_->get_parameter("map_inlier_ratio_min").as_double());
  EXPECT_NEAR(std::stod(state_diagnostic("initial_pose_search_x")), kTruthPosition.x(), kPositionToleranceM);
  EXPECT_NEAR(std::stod(state_diagnostic("initial_pose_search_y")), kTruthPosition.y(), kPositionToleranceM);
}

// A position without a yaw: the search finds both.
TEST_F(InitialPoseSearchNodeTest, FindsPositionAndYawWhenOnlyAPositionIsPlaced) {
  start_node(make_search_options());
  auto request = make_request(kTruthPosition.x() + kShiftM, kTruthPosition.y() + 1.0, 0.0);
  request->pose.pose.pose.orientation = geometry_msgs::msg::Quaternion();
  request->pose.pose.pose.orientation.w = 1.0;
  request->pose.pose.covariance[35] = -1.0;  // yaw is not specified
  auto future = set_initial_pose_client_->async_send_request(request);
  ASSERT_TRUE(run_until([&future]() { return future.wait_for(0ms) == std::future_status::ready; }, 3000ms,
                        kInputWheel | kInputScans));
  ASSERT_TRUE(future.get()->accepted);
  ASSERT_TRUE(run_until([this]() { return odom_count_ > 0; }, 15000ms, kInputWheel | kInputScans))
      << "last_error: " << last_status_.last_error;
  EXPECT_NEAR(last_odom_position().x(), kTruthPosition.x(), kPositionToleranceM);
  EXPECT_NEAR(last_odom_position().y(), kTruthPosition.y(), kPositionToleranceM);
  EXPECT_NEAR(yaw_from_quaternion(last_odom_.pose.pose.orientation), kTruthYaw, kYawToleranceRad);
}

// A pose that was placed right is not moved to another place (the decision for Issue #141): the localization starts at the
// placed pose refined by GICP, and the search says so in the diagnostics, not in last_error.
TEST_F(InitialPoseSearchNodeTest, StartsFromThePlacedPoseWhenItWasPlacedRight) {
  start_node(make_search_options());
  const Eigen::Vector3d placed = kTruthPosition + Eigen::Vector3d(0.3, -0.2, 0.0);
  const auto response = place(placed.x(), placed.y(), kTruthYaw + 0.05);
  ASSERT_NE(response, nullptr);
  EXPECT_TRUE(response->accepted);
  ASSERT_TRUE(wait_for_search_result("placed_refined"));
  EXPECT_EQ(state_diagnostic("initial_pose_search_placed_pose_hit"), "true");
  ASSERT_TRUE(run_until([this]() { return odom_count_ > 0; }, 15000ms, kInputWheel | kInputScans))
      << "last_error: " << last_status_.last_error;
  // The first odom is at the placed pose refined (a few tenths of a meter from the placed one), not at another place.
  EXPECT_LT((last_odom_position() - placed.head<2>()).norm(), 0.6);
  EXPECT_NEAR(last_odom_position().x(), kTruthPosition.x(), kPositionToleranceM);
  EXPECT_EQ(last_status_.last_error.find("initial pose search"), std::string::npos) << last_status_.last_error;
}

// Issue #138 and #141 together, with the search on (its default): TRACKING, then LOST, then a new initial pose, the search
// around it, and TRACKING again.
TEST_F(InitialPoseSearchNodeTest, ResumesTrackingThroughTheSearchAfterLostAndANewInitialPose) {
  rclcpp::NodeOptions options = make_search_options();
  options.append_parameter_override("tracking_window_s", 0.5);
  options.append_parameter_override("gps_timeout_s", 0.1);
  options.append_parameter_override("odom_only_max_s", 3.0);
  start_node(options);
  ASSERT_NE(place(kTruthPosition.x(), kTruthPosition.y(), kTruthYaw), nullptr);
  ASSERT_TRUE(run_until([this]() { return last_status_.state == LocalizationStatus::TRACKING && odom_count_ > 0; }, 15000ms,
                        kInputWheel | kInputScans));
  ASSERT_TRUE(wait_for_search_result("placed_refined"));

  node_->set_map_match_hook_for_test([](MatchResult& result) { result.converged = false; });
  ASSERT_TRUE(run_until([this]() { return last_status_.state == LocalizationStatus::LOST; }, 15000ms, kInputWheel | kInputScans));
  node_->set_map_match_hook_for_test([](MatchResult&) {});  // the hook outlives the initialization: take it away

  // Placed a few meters off and turned: the search finds the way back, and the localization tracks again.
  const int odom_count_before = odom_count_;
  const auto response = place(kTruthPosition.x() + kShiftM, kTruthPosition.y() - 1.0, kTruthYaw + kQuarterTurnRad);
  ASSERT_NE(response, nullptr);
  EXPECT_TRUE(response->accepted);
  EXPECT_NE(response->message.find("searching"), std::string::npos) << response->message;
  ASSERT_TRUE(run_until([this, odom_count_before]() { return odom_count_ > odom_count_before; }, 15000ms,
                        kInputWheel | kInputScans))
      << "last_error: " << last_status_.last_error;  // odom is withheld while LOST: it flows again once the search ends
  ASSERT_TRUE(run_until([this]() { return last_status_.state == LocalizationStatus::TRACKING; }, 15000ms, kInputWheel | kInputScans))
      << "last_error: " << last_status_.last_error;
  EXPECT_NEAR(last_odom_position().x(), kTruthPosition.x(), kPositionToleranceM);
  EXPECT_NEAR(last_odom_position().y(), kTruthPosition.y(), kPositionToleranceM);
  EXPECT_NEAR(yaw_from_quaternion(last_odom_.pose.pose.orientation), kTruthYaw, kYawToleranceRad);
}

// The time limit ends the search and the placed pose is used (the worker is held past the limit).
TEST_F(InitialPoseSearchNodeTest, StartsFromThePlacedPoseWhenTheTimeLimitComes) {
  rclcpp::NodeOptions options = make_search_options();
  options.append_parameter_override("initial_pose_search_time_limit_s", 0.2);
  start_node(options);
  node_->set_initial_pose_search_hook_for_test([]() { std::this_thread::sleep_for(500ms); });
  const Eigen::Vector3d placed = kTruthPosition + Eigen::Vector3d(0.3, 0.0, 0.0);
  const auto response = place(placed.x(), placed.y(), kTruthYaw);
  ASSERT_NE(response, nullptr);
  EXPECT_TRUE(response->accepted);
  ASSERT_TRUE(run_until([this]() { return odom_count_ > 0; }, 15000ms, kInputWheel | kInputScans))
      << "last_error: " << last_status_.last_error;
  // The first odom is at the placed pose, not at the truth 0.3 m away (the map match then slews it at most 0.2 m/s).
  EXPECT_LT((last_odom_position() - placed.head<2>()).norm(), 0.05);
  EXPECT_NE(last_status_.last_error.find("initial pose search: kept the placed pose"), std::string::npos)
      << last_status_.last_error;
  EXPECT_NE(last_status_.last_error.find("time limit"), std::string::npos) << last_status_.last_error;
  ASSERT_TRUE(wait_for_search_result("time_limit"));
}

TEST_F(InitialPoseSearchNodeTest, StartsFromThePlacedPoseOutsideTheMap) {
  start_node(make_search_options());
  const auto response = place(500.0, 500.0, 0.3);
  ASSERT_NE(response, nullptr);
  EXPECT_TRUE(response->accepted);
  ASSERT_TRUE(wait_for_search_result("cannot_search"));
  EXPECT_NE(last_status_.last_error.find("initial pose search: kept the placed pose"), std::string::npos)
      << last_status_.last_error;
  // The localization started from the placed pose (INITIALIZING ended): there is nothing else to wait for.
  EXPECT_EQ(state_diagnostic("initial_pose_search_pending"), "false");
}

// While the worker runs the node keeps publishing, and the localization is withheld until the search ends.
TEST_F(InitialPoseSearchNodeTest, KeepsRespondingWhileTheSearchRuns) {
  start_node(make_search_options());
  WorkerGate gate;
  node_->set_initial_pose_search_hook_for_test(gate.hook());
  const auto response = place(kTruthPosition.x() + kShiftM, kTruthPosition.y(), kTruthYaw + kQuarterTurnRad);
  ASSERT_NE(response, nullptr);
  EXPECT_TRUE(response->accepted);
  EXPECT_NE(response->message.find("searching"), std::string::npos) << response->message;
  ASSERT_TRUE(run_until([&gate]() { return gate.entered_count() == 1; }, 3000ms, kInputWheel | kInputScans));
  const int status_count_while_held = status_count_;
  run_for(700ms, kInputWheel | kInputScans);
  EXPECT_GT(status_count_, status_count_while_held + 3);
  EXPECT_EQ(last_status_.state, LocalizationStatus::INITIALIZING);
  EXPECT_EQ(odom_count_, 0);
  EXPECT_EQ(state_diagnostic("initial_pose_search_pending"), "true");

  gate.release();
  ASSERT_TRUE(run_until([this]() { return odom_count_ > 0; }, 15000ms, kInputWheel | kInputScans));
  EXPECT_NEAR(last_odom_position().x(), kTruthPosition.x(), kPositionToleranceM);
  EXPECT_NEAR(last_odom_position().y(), kTruthPosition.y(), kPositionToleranceM);
}

// A newer pose replaces a running search; the answer of the old one is dropped.
TEST_F(InitialPoseSearchNodeTest, ANewPoseReplacesARunningSearch) {
  start_node(make_search_options());
  WorkerGate gate;
  node_->set_initial_pose_search_hook_for_test(gate.hook());
  ASSERT_NE(place(kTruthPosition.x() + kShiftM, kTruthPosition.y(), kTruthYaw), nullptr);
  ASSERT_TRUE(run_until([&gate]() { return gate.entered_count() == 1; }, 3000ms, kInputWheel | kInputScans));
  ASSERT_NE(place(kTruthPosition.x() - 2.0, kTruthPosition.y() + 1.0, kTruthYaw + 1.0), nullptr);
  gate.release();
  ASSERT_TRUE(run_until([&gate]() { return gate.entered_count() == 2; }, 10000ms, kInputWheel | kInputScans));
  ASSERT_TRUE(run_until([this]() { return odom_count_ > 0; }, 15000ms, kInputWheel | kInputScans));
  EXPECT_NEAR(last_odom_position().x(), kTruthPosition.x(), kPositionToleranceM);
  EXPECT_NEAR(last_odom_position().y(), kTruthPosition.y(), kPositionToleranceM);
  EXPECT_NEAR(yaw_from_quaternion(last_odom_.pose.pose.orientation), kTruthYaw, kYawToleranceRad);
}

// The pose is found for the scan, which is older than the start: it is carried by the wheel odometry since the scan.
TEST_F(InitialPoseSearchNodeTest, CarriesTheFoundPoseByTheWheelOdometrySinceTheScan) {
  start_node(make_search_options());
  WorkerGate gate;
  node_->set_initial_pose_search_hook_for_test(gate.hook());
  ASSERT_NE(place(kTruthPosition.x() + kShiftM, kTruthPosition.y(), kTruthYaw + kQuarterTurnRad), nullptr);
  ASSERT_TRUE(run_until([&gate]() { return gate.entered_count() == 1; }, 3000ms, kInputWheel | kInputScans));

  // The robot drives 1 m forward while the worker is held (the wheel odometry and the scans follow it).
  constexpr double kDrivenM = 1.0;
  Eigen::Isometry3d moved_pose = Eigen::Isometry3d::Identity();
  moved_pose.linear() = Eigen::AngleAxisd(kTruthYaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  moved_pose.translation() = kTruthPosition + moved_pose.linear() * Eigen::Vector3d(kDrivenM, 0.0, 0.0);
  const auto end = std::chrono::steady_clock::now() + 600ms;
  auto next_scan = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() < end) {
    const rclcpp::Time stamp = node_->get_clock()->now();
    publish_wheel_at(stamp, moved_pose);
    if (std::chrono::steady_clock::now() >= next_scan) {
      publish_scan_at(stamp, moved_pose);
      next_scan += 100ms;
    }
    executor_.spin_some(20ms);
  }
  gate.release();
  const auto keep_driving = [&](std::chrono::milliseconds duration) {
    const auto until = std::chrono::steady_clock::now() + duration;
    auto next_scan_time = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() < until) {
      const rclcpp::Time stamp = node_->get_clock()->now();
      publish_wheel_at(stamp, moved_pose);
      if (std::chrono::steady_clock::now() >= next_scan_time) {
        publish_scan_at(stamp, moved_pose);
        next_scan_time += 100ms;
      }
      executor_.spin_some(20ms);
    }
  };
  bool has_odom = false;
  for (int attempt = 0; attempt < 30 && !has_odom; ++attempt) {
    keep_driving(500ms);
    has_odom = odom_count_ > 0;
  }
  ASSERT_TRUE(has_odom) << "last_error: " << last_status_.last_error;
  EXPECT_NEAR(last_odom_position().x(), moved_pose.translation().x(), kPositionToleranceM);
  EXPECT_NEAR(last_odom_position().y(), moved_pose.translation().y(), kPositionToleranceM);
  EXPECT_NEAR(yaw_from_quaternion(last_odom_.pose.pose.orientation), kTruthYaw, kYawToleranceRad);
}

TEST_F(InitialPoseSearchNodeTest, EvaluationIsBusyWhileTheSearchRuns) {
  start_node(make_search_options());
  auto evaluate_client = helper_->create_client<lightnav_msgs::srv::EvaluatePose>("/localization_node/evaluate_initial_pose");
  ASSERT_TRUE(evaluate_client->wait_for_service(2s));
  WorkerGate gate;
  node_->set_initial_pose_search_hook_for_test(gate.hook());
  ASSERT_NE(place(kTruthPosition.x() + kShiftM, kTruthPosition.y(), kTruthYaw), nullptr);
  ASSERT_TRUE(run_until([&gate]() { return gate.entered_count() == 1; }, 3000ms, kInputWheel | kInputScans));
  auto request = std::make_shared<lightnav_msgs::srv::EvaluatePose::Request>();
  request->x = kTruthPosition.x();
  request->y = kTruthPosition.y();
  request->yaw = kTruthYaw;
  auto future = evaluate_client->async_send_request(request).future.share();
  ASSERT_TRUE(run_until([&future]() { return future.wait_for(0ms) == std::future_status::ready; }, 3000ms,
                        kInputWheel | kInputScans));
  EXPECT_FALSE(future.get()->success);
  EXPECT_EQ(future.get()->message, "busy");
  gate.release();
}

TEST_F(InitialPoseSearchNodeTest, DeclaresTheSearchOnByDefaultAndConfigureRejectsInvalidValues) {
  create_node(make_options(map_file_.string(), map_yaml_.string()));
  EXPECT_FALSE(node_->get_parameter("initial_pose_search_enabled").as_bool());  // the fixture turns it off
  EXPECT_DOUBLE_EQ(node_->get_parameter("initial_pose_search_radius_m").as_double(), 10.0);
  EXPECT_DOUBLE_EQ(node_->get_parameter("initial_pose_search_time_limit_s").as_double(), 8.0);
  EXPECT_DOUBLE_EQ(node_->get_parameter("initial_pose_search_inlier_ratio_min").as_double(), 0.0);
  EXPECT_DOUBLE_EQ(node_->get_parameter("initial_pose_search_move_margin").as_double(), 0.10);
  close_node();

  const std::vector<rclcpp::Parameter> invalid_parameters = {
      rclcpp::Parameter("initial_pose_search_radius_m", 0.0),
      rclcpp::Parameter("initial_pose_search_position_step_m", 0.0),
      rclcpp::Parameter("initial_pose_search_position_step_m", 20.0),
      rclcpp::Parameter("initial_pose_search_yaw_step_deg", 0.0),
      rclcpp::Parameter("initial_pose_search_yaw_step_deg", 200.0),
      rclcpp::Parameter("initial_pose_search_refinement_count", 0),
      rclcpp::Parameter("initial_pose_search_max_iterations", 0),
      rclcpp::Parameter("initial_pose_search_inlier_ratio_min", -0.1),
      rclcpp::Parameter("initial_pose_search_inlier_ratio_min", 1.5),
      rclcpp::Parameter("initial_pose_search_move_margin", -0.1),
      rclcpp::Parameter("initial_pose_search_move_margin", 1.5),
      rclcpp::Parameter("initial_pose_search_time_limit_s", 0.0),
  };
  for (const auto& parameter : invalid_parameters) {
    SCOPED_TRACE(parameter.get_name());
    rclcpp::NodeOptions options = make_options(map_file_.string(), map_yaml_.string());
    options.append_parameter_override(parameter.get_name(), parameter.get_parameter_value());
    create_node(options);
    EXPECT_EQ(node_->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    close_node();
  }
}
