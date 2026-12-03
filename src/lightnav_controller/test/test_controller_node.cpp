#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <vector>
#include "rcutils/logging.h"
#include <limits>
#include <memory>
#include <optional>
#include <string>

#include "lightnav_controller/controller_node.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"


class ControllerNodeLifecycle : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override {
    node_ = std::make_shared<lightnav_controller::ControllerNode>(rclcpp::NodeOptions().parameter_overrides({
        rclcpp::Parameter("max_path_deviation_m", 2.5), rclcpp::Parameter("grid_frame", "base_footprint")}));
  }

  void configureAndActivate() {
    ASSERT_EQ(node_->configure().label(), "inactive");
    ASSERT_EQ(node_->activate().label(), "active");
  }

  std::shared_ptr<lightnav_controller::ControllerNode> node_;
};

TEST_F(ControllerNodeLifecycle, ShutdownFromActiveStopsTimerAndOutputs) {
  configureAndActivate();
  ASSERT_FALSE(node_->isReleased());
  EXPECT_EQ(node_->shutdown().label(), "finalized");
  EXPECT_TRUE(node_->isReleased());
}

TEST_F(ControllerNodeLifecycle, ShutdownFromInactiveReleasesOutputs) {
  ASSERT_EQ(node_->configure().label(), "inactive");
  ASSERT_FALSE(node_->isReleased());
  EXPECT_EQ(node_->shutdown().label(), "finalized");
  EXPECT_TRUE(node_->isReleased());
}

TEST_F(ControllerNodeLifecycle, ShutdownFromUnconfiguredFinalizes) {
  EXPECT_EQ(node_->shutdown().label(), "finalized");
  EXPECT_TRUE(node_->isReleased());
}

TEST_F(ControllerNodeLifecycle, DeactivateStopsTimer) {
  configureAndActivate();
  ASSERT_EQ(node_->deactivate().label(), "inactive");
  EXPECT_FALSE(node_->isTimerRunning());
}

TEST_F(ControllerNodeLifecycle, CleanupReleasesOutputs) {
  configureAndActivate();
  node_->deactivate();
  ASSERT_EQ(node_->cleanup().label(), "unconfigured");
  EXPECT_TRUE(node_->isReleased());
}

TEST_F(ControllerNodeLifecycle, ConfigureFailsOnNonPositiveParameter) {
  node_ = std::make_shared<lightnav_controller::ControllerNode>(rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("max_path_deviation_m", 2.5), rclcpp::Parameter("v_max", -1.0)}));
  EXPECT_EQ(node_->configure().label(), "unconfigured");
}

TEST_F(ControllerNodeLifecycle, ConfigureFailsWithoutMaxPathDeviation) {
  node_ = std::make_shared<lightnav_controller::ControllerNode>();
  EXPECT_EQ(node_->configure().label(), "unconfigured");
}

TEST_F(ControllerNodeLifecycle, ConfigureSucceedsWithMaxPathDeviation) {
  EXPECT_EQ(node_->configure().label(), "inactive");
}

TEST_F(ControllerNodeLifecycle, ConfigureFailsWithInvalidMaxPathDeviation) {
  for (const double max_path_deviation_m :
       {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()}) {
    SCOPED_TRACE(max_path_deviation_m);
    node_ = std::make_shared<lightnav_controller::ControllerNode>(rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("max_path_deviation_m", max_path_deviation_m)}));
    EXPECT_EQ(node_->configure().label(), "unconfigured");
  }
}

TEST_F(ControllerNodeLifecycle, ConfigureFailsWithEmptyGridFrame) {
  node_ = std::make_shared<lightnav_controller::ControllerNode>(rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("max_path_deviation_m", 2.5), rclcpp::Parameter("grid_frame", "")}));
  EXPECT_EQ(node_->configure().label(), "unconfigured");
}

namespace {

// Drives the real node over topics inside one process (domain taken from the env).
class ControllerNodeAvoidWiring : public ControllerNodeLifecycle {
 protected:
  void SetUp() override {
    ControllerNodeLifecycle::SetUp();
    node_->set_parameter(rclcpp::Parameter("grid_timeout_s", 0.3));
    node_ = std::make_shared<lightnav_controller::ControllerNode>(rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("max_path_deviation_m", 2.5), rclcpp::Parameter("grid_timeout_s", 0.3), rclcpp::Parameter("grid_frame", configured_grid_frame_)}));
    configureAndActivate();
    helper_ = std::make_shared<rclcpp::Node>("controller_node_test_helper");
    path_publisher_ = helper_->create_publisher<lightnav_msgs::msg::PathWithId>(
        "/lightnav/path", rclcpp::QoS(1).reliable().transient_local());
    pose_publisher_ = helper_->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/lightnav/pose", rclcpp::QoS(10).reliable());
    status_publisher_ = helper_->create_publisher<lightnav_msgs::msg::ObstacleStatus>(
        "/lightnav/obstacle_status", rclcpp::QoS(10).reliable());
    grid_publisher_ = helper_->create_publisher<nav_msgs::msg::OccupancyGrid>(
        "/lightnav/local_grid", rclcpp::QoS(1).reliable());
    command_subscription_ = helper_->create_subscription<lightnav_msgs::msg::VelocityCommand>(
        "/lightnav/cmd_vel_raw", rclcpp::QoS(10).reliable(),
        [this](lightnav_msgs::msg::VelocityCommand::ConstSharedPtr message) { last_command_ = *message; });
    follow_subscription_ = helper_->create_subscription<lightnav_msgs::msg::FollowStatus>(
        "/lightnav/follow_status", rclcpp::QoS(10).reliable(),
        [this](lightnav_msgs::msg::FollowStatus::ConstSharedPtr message) { last_status_ = *message; });
    executor_.add_node(node_->get_node_base_interface());
    executor_.add_node(helper_);
    publishPath();
  }

  void publishPath() {
    lightnav_msgs::msg::PathWithId path;
    path.session_id = 1;
    path.path_id = 1;
    for (int index = 0; index <= 100; ++index) {
      geometry_msgs::msg::PoseStamped pose;
      pose.pose.position.x = 0.1 * index;
      pose.pose.orientation.w = 1.0;
      path.path.poses.push_back(pose);
    }
    path_publisher_->publish(path);
  }

  nav_msgs::msg::OccupancyGrid makeGrid(bool is_blocked) {
    nav_msgs::msg::OccupancyGrid grid;
    grid.header.frame_id = frame_id_;
    grid.info.origin.orientation.w = 1.0;
    grid.info.width = 80;
    grid.info.height = 80;
    grid.info.resolution = 0.1F;
    grid.info.origin.position.x = -2.0;
    grid.info.origin.position.y = -4.0;
    grid.data.assign(80 * 80, 0);
    if (is_blocked) {
      for (int row = 38; row < 42; ++row) {
        for (int column = 30; column < 34; ++column) {  // x 1.0..1.4, y -0.2..0.2
          grid.data[row * 80 + column] = 100;
        }
      }
    }
    return grid;
  }

  // Publishes pose, clear obstacle status, and optionally a grid every 20 ms.
  void spinFor(std::chrono::milliseconds duration, std::optional<bool> grid_blocked) {
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end) {
      geometry_msgs::msg::PoseStamped pose;
      pose.pose.orientation.z = std::sin(pose_yaw_rad_ / 2.0);
      pose.pose.orientation.w = std::cos(pose_yaw_rad_ / 2.0);
      pose_publisher_->publish(pose);
      lightnav_msgs::msg::ObstacleStatus status;
      status.is_stop_zone_occupied = is_stop_zone_occupied_;
      if (is_status_published_) {
        status_publisher_->publish(status);
      }
      if (grid_blocked.has_value()) {
        grid_publisher_->publish(makeGrid(*grid_blocked));
      }
      executor_.spin_some(std::chrono::milliseconds(20));
    }
  }

  // Publishes a path that turns in place to target_yaw_rad (as mission does, Issue #108).
  void publishTurnPath(std::uint32_t path_id, double target_yaw_rad, bool has_valid_orientation = true) {
    lightnav_msgs::msg::PathWithId path;
    path.session_id = 1;
    path.path_id = path_id;
    path.is_turn_in_place = true;
    geometry_msgs::msg::PoseStamped pose;
    if (has_valid_orientation) {
      pose.pose.orientation.z = std::sin(target_yaw_rad / 2.0);
      pose.pose.orientation.w = std::cos(target_yaw_rad / 2.0);
    } else {
      pose.pose.orientation.w = 0.0;  // the message default is w = 1; all zeros is not a rotation
    }
    path.path.poses.push_back(pose);
    path_publisher_->publish(path);
  }

  std::string configured_grid_frame_{"base_link"};
  std::string frame_id_{"base_link"};
  double pose_yaw_rad_{0.0};
  bool is_stop_zone_occupied_{false};
  bool is_status_published_{true};
  rclcpp::Subscription<lightnav_msgs::msg::VelocityCommand>::SharedPtr command_subscription_;
  std::optional<lightnav_msgs::msg::VelocityCommand> last_command_;
  std::shared_ptr<rclcpp::Node> helper_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Publisher<lightnav_msgs::msg::PathWithId>::SharedPtr path_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_publisher_;
  rclcpp::Publisher<lightnav_msgs::msg::ObstacleStatus>::SharedPtr status_publisher_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_publisher_;
  rclcpp::Subscription<lightnav_msgs::msg::FollowStatus>::SharedPtr follow_subscription_;
  std::optional<lightnav_msgs::msg::FollowStatus> last_status_;
};

// The robot configuration (docker/config/robot.yaml) sets grid_frame to the frame obstacle_monitor stamps.
class ControllerNodeAvoidWiringInFootprintFrame : public ControllerNodeAvoidWiring {
 protected:
  void SetUp() override {
    configured_grid_frame_ = "base_footprint";
    frame_id_ = "base_footprint";
    ControllerNodeAvoidWiring::SetUp();
  }
};

}  // namespace

TEST_F(ControllerNodeAvoidWiring, BlockedGridSwitchesToAvoidAndGridLossFallsBackToFollow) {
  spinFor(std::chrono::milliseconds(400), false);
  ASSERT_TRUE(last_status_.has_value());
  EXPECT_EQ(last_status_->active_layer, lightnav_msgs::msg::FollowStatus::LAYER_FOLLOW);

  spinFor(std::chrono::milliseconds(400), true);
  EXPECT_EQ(last_status_->active_layer, lightnav_msgs::msg::FollowStatus::LAYER_AVOID);

  spinFor(std::chrono::milliseconds(600), std::nullopt);  // grid stops: > grid_timeout_s
  EXPECT_EQ(last_status_->active_layer, lightnav_msgs::msg::FollowStatus::LAYER_FOLLOW);
}

TEST_F(ControllerNodeAvoidWiring, GridWithWrongFrameIsTreatedAsMissing) {
  frame_id_ = "map";
  spinFor(std::chrono::milliseconds(500), true);
  ASSERT_TRUE(last_status_.has_value());
  EXPECT_NE(last_status_->active_layer, lightnav_msgs::msg::FollowStatus::LAYER_AVOID);
}

TEST_F(ControllerNodeAvoidWiringInFootprintFrame, GridInConfiguredFrameSwitchesToAvoid) {
  spinFor(std::chrono::milliseconds(500), true);
  ASSERT_TRUE(last_status_.has_value());
  EXPECT_EQ(last_status_->active_layer, lightnav_msgs::msg::FollowStatus::LAYER_AVOID);
}

TEST_F(ControllerNodeAvoidWiringInFootprintFrame, GridInDefaultFrameIsDroppedWhenAnotherFrameIsConfigured) {
  frame_id_ = "base_link";
  spinFor(std::chrono::milliseconds(500), true);
  ASSERT_TRUE(last_status_.has_value());
  EXPECT_NE(last_status_->active_layer, lightnav_msgs::msg::FollowStatus::LAYER_AVOID);
}

TEST_F(ControllerNodeLifecycle, RuntimeClassesAndStartupBaseline) {
  configureAndActivate();
  for (double value : {0.8, 0.4}) EXPECT_TRUE(node_->set_parameter(rclcpp::Parameter("v_max", value)).successful);
  for (double value : {0.05, 0.1}) EXPECT_TRUE(node_->set_parameter(rclcpp::Parameter("arc_step_m", value)).successful);
  for (double value : {0.2, std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()}) {
    const auto result = node_->set_parameter(rclcpp::Parameter("arc_step_m", value));
    EXPECT_FALSE(result.successful); EXPECT_FALSE(result.reason.empty());
  }
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("use_sim_time", true)).successful);
  { const auto result = node_->set_parameter(rclcpp::Parameter("grid_frame", "map")); EXPECT_FALSE(result.successful); EXPECT_FALSE(result.reason.empty()); }
  node_->deactivate(); node_->cleanup();
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("arc_step_m", 0.2)).successful);
  EXPECT_EQ(node_->configure().label(), "inactive");
}

TEST_F(ControllerNodeLifecycle, RejectsInvalidCombinedConstraints) {
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("v_slow", 0.9)).successful);
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("avoid_trigger_m", 3.0)).successful);
  auto result = node_->set_parameters_atomically({rclcpp::Parameter("v_max", 0.9), rclcpp::Parameter("v_slow", 0.8)});
  EXPECT_TRUE(result.successful);
}

TEST_F(ControllerNodeLifecycle, NonfiniteStartupBaselineCannotBeChanged) {
  node_ = std::make_shared<lightnav_controller::ControllerNode>();
  const auto result = node_->set_parameter(rclcpp::Parameter("max_path_deviation_m", 2.5));
  EXPECT_FALSE(result.successful); EXPECT_FALSE(result.reason.empty());
}

TEST_F(ControllerNodeLifecycle, TuningParametersAcceptBothDirections) {
  configureAndActivate();
  for (const auto& name : {"lookahead_m", "search_window_m", "nearest_max_heading_difference_rad",
                           "v_max", "v_slow", "w_max",
                           "w_rotate", "v_avoid", "k_end", "goal_tolerance_m",
                           "rotate_in_place_heading_threshold_rad", "w_path", "w_heading", "w_smooth",
                           "stuck_timeout_s"}) {
    SCOPED_TRACE(name);
    const double initial = node_->get_parameter(name).as_double();
    EXPECT_TRUE(node_->set_parameter(rclcpp::Parameter(name, initial * 1.1)).successful);
    EXPECT_TRUE(node_->set_parameter(rclcpp::Parameter(name, initial * 0.9)).successful);
    EXPECT_TRUE(node_->set_parameter(rclcpp::Parameter(name, initial)).successful);
  }
  const auto count = node_->get_parameter("arc_candidate_count").as_int();
  EXPECT_TRUE(node_->set_parameter(rclcpp::Parameter("arc_candidate_count", count + 1)).successful);
  EXPECT_TRUE(node_->set_parameter(rclcpp::Parameter("arc_candidate_count", count - 1)).successful);
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("arc_candidate_count", 0)).successful);
}

TEST_F(ControllerNodeLifecycle, NearestHeadingLimitDefaultsToTwoRadiansAndRejectsInvalidValues) {
  EXPECT_DOUBLE_EQ(node_->get_parameter("nearest_max_heading_difference_rad").as_double(), 2.0);
  configureAndActivate();
  // 3.15 (above pi) is the documented way to restore the previous behavior.
  EXPECT_TRUE(node_->set_parameter(rclcpp::Parameter("nearest_max_heading_difference_rad", 3.15)).successful);
  for (double invalid : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::infinity()}) {
    SCOPED_TRACE(invalid);
    const auto result = node_->set_parameter(rclcpp::Parameter("nearest_max_heading_difference_rad", invalid));
    EXPECT_FALSE(result.successful);
    EXPECT_FALSE(result.reason.empty());
    EXPECT_DOUBLE_EQ(node_->get_parameter("nearest_max_heading_difference_rad").as_double(), 3.15);
  }
}

TEST_F(ControllerNodeLifecycle, EverySafetyParameterEnforcesStartupBaseline) {
  configureAndActivate();
  for (const auto& entry : std::vector<std::pair<std::string, bool>>{
           {"v_min", false}, {"max_path_deviation_m", false}, {"pose_timeout_s", false},
           {"obstacle_status_timeout_s", false}, {"grid_timeout_s", false},
           {"arc_step_m", false}, {"rejoin_distance_m", false}, {"avoid_trigger_m", true},
           {"avoid_release_m", true}, {"arc_length_m", true}, {"avoid_release_hold_s", true}}) {
    SCOPED_TRACE(entry.first);
    const double initial = node_->get_parameter(entry.first).as_double();
    const double conservative = initial * (entry.second ? 1.01 : 0.99);
    const double unsafe = initial * (entry.second ? 0.99 : 1.01);
    ASSERT_TRUE(node_->set_parameter(rclcpp::Parameter(entry.first, conservative)).successful);
    for (double invalid : {unsafe, std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()}) {
      const auto result = node_->set_parameter(rclcpp::Parameter(entry.first, invalid));
      EXPECT_FALSE(result.successful);
      EXPECT_FALSE(result.reason.empty());
      EXPECT_DOUBLE_EQ(node_->get_parameter(entry.first).as_double(), conservative);
    }
    EXPECT_TRUE(node_->set_parameter(rclcpp::Parameter(entry.first, initial)).successful);
  }
}

TEST_F(ControllerNodeLifecycle, ReadOnlyAndInvalidValuesAreRejected) {
  for (int state = 0; state < 3; ++state) {
    if (state == 1) { ASSERT_EQ(node_->configure().label(), "inactive"); }
    if (state == 2) { ASSERT_EQ(node_->activate().label(), "active"); }
    const auto result = node_->set_parameter(rclcpp::Parameter("use_sim_time", true));
    EXPECT_FALSE(result.successful);
    EXPECT_FALSE(result.reason.empty());
  }
  { const auto result = node_->set_parameter(rclcpp::Parameter("control_hz", 30.0)); EXPECT_FALSE(result.successful); EXPECT_FALSE(result.reason.empty()); }
  { const auto result = node_->set_parameter(rclcpp::Parameter("grid_frame", "map")); EXPECT_FALSE(result.successful); EXPECT_FALSE(result.reason.empty()); }
  for (double invalid : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::infinity()}) {
    const auto old = node_->get_parameter("lookahead_m").as_double();
    const auto result = node_->set_parameter(rclcpp::Parameter("lookahead_m", invalid));
    EXPECT_FALSE(result.successful);
    EXPECT_FALSE(result.reason.empty());
    EXPECT_DOUBLE_EQ(node_->get_parameter("lookahead_m").as_double(), old);
  }
}

TEST_F(ControllerNodeLifecycle, ConfigureRejectsInconsistentOverrides) {
  for (const auto& invalid : {rclcpp::Parameter("v_slow", 1.0),
                              rclcpp::Parameter("avoid_trigger_m", 10.0)}) {
    node_ = std::make_shared<lightnav_controller::ControllerNode>(rclcpp::NodeOptions().parameter_overrides(
        {rclcpp::Parameter("max_path_deviation_m", 2.5), invalid}));
    EXPECT_EQ(node_->configure().label(), "unconfigured");
  }
}

TEST_F(ControllerNodeAvoidWiring, RuntimeChangesPreserveAvoidanceAndPath) {
  spinFor(std::chrono::milliseconds(500), true);
  ASSERT_TRUE(last_status_.has_value());
  ASSERT_EQ(last_status_->active_layer, lightnav_msgs::msg::FollowStatus::LAYER_AVOID);
  ASSERT_TRUE(node_->set_parameter(rclcpp::Parameter("w_path", 2.0)).successful);
  ASSERT_TRUE(node_->set_parameter(rclcpp::Parameter("arc_step_m", 0.05)).successful);
  spinFor(std::chrono::milliseconds(200), true);
  EXPECT_EQ(last_status_->active_layer, lightnav_msgs::msg::FollowStatus::LAYER_AVOID);
}

TEST_F(ControllerNodeAvoidWiring, ParameterServiceValidatesEachValueInOrder) {
  auto client = std::make_shared<rclcpp::AsyncParametersClient>(helper_, "/controller_node");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));
  auto future = client->set_parameters({rclcpp::Parameter("v_max", 0.9),
                                        rclcpp::Parameter("v_slow", 0.8),
                                        rclcpp::Parameter("arc_step_m", 1.0)});
  ASSERT_EQ(executor_.spin_until_future_complete(future, std::chrono::seconds(5)),
            rclcpp::FutureReturnCode::SUCCESS);
  const auto results = future.get();
  ASSERT_EQ(results.size(), 3u);
  EXPECT_TRUE(results[0].successful);
  EXPECT_TRUE(results[1].successful);
  EXPECT_FALSE(results[2].successful);
  EXPECT_FALSE(results[2].reason.empty());
  EXPECT_DOUBLE_EQ(node_->get_parameter("v_max").as_double(), 0.9);
  EXPECT_DOUBLE_EQ(node_->get_parameter("v_slow").as_double(), 0.8);
}

namespace {
std::vector<std::string> captured_logs;
void captureLog(const rcutils_log_location_t*, int, const char*, rcutils_time_point_value_t,
                const char* format, va_list* arguments) {
  char buffer[1024];
  std::vsnprintf(buffer, sizeof(buffer), format, *arguments);
  captured_logs.emplace_back(buffer);
}
}

TEST_F(ControllerNodeLifecycle, ParameterChangesAndRejectionsAreLogged) {
  configureAndActivate();
  captured_logs.clear();
  const auto previous_handler = rcutils_logging_get_output_handler();
  rcutils_logging_set_output_handler(captureLog);
  const auto accepted = node_->set_parameter(rclcpp::Parameter("v_max", 0.5));
  const auto rejected = node_->set_parameter(rclcpp::Parameter("v_max", -1.0));
  rcutils_logging_set_output_handler(previous_handler);
  EXPECT_TRUE(accepted.successful);
  EXPECT_FALSE(rejected.successful);
  EXPECT_TRUE(std::any_of(captured_logs.begin(), captured_logs.end(), [](const auto& line) {
    return line.find("parameter changed: v_max") != std::string::npos;
  }));
  EXPECT_TRUE(std::any_of(captured_logs.begin(), captured_logs.end(), [](const auto& line) {
    return line.find("parameter rejected:") != std::string::npos;
  }));
}

TEST_F(ControllerNodeAvoidWiring, RuntimeSpeedLimitChangesNextPublishedCommand) {
  spinFor(std::chrono::milliseconds(400), false);
  ASSERT_TRUE(last_status_.has_value());
  ASSERT_GT(last_status_->commanded_linear_mps, 0.3);
  const auto result = node_->set_parameters_atomically({rclcpp::Parameter("v_max", 0.3),
                                                         rclcpp::Parameter("v_slow", 0.2)});
  ASSERT_TRUE(result.successful);
  spinFor(std::chrono::milliseconds(150), false);
  ASSERT_TRUE(last_status_.has_value());
  EXPECT_NEAR(last_status_->commanded_linear_mps, 0.3, 1e-5);
}

TEST_F(ControllerNodeAvoidWiring, TurnInPlacePathCommandsPureRotationAtRotateSpeed) {
  spinFor(std::chrono::milliseconds(200), false);
  publishTurnPath(2, 1.0);
  spinFor(std::chrono::milliseconds(300), false);
  ASSERT_TRUE(last_status_.has_value());
  ASSERT_TRUE(last_command_.has_value());
  EXPECT_EQ(last_status_->path_id, 2U);
  EXPECT_EQ(last_status_->state, lightnav_msgs::msg::FollowStatus::OK);
  EXPECT_EQ(last_status_->active_layer, lightnav_msgs::msg::FollowStatus::LAYER_FOLLOW);
  EXPECT_FALSE(last_command_->is_hard_stop);
  EXPECT_DOUBLE_EQ(last_command_->twist.linear.x, 0.0);
  EXPECT_NEAR(last_command_->twist.angular.z, 0.3, 1e-9);
}

TEST_F(ControllerNodeAvoidWiring, TurnInPlaceTurnsRightForAClockwiseTarget) {
  publishTurnPath(2, -1.0);
  spinFor(std::chrono::milliseconds(300), false);
  ASSERT_TRUE(last_command_.has_value());
  EXPECT_DOUBLE_EQ(last_command_->twist.linear.x, 0.0);
  EXPECT_NEAR(last_command_->twist.angular.z, -0.3, 1e-9);
}

TEST_F(ControllerNodeAvoidWiring, TurnInPlaceSpeedIsCappedByWMaxAtRuntime) {
  ASSERT_TRUE(node_->set_parameter(rclcpp::Parameter("w_max", 0.2)).successful);
  publishTurnPath(2, 1.0);
  spinFor(std::chrono::milliseconds(300), false);
  ASSERT_TRUE(last_command_.has_value());
  EXPECT_NEAR(last_command_->twist.angular.z, 0.2, 1e-9);
}

TEST_F(ControllerNodeAvoidWiring, TurnInPlaceReportsPathEndAndStopsWhenAligned) {
  pose_yaw_rad_ = 0.95;
  publishTurnPath(2, 1.0);
  spinFor(std::chrono::milliseconds(300), false);
  ASSERT_TRUE(last_status_.has_value());
  ASSERT_TRUE(last_command_.has_value());
  EXPECT_EQ(last_status_->path_id, 2U);
  EXPECT_EQ(last_status_->state, lightnav_msgs::msg::FollowStatus::AT_PATH_END);
  EXPECT_TRUE(last_command_->is_hard_stop);
  EXPECT_DOUBLE_EQ(last_command_->twist.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(last_command_->twist.angular.z, 0.0);
}

TEST_F(ControllerNodeAvoidWiring, TurnInPlaceHoldsWhileTheStopZoneIsOccupied) {
  is_stop_zone_occupied_ = true;
  publishTurnPath(2, 1.0);
  spinFor(std::chrono::milliseconds(300), false);
  ASSERT_TRUE(last_status_.has_value());
  ASSERT_TRUE(last_command_.has_value());
  EXPECT_EQ(last_status_->state, lightnav_msgs::msg::FollowStatus::BLOCKED);
  EXPECT_TRUE(last_command_->is_hard_stop);
  EXPECT_DOUBLE_EQ(last_command_->twist.angular.z, 0.0);
}

TEST_F(ControllerNodeAvoidWiring, TurnInPlaceStopsWhenObstacleStatusIsStale) {
  publishTurnPath(2, 1.0);
  spinFor(std::chrono::milliseconds(300), false);
  ASSERT_NEAR(last_command_->twist.angular.z, 0.3, 1e-9);
  is_status_published_ = false;
  spinFor(std::chrono::milliseconds(800), false);  // longer than obstacle_status_timeout_s
  EXPECT_EQ(last_status_->state, lightnav_msgs::msg::FollowStatus::OBSTACLE_STALE);
  EXPECT_TRUE(last_command_->is_hard_stop);
  EXPECT_DOUBLE_EQ(last_command_->twist.angular.z, 0.0);
}

TEST_F(ControllerNodeAvoidWiring, TurnInPlaceDoesNotLetTheAvoidLayerTakeOver) {
  publishTurnPath(2, 1.0);
  spinFor(std::chrono::milliseconds(500), true);  // an obstacle in front of the vehicle
  ASSERT_TRUE(last_status_.has_value());
  ASSERT_TRUE(last_command_.has_value());
  EXPECT_EQ(last_status_->active_layer, lightnav_msgs::msg::FollowStatus::LAYER_FOLLOW);
  EXPECT_DOUBLE_EQ(last_command_->twist.linear.x, 0.0);
  EXPECT_NEAR(last_command_->twist.angular.z, 0.3, 1e-9);
}

TEST_F(ControllerNodeAvoidWiring, TurnInPlaceWithoutAValidOrientationHoldsStill) {
  publishTurnPath(2, 1.0, /*has_valid_orientation=*/false);
  spinFor(std::chrono::milliseconds(300), false);
  ASSERT_TRUE(last_status_.has_value());
  ASSERT_TRUE(last_command_.has_value());
  EXPECT_EQ(last_status_->state, lightnav_msgs::msg::FollowStatus::NO_PATH);
  EXPECT_TRUE(last_command_->is_hard_stop);
  EXPECT_DOUBLE_EQ(last_command_->twist.angular.z, 0.0);
}

TEST_F(ControllerNodeAvoidWiring, StopPathEndsATurnImmediately) {
  publishTurnPath(2, 1.0);
  spinFor(std::chrono::milliseconds(300), false);
  ASSERT_NEAR(last_command_->twist.angular.z, 0.3, 1e-9);
  lightnav_msgs::msg::PathWithId stop_path;  // empty poses: mission's stop instruction
  stop_path.session_id = 1;
  stop_path.path_id = 3;
  path_publisher_->publish(stop_path);
  spinFor(std::chrono::milliseconds(200), false);
  EXPECT_EQ(last_status_->path_id, 3U);
  EXPECT_EQ(last_status_->state, lightnav_msgs::msg::FollowStatus::NO_PATH);
  EXPECT_TRUE(last_command_->is_hard_stop);
  EXPECT_DOUBLE_EQ(last_command_->twist.angular.z, 0.0);
}

TEST_F(ControllerNodeAvoidWiring, NewFollowPathEndsATurnAndDrivesAgain) {
  publishTurnPath(2, 1.0);
  spinFor(std::chrono::milliseconds(300), false);
  ASSERT_DOUBLE_EQ(last_command_->twist.linear.x, 0.0);
  lightnav_msgs::msg::PathWithId path;
  path.session_id = 1;
  path.path_id = 3;
  for (int index = 0; index <= 100; ++index) {
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = 0.1 * index;
    pose.pose.orientation.w = 1.0;
    path.path.poses.push_back(pose);
  }
  path_publisher_->publish(path);
  spinFor(std::chrono::milliseconds(300), false);
  EXPECT_EQ(last_status_->path_id, 3U);
  EXPECT_EQ(last_status_->state, lightnav_msgs::msg::FollowStatus::OK);
  EXPECT_GT(last_command_->twist.linear.x, 0.0);
}

TEST_F(ControllerNodeLifecycle, AlignToleranceMustBePositive) {
  ASSERT_EQ(node_->configure().label(), "inactive");
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("align_heading_tolerance_rad", 0.0)).successful);
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("align_heading_tolerance_rad", -0.1)).successful);
  EXPECT_TRUE(node_->set_parameter(rclcpp::Parameter("align_heading_tolerance_rad", 0.2)).successful);
}

// Local plan parameters (issue #113). The layer is off by default.
TEST_F(ControllerNodeLifecycle, LocalPlanParametersHaveSafeDefaultsAndRuntimeClasses) {
  EXPECT_FALSE(node_->get_parameter("local_plan_enabled").as_bool());
  EXPECT_DOUBLE_EQ(node_->get_parameter("local_plan_min_clearance_m").as_double(), 0.25);
  EXPECT_DOUBLE_EQ(node_->get_parameter("local_goal_distance_m").as_double(), 2.5);
  EXPECT_EQ(node_->get_parameter("local_plan_max_expanded_cells").as_int(), 6400);
  EXPECT_DOUBLE_EQ(node_->get_parameter("local_plan_full_speed_clearance_m").as_double(), 0.8);
  EXPECT_DOUBLE_EQ(node_->get_parameter("local_plan_speed_check_m").as_double(), 1.0);
  configureAndActivate();

  // Full speed clearance: safety (only larger); speed check distance: tuning.
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("local_plan_full_speed_clearance_m", 0.5)).successful);
  EXPECT_TRUE(node_->set_parameter(rclcpp::Parameter("local_plan_full_speed_clearance_m", 1.0)).successful);
  EXPECT_TRUE(node_->set_parameter(rclcpp::Parameter("local_plan_speed_check_m", 0.5)).successful);
  EXPECT_TRUE(node_->set_parameter(rclcpp::Parameter("local_plan_speed_check_m", 2.0)).successful);
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("local_plan_speed_check_m", 0.0)).successful);

  // Read-only after construction.
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("local_plan_enabled", true)).successful);
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("local_plan_max_expanded_cells", 100)).successful);
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("local_plan_publish_rate_hz", 1.0)).successful);

  // Tuning: both directions. The clearance weight may be 0 (shortest path).
  EXPECT_TRUE(node_->set_parameter(rclcpp::Parameter("local_goal_distance_m", 2.0)).successful);
  EXPECT_TRUE(node_->set_parameter(rclcpp::Parameter("local_goal_distance_m", 3.0)).successful);
  EXPECT_TRUE(node_->set_parameter(rclcpp::Parameter("local_plan_clearance_weight", 0.0)).successful);
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("local_plan_clearance_weight", -1.0)).successful);
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("local_plan_lookahead_m", 0.0)).successful);

  // Safety: only to the conservative side of the startup value (larger).
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("local_plan_min_clearance_m", 0.1)).successful);
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("local_plan_min_clearance_m", 0.0)).successful);
  EXPECT_TRUE(node_->set_parameter(rclcpp::Parameter("local_plan_min_clearance_m", 0.4)).successful);
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("local_plan_command_check_m", 0.3)).successful);
  EXPECT_TRUE(node_->set_parameter(rclcpp::Parameter("local_plan_command_check_m", 0.8)).successful);
}

TEST_F(ControllerNodeLifecycle, ConfigureActivateAndShutdownWorkWithLocalPlanEnabled) {
  auto enabled_node = std::make_shared<lightnav_controller::ControllerNode>(
      rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("max_path_deviation_m", 2.5),
                                                 rclcpp::Parameter("local_plan_enabled", true)}));
  ASSERT_EQ(enabled_node->configure().label(), "inactive");
  ASSERT_EQ(enabled_node->activate().label(), "active");
  // A runtime change reaches the live layer without error.
  EXPECT_TRUE(enabled_node->set_parameter(rclcpp::Parameter("local_goal_distance_m", 2.0)).successful);
  EXPECT_EQ(enabled_node->shutdown().label(), "finalized");
  EXPECT_TRUE(enabled_node->isReleased());
}

TEST_F(ControllerNodeLifecycle, ConfigureFailsOnInvalidLocalPlanParameters) {
  auto invalid_node = std::make_shared<lightnav_controller::ControllerNode>(
      rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("max_path_deviation_m", 2.5),
                                                 rclcpp::Parameter("local_plan_min_clearance_m", -0.1)}));
  EXPECT_EQ(invalid_node->configure().label(), "unconfigured");
}

TEST_F(ControllerNodeLifecycle, ClearMemoryParametersAreReadOnlyWithDefaults) {
  EXPECT_TRUE(node_->get_parameter("clear_memory_on_stuck").as_bool());
  EXPECT_DOUBLE_EQ(node_->get_parameter("clear_memory_min_interval_s").as_double(), 30.0);
  EXPECT_EQ(node_->get_parameter("clear_memory_service").as_string(), "/obstacle_monitor/clear_memory");
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("clear_memory_on_stuck", false)).successful);
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("clear_memory_min_interval_s", 60.0)).successful);
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("clear_memory_service", "/other")).successful);
  EXPECT_DOUBLE_EQ(node_->get_parameter("clear_memory_hold_s").as_double(), 3.0);
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("clear_memory_hold_s", 5.0)).successful);
}

TEST_F(ControllerNodeLifecycle, ConfigureRejectsInvalidClearMemoryParameters) {
  for (const auto& invalid : {rclcpp::Parameter("clear_memory_min_interval_s", 0.0),
                              rclcpp::Parameter("clear_memory_min_interval_s", -1.0),
                              rclcpp::Parameter("clear_memory_min_interval_s",
                                                std::numeric_limits<double>::quiet_NaN()),
                              rclcpp::Parameter("clear_memory_service", ""),
                              rclcpp::Parameter("clear_memory_hold_s", 0.0),
                              rclcpp::Parameter("clear_memory_hold_s",
                                                std::numeric_limits<double>::infinity())}) {
    SCOPED_TRACE(invalid.get_name() + "=" + invalid.value_to_string());
    node_ = std::make_shared<lightnav_controller::ControllerNode>(rclcpp::NodeOptions().parameter_overrides(
        {rclcpp::Parameter("max_path_deviation_m", 2.5), invalid}));
    EXPECT_EQ(node_->configure().label(), "unconfigured");
  }
}

namespace {

// Drives the node into STUCK (blocked path and occupied stop zone) with a fake obstacle_monitor
// clear_memory service on a helper node.
class ControllerNodeClearMemoryOnStuck : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void startNode(bool is_clear_enabled) {
    node_ = std::make_shared<lightnav_controller::ControllerNode>(rclcpp::NodeOptions().parameter_overrides(
        {rclcpp::Parameter("max_path_deviation_m", 2.5), rclcpp::Parameter("stuck_timeout_s", 0.3),
         rclcpp::Parameter("stuck_rotate_after_s", kRotateAfterSeconds),
         rclcpp::Parameter("clear_memory_hold_s", 1.0),
         rclcpp::Parameter("clear_memory_on_stuck", is_clear_enabled)}));
    ASSERT_EQ(node_->configure().label(), "inactive");
    ASSERT_EQ(node_->activate().label(), "active");
    helper_ = std::make_shared<rclcpp::Node>("controller_clear_memory_test_helper");
    service_ = helper_->create_service<std_srvs::srv::Trigger>(
        "/obstacle_monitor/clear_memory",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          ++service_call_count_;
          // Like obstacle_monitor: the clear makes ObstacleStatus stale and stops the grid.
          stale_until_ = std::chrono::steady_clock::now() + kClearStaleDuration;
          response->success = true;
          response->message = "cleared 0 remembered cells";
        });
    path_publisher_ = helper_->create_publisher<lightnav_msgs::msg::PathWithId>(
        "/lightnav/path", rclcpp::QoS(1).reliable().transient_local());
    pose_publisher_ = helper_->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/lightnav/pose", rclcpp::QoS(10).reliable());
    status_publisher_ = helper_->create_publisher<lightnav_msgs::msg::ObstacleStatus>(
        "/lightnav/obstacle_status", rclcpp::QoS(10).reliable());
    grid_publisher_ = helper_->create_publisher<nav_msgs::msg::OccupancyGrid>(
        "/lightnav/local_grid", rclcpp::QoS(1).reliable());
    follow_subscription_ = helper_->create_subscription<lightnav_msgs::msg::FollowStatus>(
        "/lightnav/follow_status", rclcpp::QoS(10).reliable(),
        [this](lightnav_msgs::msg::FollowStatus::ConstSharedPtr message) {
          stuck_status_count_ += message->is_stuck ? 1 : 0;
          const auto received_at = std::chrono::steady_clock::now();
          if (message->is_stuck && !first_stuck_at_) { first_stuck_at_ = received_at; }
          if (message->commanded_angular_rps != 0.0F && !first_rotation_at_) {
            first_rotation_at_ = received_at;
          }
        });
    executor_.add_node(node_->get_node_base_interface());
    executor_.add_node(helper_);
    lightnav_msgs::msg::PathWithId path;
    path.session_id = 1;
    path.path_id = 1;
    for (int index = 0; index <= 100; ++index) {
      geometry_msgs::msg::PoseStamped pose;
      pose.pose.position.x = 0.1 * index;
      pose.pose.orientation.w = 1.0;
      path.path.poses.push_back(pose);
    }
    path_publisher_->publish(path);
  }

  void TearDown() override {
    if (helper_) { executor_.remove_node(helper_); }
    if (node_) { executor_.remove_node(node_->get_node_base_interface()); }
  }

  // The whole grid is occupied ahead of the robot, and the stop zone is reported occupied.
  void spinStuckFor(std::chrono::milliseconds duration) {
    nav_msgs::msg::OccupancyGrid grid;
    grid.header.frame_id = "base_link";
    grid.info.origin.orientation.w = 1.0;
    grid.info.width = 80;
    grid.info.height = 80;
    grid.info.resolution = 0.1F;
    grid.info.origin.position.x = -2.0;
    grid.info.origin.position.y = -4.0;
    grid.data.assign(80 * 80, 0);
    for (int row = 0; row < 80; ++row) {
      for (int column = 25; column < 80; ++column) {  // x >= 0.5
        grid.data[row * 80 + column] = 100;
      }
    }
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end) {
      geometry_msgs::msg::PoseStamped pose;
      pose.pose.orientation.w = 1.0;
      pose_publisher_->publish(pose);
      const bool is_clear_stale = std::chrono::steady_clock::now() < stale_until_;
      lightnav_msgs::msg::ObstacleStatus status;
      status.is_stop_zone_occupied = true;
      status.is_input_stale = is_clear_stale;
      status_publisher_->publish(status);
      if (!is_clear_stale) { grid_publisher_->publish(grid); }
      executor_.spin_some(std::chrono::milliseconds(20));
    }
  }

  std::shared_ptr<lightnav_controller::ControllerNode> node_;
  std::shared_ptr<rclcpp::Node> helper_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr service_;
  rclcpp::Publisher<lightnav_msgs::msg::PathWithId>::SharedPtr path_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_publisher_;
  rclcpp::Publisher<lightnav_msgs::msg::ObstacleStatus>::SharedPtr status_publisher_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_publisher_;
  rclcpp::Subscription<lightnav_msgs::msg::FollowStatus>::SharedPtr follow_subscription_;
  // Seconds from the first STUCK status to the first rotating command.
  double stuckToRotationSeconds() const {
    if (!first_stuck_at_ || !first_rotation_at_) { return std::numeric_limits<double>::infinity(); }
    return std::chrono::duration<double>(*first_rotation_at_ - *first_stuck_at_).count();
  }

  static constexpr double kRotateAfterSeconds = 0.8;
  static constexpr std::chrono::milliseconds kClearStaleDuration{500};
  int service_call_count_{0};
  int stuck_status_count_{0};
  std::chrono::steady_clock::time_point stale_until_{};
  std::optional<std::chrono::steady_clock::time_point> first_stuck_at_;
  std::optional<std::chrono::steady_clock::time_point> first_rotation_at_;
};

}  // namespace

TEST_F(ControllerNodeClearMemoryOnStuck, StuckRequestsClearOnceInOneEpisode) {
  startNode(true);
  captured_logs.clear();
  const auto previous_handler = rcutils_logging_get_output_handler();
  rcutils_logging_set_output_handler(captureLog);
  // Stuck after 0.3 s, then stays stuck for well over a second.
  spinStuckFor(std::chrono::milliseconds(2000));
  rcutils_logging_set_output_handler(previous_handler);
  EXPECT_GT(stuck_status_count_, 10);
  EXPECT_EQ(service_call_count_, 1);
  EXPECT_EQ(node_->clearMemoryRequestCount(), 1);
  EXPECT_TRUE(std::any_of(captured_logs.begin(), captured_logs.end(), [](const auto& line) {
    return line.find("STUCK: requesting obstacle memory clear") != std::string::npos;
  }));
  EXPECT_TRUE(std::any_of(captured_logs.begin(), captured_logs.end(), [](const auto& line) {
    return line.find("obstacle memory clear succeeded") != std::string::npos;
  }));
}

TEST_F(ControllerNodeClearMemoryOnStuck, DisabledNeverRequestsClear) {
  startNode(false);
  spinStuckFor(std::chrono::milliseconds(1500));
  EXPECT_GT(stuck_status_count_, 10);
  EXPECT_EQ(service_call_count_, 0);
  EXPECT_EQ(node_->clearMemoryRequestCount(), 0);
}

TEST_F(ControllerNodeClearMemoryOnStuck, ClearDoesNotDelayTheStuckRotation) {
  // Arrange: the clear stales ObstacleStatus for 0.5 s, shorter than stuck_rotate_after_s
  // (as on the robot: memory_reset_report_s 2 s, stuck_rotate_after_s 2 s).
  startNode(true);
  // Act
  spinStuckFor(std::chrono::milliseconds(3000));
  // Assert: one clear, and the rotation starts stuck_rotate_after_s after STUCK as without it.
  // Without the hold the wait would restart after the stale period: about 0.5 + 0.3 + 0.8 s.
  EXPECT_EQ(service_call_count_, 1);
  const double delay_s = stuckToRotationSeconds();
  EXPECT_GE(delay_s, kRotateAfterSeconds - 0.15);
  EXPECT_LE(delay_s, kRotateAfterSeconds + 0.3);
}

TEST_F(ControllerNodeClearMemoryOnStuck, ReferenceRotationDelayWithoutClear) {
  startNode(false);
  spinStuckFor(std::chrono::milliseconds(3000));
  EXPECT_EQ(service_call_count_, 0);
  const double delay_s = stuckToRotationSeconds();
  EXPECT_GE(delay_s, kRotateAfterSeconds - 0.15);
  EXPECT_LE(delay_s, kRotateAfterSeconds + 0.3);
}
