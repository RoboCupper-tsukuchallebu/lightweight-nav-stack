// Issue #140: ~/evaluate_initial_pose of the node (refusals, values, read-only, busy). A binary of its own:
// test_localization_node is close to its ctest time limit.

#include <lightnav_msgs/srv/evaluate_pose.hpp>

#include "localization_node_test_fixture.hpp"

using EvaluatePose = lightnav_msgs::srv::EvaluatePose;

namespace {

constexpr char kServiceName[] = "/localization_node/evaluate_initial_pose";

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

class PoseEvaluationNodeTest : public LocalizationNodeTest {
 protected:
  void create_evaluation_node(const rclcpp::NodeOptions& options) {
    create_node(options);
    evaluate_client_ = helper_->create_client<EvaluatePose>(kServiceName);
  }

  void TearDown() override {
    evaluate_client_.reset();
    LocalizationNodeTest::TearDown();
  }

  rclcpp::Client<EvaluatePose>::SharedFuture send_evaluation(double x, double y, double yaw) {
    auto request = std::make_shared<EvaluatePose::Request>();
    request->x = x;
    request->y = y;
    request->yaw = yaw;
    return evaluate_client_->async_send_request(request).future.share();
  }

  // Waits for the answer while `inputs` keep flowing; nullptr on a time-out.
  EvaluatePose::Response::SharedPtr wait_for_answer(const rclcpp::Client<EvaluatePose>::SharedFuture& future,
                                                    int inputs, std::chrono::milliseconds timeout = 10000ms) {
    const bool is_ready = run_until(
        [&future]() { return future.wait_for(0ms) == std::future_status::ready; }, timeout, inputs);
    if (!is_ready) return nullptr;
    return future.get();
  }

  EvaluatePose::Response::SharedPtr evaluate(double x, double y, double yaw, int inputs) {
    if (!evaluate_client_->wait_for_service(2s)) return nullptr;
    return wait_for_answer(send_evaluation(x, y, yaw), inputs);
  }

  rclcpp::Client<EvaluatePose>::SharedPtr evaluate_client_;
};

TEST_F(PoseEvaluationNodeTest, RefusesWhileInactive) {
  create_evaluation_node(make_options(map_file_.string(), map_yaml_.string()));
  ASSERT_EQ(node_->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  const auto response = evaluate(kTruthPosition.x(), kTruthPosition.y(), kTruthYaw, 0);
  ASSERT_NE(response, nullptr);
  EXPECT_FALSE(response->success);
  EXPECT_EQ(response->message, "localization node is not active");
  EXPECT_FALSE(response->would_track);
}

TEST_F(PoseEvaluationNodeTest, RefusesInMappingMode) {
  create_evaluation_node(make_mapping_options(temp_directory_ / "mapping_output"));
  bring_up();
  const auto response = evaluate(kTruthPosition.x(), kTruthPosition.y(), kTruthYaw, kInputWheel | kInputScans);
  ASSERT_NE(response, nullptr);
  EXPECT_FALSE(response->success);
  EXPECT_EQ(response->message, "evaluate_initial_pose is not available in mapping mode");
}

TEST_F(PoseEvaluationNodeTest, RefusesWithoutAScan) {
  create_evaluation_node(make_options(map_file_.string(), map_yaml_.string()));
  bring_up();
  const auto response = evaluate(kTruthPosition.x(), kTruthPosition.y(), kTruthYaw, kInputWheel);
  ASSERT_NE(response, nullptr);
  EXPECT_FALSE(response->success);
  EXPECT_NE(response->message.find("no deskewed scan"), std::string::npos) << response->message;
}

TEST_F(PoseEvaluationNodeTest, RefusesNonFiniteCandidates) {
  create_evaluation_node(make_options(map_file_.string(), map_yaml_.string()));
  bring_up();
  run_for(600ms, kInputWheel | kInputScans);
  const auto response =
      evaluate(std::numeric_limits<double>::quiet_NaN(), 0.0, kTruthYaw, kInputWheel | kInputScans);
  ASSERT_NE(response, nullptr);
  EXPECT_FALSE(response->success);
  EXPECT_EQ(response->message, "x, y and yaw must be finite");
}

// The main use: before any initial pose, the viewer asks about a candidate near where the robot really is.
TEST_F(PoseEvaluationNodeTest, CandidateNearTheTruthWouldTrackBeforeInitialization) {
  create_evaluation_node(make_options(map_file_.string(), map_yaml_.string()));
  bring_up();
  run_for(600ms, kInputWheel | kInputScans);
  const double offset_x = 0.3;
  const double offset_y = -0.2;
  const double offset_yaw = 0.05;
  const auto response = evaluate(kTruthPosition.x() + offset_x, kTruthPosition.y() + offset_y,
                                 kTruthYaw + offset_yaw, kInputWheel | kInputScans);
  ASSERT_NE(response, nullptr);
  ASSERT_TRUE(response->success) << response->message;
  EXPECT_TRUE(response->would_track) << response->message;
  EXPECT_GE(response->inlier_ratio, node_->get_parameter("map_inlier_ratio_min").as_double());
  EXPECT_NEAR(response->refined_dx, -offset_x, 0.1);
  EXPECT_NEAR(response->refined_dy, -offset_y, 0.1);
  EXPECT_NEAR(response->refined_dyaw, -offset_yaw, 0.02);
  // Read-only: the evaluation did not start the localization.
  run_for(500ms, kInputWheel | kInputScans);
  EXPECT_EQ(last_status_.state, LocalizationStatus::INITIALIZING);
  EXPECT_EQ(odom_count_, 0);
}

TEST_F(PoseEvaluationNodeTest, CandidateFacingTheWrongWayWouldNotTrack) {
  create_evaluation_node(make_options(map_file_.string(), map_yaml_.string()));
  bring_up();
  run_for(600ms, kInputWheel | kInputScans);
  const auto response =
      evaluate(kTruthPosition.x(), kTruthPosition.y(), kTruthYaw + 0.5 * M_PI, kInputWheel | kInputScans);
  ASSERT_NE(response, nullptr);
  ASSERT_TRUE(response->success) << response->message;
  EXPECT_FALSE(response->would_track);
}

// While TRACKING, a bad candidate is evaluated without moving the estimate, and odom keeps flowing during it.
TEST_F(PoseEvaluationNodeTest, EvaluationWhileTrackingChangesNothing) {
  create_evaluation_node(make_options(map_file_.string(), map_yaml_.string()));
  bring_up();
  start_tracking_at_truth();
  run_for(500ms, kInputWheel | kInputScans);
  ASSERT_EQ(last_status_.state, LocalizationStatus::TRACKING);
  const std::string error_before = last_status_.last_error;

  WorkerGate gate;
  node_->set_pose_evaluation_hook_for_test(gate.hook());
  auto future = send_evaluation(kTruthPosition.x() + 2.0, kTruthPosition.y() + 1.0, kTruthYaw + 0.5 * M_PI);
  ASSERT_TRUE(run_until([&gate]() { return gate.entered_count() == 1; }, 3000ms, kInputWheel | kInputScans));
  // The worker is held: the executor must keep publishing odom at the truth meanwhile.
  const int odom_count_while_held = odom_count_;
  run_for(500ms, kInputWheel | kInputScans);
  EXPECT_GT(odom_count_, odom_count_while_held + 5);
  gate.release();
  const auto response = wait_for_answer(future, kInputWheel | kInputScans);
  ASSERT_NE(response, nullptr);
  ASSERT_TRUE(response->success) << response->message;
  EXPECT_FALSE(response->would_track);

  run_for(1000ms, kInputWheel | kInputScans);
  EXPECT_EQ(last_status_.state, LocalizationStatus::TRACKING);
  EXPECT_EQ(last_status_.last_error, error_before);
  EXPECT_NEAR(last_odom_.pose.pose.position.x, kTruthPosition.x(), 0.2);
  EXPECT_NEAR(last_odom_.pose.pose.position.y, kTruthPosition.y(), 0.2);
  EXPECT_NEAR(yaw_from_quaternion(last_odom_.pose.pose.orientation), kTruthYaw, 0.05);
}

TEST_F(PoseEvaluationNodeTest, RefusesWhileAnEvaluationRuns) {
  create_evaluation_node(make_options(map_file_.string(), map_yaml_.string()));
  bring_up();
  run_for(600ms, kInputWheel | kInputScans);
  ASSERT_TRUE(evaluate_client_->wait_for_service(2s));

  WorkerGate gate;
  node_->set_pose_evaluation_hook_for_test(gate.hook());
  auto first = send_evaluation(kTruthPosition.x(), kTruthPosition.y(), kTruthYaw);
  ASSERT_TRUE(run_until([&gate]() { return gate.entered_count() == 1; }, 3000ms, kInputWheel | kInputScans));
  const auto second = wait_for_answer(send_evaluation(kTruthPosition.x(), kTruthPosition.y(), kTruthYaw),
                                      kInputWheel | kInputScans, 3000ms);
  ASSERT_NE(second, nullptr);
  EXPECT_FALSE(second->success);
  EXPECT_EQ(second->message, "busy");
  EXPECT_EQ(first.wait_for(0ms), std::future_status::timeout);

  gate.release();
  const auto first_response = wait_for_answer(first, kInputWheel | kInputScans);
  ASSERT_NE(first_response, nullptr);
  EXPECT_TRUE(first_response->success) << first_response->message;
  EXPECT_TRUE(first_response->would_track);

  // Free again once answered.
  node_->set_pose_evaluation_hook_for_test({});
  const auto third = evaluate(kTruthPosition.x(), kTruthPosition.y(), kTruthYaw, kInputWheel | kInputScans);
  ASSERT_NE(third, nullptr);
  EXPECT_TRUE(third->success) << third->message;
}

TEST_F(PoseEvaluationNodeTest, DeactivateAnswersARunningEvaluation) {
  create_evaluation_node(make_options(map_file_.string(), map_yaml_.string()));
  bring_up();
  run_for(600ms, kInputWheel | kInputScans);
  ASSERT_TRUE(evaluate_client_->wait_for_service(2s));

  WorkerGate gate;
  node_->set_pose_evaluation_hook_for_test(gate.hook());
  auto future = send_evaluation(kTruthPosition.x(), kTruthPosition.y(), kTruthYaw);
  ASSERT_TRUE(run_until([&gate]() { return gate.entered_count() == 1; }, 3000ms, kInputWheel | kInputScans));
  gate.release();  // deactivate waits for the worker
  ASSERT_EQ(node_->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  const auto response = wait_for_answer(future, 0, 3000ms);
  ASSERT_NE(response, nullptr);
  EXPECT_FALSE(response->success);
  EXPECT_EQ(response->message, "localization node deactivated during the evaluation");
}
