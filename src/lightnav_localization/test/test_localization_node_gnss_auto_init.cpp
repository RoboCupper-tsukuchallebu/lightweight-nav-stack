// Issue #141: GNSS の fix から初期位置を自動で決める。置いた姿勢のまわりの探索（半径・全周）を使い、対象は RTK の Fix・Float
// だけ。test_localization_node が ctest の時間の上限に近いので、別の実行ファイルにしている。

#include <atomic>

#include "localization_node_test_fixture.hpp"
#include "worker_gate.hpp"

namespace {

constexpr int8_t kStatusSinglePoint = 0;
constexpr int8_t kStatusRtkFloat = 1;
constexpr int8_t kStatusRtkFix = 2;
constexpr double kNearbyOffsetM = 1.0;    // 真値のアンテナ位置から東へずらした fix（RTK でも探索の入口の誤差を想定）
constexpr double kRtkFixOffsetM = 0.3;    // RTK Fix の誤差（cm 級だが、余裕を見て 0.3 m）。Fix のアンカー半径（0.7 m）の内側
constexpr double kOutsideMapOffsetM = 100.0;  // 地図の外: 探索は当たりを見つけられない
constexpr double kPositionToleranceM = 0.3;
constexpr double kYawToleranceRad = 0.1;

}  // namespace

class GnssAutoInitNodeTest : public LocalizationNodeTest {
 protected:
  rclcpp::NodeOptions make_gnss_auto_init_options(double retry_interval_s = 10.0) const {
    rclcpp::NodeOptions options = make_options(map_file_.string(), map_yaml_.string());
    options.append_parameter_override("gnss_auto_init_retry_interval_s", retry_interval_s);
    return options;
  }

  void start_node(const rclcpp::NodeOptions& options) {
    create_node(options);
    bring_up();
    run_for(600ms, kInputWheel | kInputScans);
  }

  // 車輪とスキャンは真値で流し、200 ms ごとに 1 つ fix を出しながら、条件が満たされるまで待つ。
  bool run_with_fixes_until(const std::function<bool()>& condition, std::chrono::milliseconds timeout, int8_t status,
                            double east_offset_m) {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < end) {
      if (condition()) return true;
      run_with_fixes(200ms, 200ms, status, east_offset_m);
    }
    return condition();
  }

  std::string state_diagnostic(const std::string& key) const {
    const auto state = diagnostics_values_.find("localization_node: state");
    if (state == diagnostics_values_.end()) return "";
    const auto found = state->second.find(key);
    return found == state->second.end() ? "" : found->second;
  }

  Eigen::Vector2d last_odom_position() const {
    return {last_odom_.pose.pose.position.x, last_odom_.pose.pose.position.y};
  }

  void expect_started_at_truth() {
    EXPECT_NEAR(last_odom_position().x(), kTruthPosition.x(), kPositionToleranceM);
    EXPECT_NEAR(last_odom_position().y(), kTruthPosition.y(), kPositionToleranceM);
    EXPECT_NEAR(yaw_from_quaternion(last_odom_.pose.pose.orientation), kTruthYaw, kYawToleranceRad);
  }

  // 失敗する探索（地図の外の fix）を数える hook。止めずに数だけ数える。
  std::shared_ptr<std::atomic<int>> count_worker_starts() {
    auto started_count = std::make_shared<std::atomic<int>>(0);
    node_->set_initial_pose_search_hook_for_test([started_count]() { started_count->fetch_add(1); });
    return started_count;
  }
};

// 主な使い方: RTK Fix の fix で、置かなくても初期位置が決まって始まる。
TEST_F(GnssAutoInitNodeTest, RtkFixDecidesTheInitialPoseAndSaysSo) {
  start_node(make_gnss_auto_init_options());
  ASSERT_TRUE(run_with_fixes_until([this]() { return odom_count_ > 0; }, 15000ms, kStatusRtkFix, kNearbyOffsetM))
      << "last_error: " << last_status_.last_error;
  expect_started_at_truth();
  ASSERT_TRUE(run_with_fixes_until([this]() { return last_status_.state == LocalizationStatus::TRACKING; }, 10000ms,
                                   kStatusRtkFix, kNearbyOffsetM));

  // status（last_error）・diagnostics・ログに「GNSS で自動で決まった」（当たり、Fix/Float、動いた量）が出る。
  ASSERT_TRUE(run_with_fixes_until([this]() { return state_diagnostic("gnss_auto_init_state") == "decided"; }, 5000ms,
                                   kStatusRtkFix, kNearbyOffsetM));
  EXPECT_EQ(state_diagnostic("gnss_auto_init_fix"), "Fix");
  EXPECT_EQ(state_diagnostic("initial_pose_source"), "gnss");
  EXPECT_EQ(state_diagnostic("gnss_auto_init_attempts"), "1");
  EXPECT_EQ(state_diagnostic("initial_pose_search_result"), "found");
  EXPECT_GE(std::stod(state_diagnostic("gnss_auto_init_moved_m")), 0.0);
  EXPECT_GE(std::stod(state_diagnostic("initial_pose_search_inlier_ratio")),
            node_->get_parameter("map_inlier_ratio_min").as_double());
  EXPECT_NE(last_status_.last_error.find("GNSS auto initial pose: decided from the RTK Fix fix; hit (inlier ratio"),
            std::string::npos)
      << last_status_.last_error;
  EXPECT_NE(last_status_.last_error.find("m from the antenna position"), std::string::npos) << last_status_.last_error;
}

TEST_F(GnssAutoInitNodeTest, RtkFloatDecidesToo) {
  start_node(make_gnss_auto_init_options());
  ASSERT_TRUE(run_with_fixes_until([this]() { return odom_count_ > 0; }, 15000ms, kStatusRtkFloat, kNearbyOffsetM))
      << "last_error: " << last_status_.last_error;
  expect_started_at_truth();
  ASSERT_TRUE(run_with_fixes_until([this]() { return state_diagnostic("gnss_auto_init_state") == "decided"; }, 5000ms,
                                   kStatusRtkFloat, kNearbyOffsetM));
  EXPECT_EQ(state_diagnostic("gnss_auto_init_fix"), "Float");
}

// RTK Fix の fix がアンカー半径（レバーアーム 0.2 m + 余裕 0.5 m）の内側なら、その近くで決まる（fix が正しかった）。
TEST_F(GnssAutoInitNodeTest, RtkFixNearTheAntennaDecidesWithinTheAnchorRadius) {
  start_node(make_gnss_auto_init_options());
  ASSERT_TRUE(run_with_fixes_until([this]() { return state_diagnostic("gnss_auto_init_state") == "decided"; }, 15000ms,
                                   kStatusRtkFix, kRtkFixOffsetM))
      << "last_error: " << last_status_.last_error;
  EXPECT_EQ(state_diagnostic("gnss_auto_init_anchor_radius_m"), "0.70");
  EXPECT_EQ(state_diagnostic("gnss_auto_init_within_anchor"), "true");
  EXPECT_LE(std::stod(state_diagnostic("gnss_auto_init_moved_m")), 0.7);
  expect_started_at_truth();
  EXPECT_NE(last_status_.last_error.find("within the anchor radius 0.70 m"), std::string::npos) << last_status_.last_error;
}

// Float は固定の半径 2.0 m。fix が 1 m ずれていても内側。
TEST_F(GnssAutoInitNodeTest, RtkFloatUsesTheFixedAnchorRadius) {
  start_node(make_gnss_auto_init_options());
  ASSERT_TRUE(run_with_fixes_until([this]() { return state_diagnostic("gnss_auto_init_state") == "decided"; }, 15000ms,
                                   kStatusRtkFloat, kNearbyOffsetM))
      << "last_error: " << last_status_.last_error;
  EXPECT_EQ(state_diagnostic("gnss_auto_init_anchor_radius_m"), "2.00");
  EXPECT_EQ(state_diagnostic("gnss_auto_init_within_anchor"), "true");
}

// 半径はパラメータで変えられ、Fix はレバーアームの水平の長さに余裕を足す。
TEST_F(GnssAutoInitNodeTest, TheAnchorRadiiFollowTheParameters) {
  rclcpp::NodeOptions options = make_gnss_auto_init_options();
  options.append_parameter_override("gnss_auto_init_fix_anchor_margin_m", 1.3);
  options.append_parameter_override("gnss_auto_init_float_anchor_radius_m", 3.5);
  start_node(options);
  ASSERT_TRUE(run_with_fixes_until([this]() { return state_diagnostic("gnss_auto_init_attempts") == "1"; }, 15000ms,
                                   kStatusRtkFix, kRtkFixOffsetM));
  EXPECT_EQ(state_diagnostic("gnss_auto_init_anchor_radius_m"), "1.50");  // 0.2 + 1.3
}

// 下限を Fix にすると、Float では決めない。
TEST_F(GnssAutoInitNodeTest, TheLowestStatusCanBeRaisedToFix) {
  rclcpp::NodeOptions options = make_gnss_auto_init_options();
  options.append_parameter_override("gnss_auto_init_min_status", 2);
  start_node(options);
  const auto started_count = count_worker_starts();
  run_with_fixes(2500ms, 200ms, kStatusRtkFloat, kNearbyOffsetM);
  EXPECT_EQ(started_count->load(), 0);
  EXPECT_EQ(odom_count_, 0);
  ASSERT_TRUE(run_with_fixes_until([this]() { return odom_count_ > 0; }, 15000ms, kStatusRtkFix, kNearbyOffsetM));
}

// 単独測位の fix では決めない。初期位置を待つ（探索も始めない）。
TEST_F(GnssAutoInitNodeTest, SinglePointFixNeverDecidesTheInitialPose) {
  start_node(make_gnss_auto_init_options());
  const auto started_count = count_worker_starts();
  run_with_fixes(3000ms, 200ms, kStatusSinglePoint, 0.0);
  EXPECT_EQ(started_count->load(), 0);
  EXPECT_EQ(odom_count_, 0);
  EXPECT_EQ(last_status_.state, LocalizationStatus::INITIALIZING);
  ASSERT_TRUE(run_until([this]() { return state_diagnostic("gnss_auto_init_state") == "waiting_for_rtk_fix"; }, 3000ms,
                        kInputWheel | kInputScans));
  EXPECT_EQ(state_diagnostic("gnss_auto_init_attempts"), "0");
  // 単独測位のあとに RTK が来れば決まる（待っていただけで、止まってはいない）。
  ASSERT_TRUE(run_with_fixes_until([this]() { return odom_count_ > 0; }, 15000ms, kStatusRtkFix, kNearbyOffsetM));
}

TEST_F(GnssAutoInitNodeTest, DisabledNeverStartsASearch) {
  rclcpp::NodeOptions options = make_gnss_auto_init_options();
  options.append_parameter_override("gnss_auto_init_enabled", false);
  start_node(options);
  const auto started_count = count_worker_starts();
  run_with_fixes(2500ms, 200ms, kStatusRtkFix, kNearbyOffsetM);
  EXPECT_EQ(started_count->load(), 0);
  EXPECT_EQ(odom_count_, 0);
  ASSERT_TRUE(run_until([this]() { return state_diagnostic("gnss_auto_init_state") == "disabled"; }, 3000ms,
                        kInputWheel | kInputScans));
}

// 決まらなかったら何も置かず（yaw 合わせへ落とさず）、間隔を空けるまで次を始めない。
TEST_F(GnssAutoInitNodeTest, AFailedSearchWaitsForTheIntervalBeforeTheNextOne) {
  start_node(make_gnss_auto_init_options(10.0));
  const auto started_count = count_worker_starts();
  ASSERT_TRUE(run_with_fixes_until([this]() { return state_diagnostic("gnss_auto_init_state") == "retry_wait"; }, 10000ms,
                                   kStatusRtkFix, kOutsideMapOffsetM))
      << "last_error: " << last_status_.last_error;
  run_with_fixes(3000ms, 200ms, kStatusRtkFix, kOutsideMapOffsetM);  // 5 Hz の fix が 15 個来ても、10 s の間は始めない
  EXPECT_LE(started_count->load(), 1);
  EXPECT_EQ(state_diagnostic("gnss_auto_init_attempts"), "1");
  EXPECT_EQ(odom_count_, 0);
  EXPECT_EQ(last_status_.state, LocalizationStatus::INITIALIZING);
  EXPECT_GT(std::stod(state_diagnostic("gnss_auto_init_next_try_in_s")), 0.0);
  EXPECT_NE(last_status_.last_error.find("GNSS auto initial pose: not decided"), std::string::npos) << last_status_.last_error;
  EXPECT_NE(last_status_.last_error.find("trying again at the first RTK fix after 10 s"), std::string::npos)
      << last_status_.last_error;
  // 置いた位置を残さない: ビューアで置いた位置と区別がつかなくなり、次の試しも止まってしまうから。yaw 合わせの警告も出ない。
  EXPECT_EQ(last_status_.last_error.find("initial yaw alignment"), std::string::npos) << last_status_.last_error;
  EXPECT_EQ(state_diagnostic("initial_pose_source"), "");
}

// 間隔が過ぎたあとの次の fix で、もう一度試す。探索の間（worker が止まっている間）も node は status を出し続ける。
TEST_F(GnssAutoInitNodeTest, TheNodeKeepsAnsweringWhileTheWorkerRunsAndTriesAgainAfterTheInterval) {
  start_node(make_gnss_auto_init_options(1.0));
  WorkerGate gate;
  node_->set_initial_pose_search_hook_for_test(gate.hook());
  ASSERT_TRUE(run_with_fixes_until([&gate]() { return gate.entered_count() >= 1; }, 10000ms, kStatusRtkFix,
                                   kOutsideMapOffsetM));
  const int status_count_while_held = status_count_;
  ASSERT_TRUE(run_with_fixes_until([this, status_count_while_held]() { return status_count_ >= status_count_while_held + 5; },
                                   3000ms, kStatusRtkFix, kOutsideMapOffsetM))
      << "the node stopped publishing its status while the worker was held";
  EXPECT_EQ(state_diagnostic("gnss_auto_init_state"), "searching");
  EXPECT_EQ(gate.entered_count(), 1) << "only one worker at a time";
  gate.release();
  ASSERT_TRUE(run_with_fixes_until([&gate]() { return gate.entered_count() >= 2; }, 10000ms, kStatusRtkFix,
                                   kOutsideMapOffsetM));
  EXPECT_TRUE(run_with_fixes_until([this]() { return state_diagnostic("gnss_auto_init_attempts") == "2"; }, 5000ms,
                                   kStatusRtkFix, kOutsideMapOffsetM))
      << "attempts: " << state_diagnostic("gnss_auto_init_attempts");
  EXPECT_EQ(odom_count_, 0);
}

// ビューアで置いた姿勢が先: GNSS の探索が走っている間に置くと、置いた姿勢で始まり、GNSS の答えは捨てられ、
// そのあとの RTK の fix も探索を始めない。
TEST_F(GnssAutoInitNodeTest, APoseFromTheViewerWinsOverTheGnssSearch) {
  start_node(make_gnss_auto_init_options());
  WorkerGate gate;
  node_->set_initial_pose_search_hook_for_test(gate.hook());
  ASSERT_TRUE(run_with_fixes_until([&gate]() { return gate.entered_count() >= 1; }, 10000ms, kStatusRtkFix, kNearbyOffsetM));

  auto request = std::make_shared<SetInitialPose::Request>();
  request->pose.header.frame_id = "map";
  request->pose.pose.pose.position.x = kTruthPosition.x();
  request->pose.pose.pose.position.y = kTruthPosition.y();
  request->pose.pose.pose.position.z = kTruthPosition.z();
  request->pose.pose.pose.orientation = quaternion_from_yaw(kTruthYaw);
  request->pose.pose.covariance[35] = 0.0;
  auto future = set_initial_pose_client_->async_send_request(request);
  ASSERT_TRUE(run_with_fixes_until([&future]() { return future.wait_for(0ms) == std::future_status::ready; }, 3000ms,
                                   kStatusRtkFix, kNearbyOffsetM))
      << "the service did not answer while the GNSS worker was held";
  ASSERT_TRUE(future.get()->accepted);
  ASSERT_TRUE(run_with_fixes_until([this]() { return last_status_.state == LocalizationStatus::TRACKING && odom_count_ > 0; },
                                   10000ms, kStatusRtkFix, kNearbyOffsetM))
      << "last_error: " << last_status_.last_error;
  expect_started_at_truth();

  gate.release();
  run_with_fixes(3000ms, 200ms, kStatusRtkFix, kNearbyOffsetM);
  EXPECT_EQ(gate.entered_count(), 1) << "an RTK fix started another search after the viewer placed a pose";
  EXPECT_EQ(state_diagnostic("initial_pose_source"), "service");
  EXPECT_NE(state_diagnostic("gnss_auto_init_state"), "decided");
  EXPECT_EQ(last_status_.last_error.find("GNSS auto initial pose: decided"), std::string::npos) << last_status_.last_error;
  expect_started_at_truth();
}

// 置いた姿勢があるあいだ（まだ始まっていなくても）、RTK の fix は探索を始めない。
TEST_F(GnssAutoInitNodeTest, AFixDoesNotStartASearchWhileAViewerPoseIsHeld) {
  rclcpp::NodeOptions options = make_gnss_auto_init_options();
  options.append_parameter_override("initial_pose_search_enabled", true);
  start_node(options);
  WorkerGate gate;
  node_->set_initial_pose_search_hook_for_test(gate.hook());
  auto request = std::make_shared<SetInitialPose::Request>();
  request->pose.header.frame_id = "map";
  request->pose.pose.pose.position.x = kTruthPosition.x();
  request->pose.pose.pose.position.y = kTruthPosition.y();
  request->pose.pose.pose.position.z = kTruthPosition.z();
  request->pose.pose.pose.orientation = quaternion_from_yaw(kTruthYaw);
  request->pose.pose.covariance[35] = 0.0;
  auto future = set_initial_pose_client_->async_send_request(request);
  ASSERT_TRUE(run_until([&gate]() { return gate.entered_count() >= 1; }, 5000ms, kInputWheel | kInputScans));
  ASSERT_TRUE(run_until([&future]() { return future.wait_for(0ms) == std::future_status::ready; }, 3000ms,
                        kInputWheel | kInputScans));
  run_with_fixes(2000ms, 200ms, kStatusRtkFix, kNearbyOffsetM);
  EXPECT_EQ(gate.entered_count(), 1) << "only the viewer's search; the fixes must not start another";
  EXPECT_EQ(state_diagnostic("gnss_auto_init_attempts"), "0");
}

// 決まらなかった理由ごとに、何も置かず（yaw 合わせへ落とさず）、次の RTK の fix を待つ。kNotReached: どの姿勢も基準に届かない。
TEST_F(GnssAutoInitNodeTest, ASearchThatReachesNoHitLeavesNothingPlacedAndWaitsToTryAgain) {
  rclcpp::NodeOptions options = make_gnss_auto_init_options(10.0);
  options.append_parameter_override("initial_pose_search_max_iterations", 1);  // GICP が 1 回では収束せず、どの姿勢も当たりにならない
  start_node(options);
  ASSERT_TRUE(run_with_fixes_until([this]() { return state_diagnostic("gnss_auto_init_state") == "retry_wait"; }, 15000ms,
                                   kStatusRtkFix, kRtkFixOffsetM))
      << "last_error: " << last_status_.last_error;
  EXPECT_EQ(state_diagnostic("initial_pose_search_result"), "not_reached");
  EXPECT_EQ(odom_count_, 0);
  EXPECT_EQ(last_status_.state, LocalizationStatus::INITIALIZING);
  EXPECT_EQ(state_diagnostic("initial_pose_source"), "");
  EXPECT_NE(last_status_.last_error.find("GNSS auto initial pose: not decided"), std::string::npos) << last_status_.last_error;
  EXPECT_NE(last_status_.last_error.find("no pose reached the inlier ratio"), std::string::npos) << last_status_.last_error;
  EXPECT_EQ(last_status_.last_error.find("initial yaw alignment"), std::string::npos) << last_status_.last_error;
  run_with_fixes(1500ms, 200ms, kStatusRtkFix, kRtkFixOffsetM);
  EXPECT_EQ(state_diagnostic("gnss_auto_init_attempts"), "1");  // 10 s の間は試し直さない
}

// kTimeLimit: ビューアで置いた姿勢では置いた位置のまま始めるが、GNSS には置いた姿勢が無い。決まらなかった扱いで、何も置かない。
TEST_F(GnssAutoInitNodeTest, ASearchThatHitsTheTimeLimitDecidesNothingAndStartsFromNothing) {
  rclcpp::NodeOptions options = make_gnss_auto_init_options(10.0);
  options.append_parameter_override("initial_pose_search_time_limit_s", 0.2);
  start_node(options);
  node_->set_initial_pose_search_hook_for_test([]() { std::this_thread::sleep_for(500ms); });
  ASSERT_TRUE(run_with_fixes_until([this]() { return state_diagnostic("gnss_auto_init_state") == "retry_wait"; }, 15000ms,
                                   kStatusRtkFix, kRtkFixOffsetM))
      << "last_error: " << last_status_.last_error;
  EXPECT_EQ(state_diagnostic("initial_pose_search_result"), "time_limit");
  EXPECT_EQ(odom_count_, 0) << "the localization started from the antenna position (the placed pose of a time limit)";
  EXPECT_EQ(last_status_.state, LocalizationStatus::INITIALIZING);
  EXPECT_EQ(state_diagnostic("initial_pose_source"), "");
  EXPECT_NE(last_status_.last_error.find("GNSS auto initial pose: not decided"), std::string::npos) << last_status_.last_error;
  EXPECT_NE(last_status_.last_error.find("time limit"), std::string::npos) << last_status_.last_error;
  EXPECT_EQ(last_status_.last_error.find("initial yaw alignment"), std::string::npos) << last_status_.last_error;
}

// 探索の途中で deactivate → activate しても、アンテナの位置（yaw 無し）が残らない。残ると yaw 合わせが勝手に走り、
// GNSS の試し直しも「初期位置がある」で止まる（PR #148 のレビュー L1）。
TEST_F(GnssAutoInitNodeTest, ADeactivateDuringTheSearchForgetsTheAntennaPositionAndTheNextFixTriesAgain) {
  start_node(make_gnss_auto_init_options());
  WorkerGate gate;
  node_->set_initial_pose_search_hook_for_test(gate.hook());
  ASSERT_TRUE(run_with_fixes_until([&gate]() { return gate.entered_count() >= 1; }, 10000ms, kStatusRtkFix, kRtkFixOffsetM));

  gate.release();  // deactivate は worker の終わりを待つ。答えはまだ取り込まれていない（executor を回していない）。
  ASSERT_EQ(node_->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(node_->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  ASSERT_TRUE(run_with_fixes_until([this]() { return state_diagnostic("gnss_auto_init_attempts") == "2"; }, 10000ms,
                                   kStatusRtkFix, kRtkFixOffsetM))
      << "the GNSS search was not tried again after the reactivation; state " << state_diagnostic("gnss_auto_init_state");
  EXPECT_EQ(last_status_.last_error.find("initial yaw alignment"), std::string::npos) << last_status_.last_error;
  EXPECT_NE(state_diagnostic("gnss_auto_init_state"), "not_needed");
}

TEST_F(GnssAutoInitNodeTest, ParametersHaveTheDecidedDefaultsAndRefuseTheSinglePointStatus) {
  create_node(make_options(map_file_.string(), map_yaml_.string()));
  EXPECT_TRUE(node_->get_parameter("gnss_auto_init_enabled").as_bool());
  EXPECT_EQ(node_->get_parameter("gnss_auto_init_min_status").as_int(), 1);  // Float 以上
  EXPECT_DOUBLE_EQ(node_->get_parameter("gnss_auto_init_retry_interval_s").as_double(), 10.0);
  EXPECT_DOUBLE_EQ(node_->get_parameter("gnss_auto_init_fix_anchor_margin_m").as_double(), 0.5);  // Fix: レバーアーム + 0.5 m
  EXPECT_DOUBLE_EQ(node_->get_parameter("gnss_auto_init_float_anchor_radius_m").as_double(), 2.0);
  close_node();

  for (const rclcpp::Parameter& parameter :
       {rclcpp::Parameter("gnss_auto_init_min_status", 0), rclcpp::Parameter("gnss_auto_init_min_status", 3),
        rclcpp::Parameter("gnss_auto_init_retry_interval_s", 0.0),
        rclcpp::Parameter("gnss_auto_init_retry_interval_s", -1.0),
        rclcpp::Parameter("gnss_auto_init_fix_anchor_margin_m", 0.0),
        rclcpp::Parameter("gnss_auto_init_fix_anchor_margin_m", -0.5),
        rclcpp::Parameter("gnss_auto_init_float_anchor_radius_m", 0.0),
        rclcpp::Parameter("gnss_auto_init_float_anchor_radius_m", std::nan(""))}) {
    rclcpp::NodeOptions options = make_options(map_file_.string(), map_yaml_.string());
    options.append_parameter_override(parameter.get_name(), parameter.get_parameter_value());
    create_node(options);
    EXPECT_EQ(node_->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED) << parameter.get_name();
    close_node();
  }
}
