#pragma once

// The node test fixture of test_localization_node.cpp, shared with test_localization_node_saved_maps.cpp (Issue #134:
// a second binary keeps test_localization_node below its ctest time limit).

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <thread>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <future>
#include <fstream>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/static_transform_broadcaster.h>

#include "lightnav_localization/localization_node.hpp"
#include "lightnav_localization/map_metadata.hpp"
#include "lightnav_localization/map_save.hpp"
#include "lightnav_localization/pcd_io.hpp"
#include "synthetic_world.hpp"

using namespace lightnav_localization;
using namespace lightnav_localization::testing;
using namespace std::chrono_literals;
using LocalizationStatus = lightnav_msgs::msg::LocalizationStatus;
using SetInitialPose = lightnav_msgs::srv::SetInitialPose;

namespace {

constexpr double kMetersPerDegreeLatitude = 111320.0;
const GpsOrigin kOrigin{36.0, 140.0, 0.0};
const Eigen::Vector3d kTruthPosition(5.0, 0.0, 1.0);
const Eigen::Vector3d kGpsLeverArm(-0.2, 0.0, 0.7);
constexpr double kTruthYaw = 0.7;
constexpr int kInputWheel = 1;
constexpr int kInputScans = 2;
constexpr int kInputGps = 4;

inline geometry_msgs::msg::Quaternion quaternion_from_yaw(double yaw) {
  geometry_msgs::msg::Quaternion quaternion;
  quaternion.z = std::sin(0.5 * yaw);
  quaternion.w = std::cos(0.5 * yaw);
  return quaternion;
}

inline double yaw_from_quaternion(const geometry_msgs::msg::Quaternion& quaternion) {
  return std::atan2(2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
                    1.0 - 2.0 * (quaternion.y * quaternion.y +
                                 quaternion.z * quaternion.z));
}

struct TrajectoryRow {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double yaw = 0.0;
};

// Rows of trajectory.csv (stamp_sec,x,y,z,roll,pitch,yaw,position_std_m) without the header.
inline std::vector<TrajectoryRow> read_trajectory_rows(const std::filesystem::path& file_path) {
  std::ifstream stream(file_path);
  std::string line;
  std::getline(stream, line);  // header
  std::vector<TrajectoryRow> rows;
  while (std::getline(stream, line)) {
    if (line.empty()) continue;
    std::istringstream fields(line);
    std::vector<double> values;
    std::string field;
    while (std::getline(fields, field, ',')) values.push_back(std::stod(field));
    constexpr std::size_t kYawColumn = 6;
    if (values.size() <= kYawColumn) continue;
    rows.push_back({values[1], values[2], values[3], values[kYawColumn]});
  }
  return rows;
}

}  // namespace

class LocalizationNodeTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override {
    const auto unique = std::to_string(
        std::chrono::steady_clock::now().time_since_epoch().count());
    temp_directory_ =
        std::filesystem::temp_directory_path() / ("lightnav_localization_test_" + unique);
    std::filesystem::create_directories(temp_directory_);
    map_file_ = temp_directory_ / "map.pcd";
    map_yaml_ = temp_directory_ / "map.yaml";
    no_origin_yaml_ = temp_directory_ / "map_no_origin.yaml";

    world_ = std::make_unique<SyntheticWorld>(
        std::vector<Eigen::Vector2d>{Eigen::Vector2d(0.0, 0.0),
                                     Eigen::Vector2d(30.0, 0.0)},
        true);
    const PointList map_points = world_->sample_map(0.2);
    write_pcd(map_file_.string(), map_points, PcdEncoding::kBinary);
    MapMetadata metadata;
    metadata.has_gps_origin = true;
    metadata.origin_latitude_deg = kOrigin.latitude_deg;
    metadata.origin_longitude_deg = kOrigin.longitude_deg;
    metadata.origin_altitude_m = kOrigin.altitude_m;
    metadata.batch_optimized = true;  // a preliminary map adds a note to last_error (tested separately)
    write_map_metadata(map_yaml_.string(), metadata);
    MapMetadata no_origin_metadata;
    no_origin_metadata.has_gps_origin = false;
    no_origin_metadata.batch_optimized = true;
    write_map_metadata(no_origin_yaml_.string(), no_origin_metadata);
  }

  void TearDown() override {
    close_node();
    std::error_code error;
    std::filesystem::remove_all(temp_directory_, error);
  }

  rclcpp::NodeOptions make_options(const std::string& map_file,
                                   const std::string& map_yaml,
                                   const std::string& mode = "localization") const {
    rclcpp::NodeOptions options;
    options.parameter_overrides(
        {rclcpp::Parameter("map_file", map_file),
         rclcpp::Parameter("map_yaml", map_yaml),
         rclcpp::Parameter("mode", mode),
         rclcpp::Parameter("status_rate_hz", 10.0),
         // Issue #141: the search holds the initial pose for a while, and the node tests that place a pose expect it to
         // start at once. test_localization_node_initial_pose_search.cpp turns it on.
         rclcpp::Parameter("initial_pose_search_enabled", false)});
    return options;
  }

  void create_node(const rclcpp::NodeOptions& options) {
    node_ = std::make_shared<LocalizationNode>(options);
    helper_ = std::make_shared<rclcpp::Node>("localization_node_test_helper");
    wheel_publisher_ = helper_->create_publisher<nav_msgs::msg::Odometry>(
        "/wheel/odom", rclcpp::QoS(50).reliable());
    points_publisher_ = helper_->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/velodyne_points", rclcpp::QoS(5).reliable());
    gps_publisher_ = helper_->create_publisher<sensor_msgs::msg::NavSatFix>(
        "/gps/fix", rclcpp::QoS(10).reliable());
    odom_subscription_ = helper_->create_subscription<nav_msgs::msg::Odometry>(
        "/lightnav/localization/odom", rclcpp::QoS(10).reliable(),
        [this](nav_msgs::msg::Odometry::SharedPtr message) {
          const int64_t stamp_nanoseconds =
              rclcpp::Time(message->header.stamp).nanoseconds();
          if (published_wheel_stamps_.find(stamp_nanoseconds) ==
              published_wheel_stamps_.end()) {
            all_odom_stamps_matched_ = false;
          }
          last_odom_ = *message;
          ++odom_count_;
        });
    status_subscription_ = helper_->create_subscription<LocalizationStatus>(
        "/lightnav/localization/status",
        rclcpp::QoS(1).reliable().transient_local(),
        [this](LocalizationStatus::SharedPtr message) {
          last_status_ = *message;
          observed_states_.insert(message->state);
          ++status_count_;
        });
    diagnostics_subscription_ = helper_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
        "/diagnostics", rclcpp::QoS(10).reliable(),
        [this](diagnostic_msgs::msg::DiagnosticArray::SharedPtr message) {
          std::set<std::string> names;
          for (const auto& status : message->status) {
            names.insert(status.name);
            diagnostics_levels_[status.name] = status.level;
            diagnostics_messages_[status.name] = status.message;
            if (status.name == "localization_node: performance") {
              std::map<std::string, std::string> sample;
              for (const auto& entry : status.values) sample[entry.key] = entry.value;
              if (sample.count("scans_processed") && std::stoi(sample.at("scans_processed")) > 0) {
                saw_scan_timing_ = std::stod(sample.at("scan_time_mean_ms")) > 0.0 &&
                    std::stod(sample.at("scan_time_max_ms")) >= std::stod(sample.at("scan_time_mean_ms"));
              }
            }
            for (const auto& entry : status.values) diagnostics_values_[status.name][entry.key] = entry.value;
            if (status.name != "localization_node: GNSS") continue;
            last_gnss_diagnostics_level_ = status.level;
            for (const auto& entry : status.values) last_gnss_diagnostics_[entry.key] = entry.value;
          }
          if (names.count("localization_node: GNSS") && names.count("localization_node: state") &&
              names.count("localization_node: map match") && names.count("localization_node: errors") &&
              names.count("localization_node: performance")) ++complete_diagnostics_count_;
        });
    set_initial_pose_client_ =
        helper_->create_client<SetInitialPose>("/localization_node/set_initial_pose");
    save_map_client_ =
        helper_->create_client<std_srvs::srv::Trigger>("/localization_node/save_map");
    static_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(helper_);
    executor_.add_node(node_->get_node_base_interface());
    executor_.add_node(helper_);
  }

  void close_node() {
    if (node_) {
      executor_.remove_node(node_->get_node_base_interface());
    }
    if (helper_) {
      executor_.remove_node(helper_);
    }
    executor_.cancel();
    static_broadcaster_.reset();
    set_initial_pose_client_.reset();
    save_map_client_.reset();
    status_subscription_.reset();
    map_cloud_subscription_.reset();
    path_subscription_.reset();
    last_map_cloud_.reset();
    last_path_.reset();
    diagnostics_subscription_.reset();
    odom_subscription_.reset();
    gps_publisher_.reset();
    points_publisher_.reset();
    wheel_publisher_.reset();
    helper_.reset();
    node_.reset();
    odom_count_ = 0;
    status_count_ = 0;
  }

  void send_static_transform(const std::string& parent_frame,
                             const std::string& child_frame,
                             const Eigen::Vector3d& translation = Eigen::Vector3d::Zero()) {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = helper_->now();
    transform.header.frame_id = parent_frame;
    transform.child_frame_id = child_frame;
    transform.transform.translation.x = translation.x();
    transform.transform.translation.y = translation.y();
    transform.transform.translation.z = translation.z();
    transform.transform.rotation.w = 1.0;
    static_broadcaster_->sendTransform(transform);
  }

  void bring_up(bool with_gps_lever_arm = true) {
    ASSERT_EQ(node_->configure().id(),
              lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    send_static_transform("base_footprint", "velodyne");
    send_static_transform("base_footprint", "gnss",
                          with_gps_lever_arm ? kGpsLeverArm
                                             : Eigen::Vector3d::Zero());
    ASSERT_EQ(node_->activate().id(),
              lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    spin_for(200ms);
  }

  void spin_for(std::chrono::milliseconds duration) {
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end) {
      executor_.spin_some(5ms);
    }
  }

  void publish_wheel(const rclcpp::Time& stamp) {
    nav_msgs::msg::Odometry message;
    message.header.stamp = stamp;
    message.header.frame_id = "odom";
    message.child_frame_id = "base_footprint";
    message.pose.pose.position.x = kTruthPosition.x();
    message.pose.pose.position.y = kTruthPosition.y();
    message.pose.pose.position.z = kTruthPosition.z();
    message.pose.pose.orientation = quaternion_from_yaw(kTruthYaw);
    message.pose.covariance[0] = 1e-4;
    message.pose.covariance[7] = 1e-4;
    message.pose.covariance[35] = 1e-4;
    published_wheel_stamps_.insert(rclcpp::Time(stamp).nanoseconds());
    wheel_publisher_->publish(message);
  }

  void publish_scan(const rclcpp::Time& stamp) {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() = kTruthPosition;
    pose.linear() =
        Eigen::AngleAxisd(kTruthYaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const std::vector<TimedPoint> points = world_->synthesize_scan(
        [&pose](double /*time_sec*/) { return pose; }, stamp.seconds() - 0.1, 0.1, true,
        360, 8);
    constexpr std::uint32_t kWidth = 32;
    const std::size_t height = std::max<std::size_t>(1, points.size() / kWidth);
    constexpr std::uint32_t kPointStep = 16;
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = stamp;
    cloud.header.frame_id = "velodyne";
    cloud.height = static_cast<std::uint32_t>(height);
    cloud.width = kWidth;
    cloud.is_dense = false;
    cloud.is_bigendian = false;
    cloud.point_step = kPointStep;
    cloud.row_step = kPointStep * cloud.width;
    for (const char* name : {"x", "y", "z", "time"}) {
      sensor_msgs::msg::PointField field;
      field.name = name;
      field.offset = static_cast<std::uint32_t>(cloud.fields.size()) * 4U;
      field.datatype = sensor_msgs::msg::PointField::FLOAT32;
      field.count = 1;
      cloud.fields.push_back(field);
    }
    cloud.data.assign(static_cast<std::size_t>(cloud.row_step) * cloud.height, 0);
    float* data = reinterpret_cast<float*>(cloud.data.data());
    std::size_t point_index = 0;
    for (std::size_t row = 0; row < height; ++row) {
      for (std::uint32_t column = 0; column < kWidth; ++column, ++point_index) {
        float* point = data + (row * kWidth + column) * 4;
        if (point_index >= points.size()) continue;
        point[0] = points[point_index].position.x();
        point[1] = points[point_index].position.y();
        point[2] = points[point_index].position.z();
        point[3] = points[point_index].time_offset_sec;
        // Organized clouds contain NaN for missing returns.
        if (point_index % 97 == 0) {
          point[0] = std::numeric_limits<float>::quiet_NaN();
          point[1] = std::numeric_limits<float>::quiet_NaN();
          point[2] = std::numeric_limits<float>::quiet_NaN();
        }
      }
    }
    points_publisher_->publish(cloud);
  }

  void publish_gps(const rclcpp::Time& stamp) {
    Eigen::Isometry3d base_pose = Eigen::Isometry3d::Identity();
    base_pose.translation() = kTruthPosition;
    base_pose.linear() =
        Eigen::AngleAxisd(kTruthYaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Vector3d antenna_position = base_pose * kGpsLeverArm;
    double noise_east = gps_normal_(gps_random_);
    double noise_north = gps_normal_(gps_random_);
    double noise_up = gps_normal_(gps_random_);
    if (gps_fix_count_ == 0) {
      // The first fix is a 1-2 m error sample; the initial alignment must still recover.
      noise_east += 1.2;
      noise_north -= 0.6;
      noise_up += 0.5;
    }
    ++gps_fix_count_;
    const double east = antenna_position.x() + noise_east;
    const double north = antenna_position.y() + noise_north;

    sensor_msgs::msg::NavSatFix message;
    message.header.stamp = stamp;
    message.header.frame_id = "gnss";
    // Issue #141: 初期位置を GNSS が決めるのは RTK の Fix・Float だけ（単独測位では決めない）。
    message.status.status = sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX;
    message.latitude =
        kOrigin.latitude_deg + north / kMetersPerDegreeLatitude;
    message.longitude = kOrigin.longitude_deg +
                        east / (kMetersPerDegreeLatitude *
                                std::cos(kOrigin.latitude_deg * M_PI / 180.0));
    message.altitude = kOrigin.altitude_m + antenna_position.z() + noise_up;
    message.position_covariance_type =
        sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_KNOWN;
    message.position_covariance[0] = 1.0;
    message.position_covariance[4] = 1.0;
    message.position_covariance[8] = 1.0;
    gps_publisher_->publish(message);
  }

  void publish_wheel_at(const rclcpp::Time& stamp, const Eigen::Isometry3d& pose) {
    nav_msgs::msg::Odometry message;
    message.header.stamp = stamp;
    message.header.frame_id = "odom";
    message.child_frame_id = "base_footprint";
    message.pose.pose.position.x = pose.translation().x();
    message.pose.pose.position.y = pose.translation().y();
    message.pose.pose.position.z = pose.translation().z();
    const Eigen::Quaterniond orientation(pose.rotation());
    message.pose.pose.orientation.x = orientation.x();
    message.pose.pose.orientation.y = orientation.y();
    message.pose.pose.orientation.z = orientation.z();
    message.pose.pose.orientation.w = orientation.w();
    message.pose.covariance[0] = 1e-4;
    message.pose.covariance[7] = 1e-4;
    message.pose.covariance[35] = 1e-4;
    published_wheel_stamps_.insert(rclcpp::Time(stamp).nanoseconds());
    wheel_publisher_->publish(message);
  }

  void publish_scan_at(const rclcpp::Time& stamp, const Eigen::Isometry3d& pose) {
    const std::vector<TimedPoint> points = world_->synthesize_scan(
        [&pose](double /*time_sec*/) { return pose; }, stamp.seconds() - 0.1, 0.1, true,
        360, 8);
    constexpr std::uint32_t kWidth = 32;
    const std::size_t height = std::max<std::size_t>(1, points.size() / kWidth);
    constexpr std::uint32_t kPointStep = 16;
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = stamp;
    cloud.header.frame_id = "velodyne";
    cloud.height = static_cast<std::uint32_t>(height);
    cloud.width = kWidth;
    cloud.is_dense = false;
    cloud.is_bigendian = false;
    cloud.point_step = kPointStep;
    cloud.row_step = kPointStep * cloud.width;
    for (const char* name : {"x", "y", "z", "time"}) {
      sensor_msgs::msg::PointField field;
      field.name = name;
      field.offset = static_cast<std::uint32_t>(cloud.fields.size()) * 4U;
      field.datatype = sensor_msgs::msg::PointField::FLOAT32;
      field.count = 1;
      cloud.fields.push_back(field);
    }
    cloud.data.assign(static_cast<std::size_t>(cloud.row_step) * cloud.height, 0);
    float* data = reinterpret_cast<float*>(cloud.data.data());
    std::size_t point_index = 0;
    for (std::size_t row = 0; row < height; ++row) {
      for (std::uint32_t column = 0; column < kWidth; ++column, ++point_index) {
        float* point = data + (row * kWidth + column) * 4;
        if (point_index >= points.size()) continue;
        point[0] = points[point_index].position.x();
        point[1] = points[point_index].position.y();
        point[2] = points[point_index].position.z();
        point[3] = points[point_index].time_offset_sec;
      }
    }
    points_publisher_->publish(cloud);
  }

  void publish_gps_at(const rclcpp::Time& stamp, const Eigen::Isometry3d& pose) {
    const Eigen::Vector3d antenna_position = pose * kGpsLeverArm;
    const double east = antenna_position.x() + 0.3 * gps_normal_(gps_random_);
    const double north = antenna_position.y() + 0.3 * gps_normal_(gps_random_);
    sensor_msgs::msg::NavSatFix message;
    message.header.stamp = stamp;
    message.header.frame_id = "gnss";
    message.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
    message.latitude = kOrigin.latitude_deg + north / kMetersPerDegreeLatitude;
    message.longitude = kOrigin.longitude_deg +
                        east / (kMetersPerDegreeLatitude *
                                std::cos(kOrigin.latitude_deg * M_PI / 180.0));
    message.altitude = kOrigin.altitude_m + antenna_position.z();
    message.position_covariance_type =
        sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_KNOWN;
    message.position_covariance[0] = gps_variance_m2_;
    message.position_covariance[4] = gps_variance_m2_;
    message.position_covariance[8] = gps_variance_m2_;
    gps_publisher_->publish(message);
  }

  Eigen::Isometry3d drive_mapping(
      const std::function<Eigen::Isometry3d(double)>& pose_at,
      std::chrono::milliseconds duration) {
    const auto start = std::chrono::steady_clock::now();
    auto next_wheel = start;
    auto next_scan = start;
    auto next_gps = start;
    Eigen::Isometry3d last_pose = Eigen::Isometry3d::Identity();
    while (std::chrono::steady_clock::now() - start < duration) {
      const auto now = std::chrono::steady_clock::now();
      const double elapsed = std::chrono::duration<double>(now - start).count();
      last_pose = pose_at(elapsed);
      const rclcpp::Time stamp = node_->get_clock()->now();
      if (now >= next_wheel) {
        publish_wheel_at(stamp, last_pose);
        while (next_wheel <= now) next_wheel += 20ms;
      }
      if (now >= next_scan) {
        publish_scan_at(stamp, last_pose);
        while (next_scan <= now) next_scan += 100ms;
      }
      if (now >= next_gps) {
        publish_gps_at(stamp, last_pose);
        while (next_gps <= now) next_gps += 200ms;
      }
      executor_.spin_some(5ms);
    }
    return last_pose;
  }

  void run_for(std::chrono::milliseconds duration, int inputs) {
    const auto end = std::chrono::steady_clock::now() + duration;
    auto next_wheel = std::chrono::steady_clock::now();
    auto next_scan = std::chrono::steady_clock::now();
    auto next_gps = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() < end) {
      const auto now = std::chrono::steady_clock::now();
      const rclcpp::Time stamp = node_->get_clock()->now();
      if ((inputs & kInputWheel) != 0 && now >= next_wheel) {
        publish_wheel(stamp);
        while (next_wheel <= now) next_wheel += 20ms;
      }
      if ((inputs & kInputScans) != 0 && now >= next_scan) {
        publish_scan(stamp);
        while (next_scan <= now) next_scan += 100ms;
      }
      if ((inputs & kInputGps) != 0 && now >= next_gps) {
        publish_gps(stamp);
        while (next_gps <= now) next_gps += 1000ms;
      }
      executor_.spin_some(5ms);
    }
  }

  bool run_until(const std::function<bool()>& condition, std::chrono::milliseconds timeout,
                 int inputs) {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < end) {
      if (condition()) return true;
      run_for(50ms, inputs);
    }
    return condition();
  }

  rclcpp::NodeOptions make_gnss_options(int min_status, double min_interval_s) const {
    rclcpp::NodeOptions options = make_options(map_file_.string(), map_yaml_.string());
    options.append_parameter_override("gps_min_status", min_status);
    options.append_parameter_override("gps_min_interval_s", min_interval_s);
    return options;
  }

  // A fix at the truth antenna position moved by the offset, as the RTK receiver publishes it:
  // DIAGONAL_KNOWN, which the node ignores in favour of the status table (decision D2).
  sensor_msgs::msg::NavSatFix make_gnss_fix(const rclcpp::Time& stamp, int8_t status,
                                            double east_offset_m) const {
    Eigen::Isometry3d base_pose = Eigen::Isometry3d::Identity();
    base_pose.translation() = kTruthPosition;
    base_pose.linear() =
        Eigen::AngleAxisd(kTruthYaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Vector3d antenna_position = base_pose * kGpsLeverArm;
    const double east = antenna_position.x() + east_offset_m;
    sensor_msgs::msg::NavSatFix message;
    message.header.stamp = stamp;
    message.header.frame_id = "gnss";
    message.status.status = status;
    message.latitude = kOrigin.latitude_deg + antenna_position.y() / kMetersPerDegreeLatitude;
    message.longitude = kOrigin.longitude_deg +
                        east / (kMetersPerDegreeLatitude *
                                std::cos(kOrigin.latitude_deg * M_PI / 180.0));
    message.altitude = kOrigin.altitude_m + antenna_position.z();
    message.position_covariance_type =
        sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
    message.position_covariance[0] = 0.0004;
    message.position_covariance[4] = 0.0004;
    message.position_covariance[8] = 0.0016;
    return message;
  }

  // Wheel and scans at the truth pose for `duration`, plus one fix every `fix_period`.
  void run_with_fixes(std::chrono::milliseconds duration, std::chrono::milliseconds fix_period,
                      int8_t status, double east_offset_m) {
    const auto end = std::chrono::steady_clock::now() + duration;
    auto next_wheel = std::chrono::steady_clock::now();
    auto next_scan = next_wheel;
    auto next_fix = next_wheel;
    while (std::chrono::steady_clock::now() < end) {
      const auto now = std::chrono::steady_clock::now();
      const rclcpp::Time stamp = node_->get_clock()->now();
      if (now >= next_wheel) {
        publish_wheel(stamp);
        while (next_wheel <= now) next_wheel += 20ms;
      }
      if (now >= next_scan) {
        publish_scan(stamp);
        while (next_scan <= now) next_scan += 100ms;
      }
      if (now >= next_fix) {
        gps_publisher_->publish(make_gnss_fix(stamp, status, east_offset_m));
        ++published_fix_count_;
        while (next_fix <= now) next_fix += fix_period;
      }
      executor_.spin_some(5ms);
    }
  }

  // set_initial_pose at the truth, then TRACKING with odom flowing.
  void start_tracking_at_truth() {
    run_for(600ms, kInputWheel | kInputScans);
    auto request = std::make_shared<SetInitialPose::Request>();
    request->pose.header.frame_id = "map";
    request->pose.pose.pose.position.x = kTruthPosition.x();
    request->pose.pose.pose.position.y = kTruthPosition.y();
    request->pose.pose.pose.position.z = kTruthPosition.z();
    request->pose.pose.pose.orientation = quaternion_from_yaw(kTruthYaw);
    request->pose.pose.covariance[35] = 0.0;  // yaw is specified
    auto future = set_initial_pose_client_->async_send_request(request);
    ASSERT_TRUE(run_until(
        [&future]() { return future.wait_for(0ms) == std::future_status::ready; }, 3000ms,
        kInputWheel | kInputScans));
    ASSERT_TRUE(future.get()->accepted);
    ASSERT_TRUE(run_until(
        [this]() { return last_status_.state == LocalizationStatus::TRACKING && odom_count_ > 0; },
        10000ms, kInputWheel | kInputScans));
  }

  // The value of a key of the latest GNSS /diagnostics (published at 1 Hz); -1 while absent.
  int gnss_diagnostics_value(const std::string& key) const {
    const auto found = last_gnss_diagnostics_.find(key);
    return found == last_gnss_diagnostics_.end() ? -1 : std::stoi(found->second);
  }

  bool wait_for_gnss_diagnostics(const std::function<bool()>& condition,
                                 std::chrono::milliseconds timeout = 3000ms) {
    return run_until(condition, timeout, kInputWheel | kInputScans);
  }

  std::shared_ptr<std_srvs::srv::Trigger::Response> call_save_map() {
    auto future =
        save_map_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    const auto end = std::chrono::steady_clock::now() + 5000ms;
    while (future.wait_for(0ms) != std::future_status::ready &&
           std::chrono::steady_clock::now() < end) {
      executor_.spin_some(10ms);
    }
    if (future.wait_for(0ms) != std::future_status::ready) return nullptr;
    return future.get();
  }

  rclcpp::NodeOptions make_mapping_options(const std::filesystem::path& output_directory) const {
    rclcpp::NodeOptions options;
    options.parameter_overrides(
        {rclcpp::Parameter("mode", "mapping"),
         rclcpp::Parameter("map_output_dir", output_directory.string()),
         rclcpp::Parameter("init_travel_m", 0.5),
         rclcpp::Parameter("keyframe_time_s", 0.5),
         rclcpp::Parameter("keyframe_distance_m", 0.5),
         rclcpp::Parameter("status_rate_hz", 10.0)});
    return options;
  }

  // Latched subscriptions to the live preview topics (the same QoS Foxglove uses).
  void subscribe_visualization() {
    const rclcpp::QoS latched_qos = rclcpp::QoS(1).reliable().transient_local();
    map_cloud_subscription_ = helper_->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/lightnav/localization/map_cloud", latched_qos,
        [this](sensor_msgs::msg::PointCloud2::SharedPtr message) { last_map_cloud_ = *message; });
    path_subscription_ = helper_->create_subscription<nav_msgs::msg::Path>(
        "/lightnav/localization/path", latched_qos,
        [this](nav_msgs::msg::Path::SharedPtr message) { last_path_ = *message; });
  }

  // Mapping without GPS: stand still until INITIALIZING ends, then drive 1.6 m straight along +x.
  void drive_mapping_without_gps_along_x() {
    Eigen::Isometry3d start_pose = Eigen::Isometry3d::Identity();
    start_pose.translation() = Eigen::Vector3d(5.0, 3.0, kSensorHeightM);
    const auto pose_after = [&start_pose](double distance_m) {
      Eigen::Isometry3d pose = start_pose;
      pose.translation().x() += distance_m;
      return pose;
    };
    drive_mapping([&start_pose](double /*elapsed*/) { return start_pose; }, 1500ms);
    drive_mapping([&pose_after](double elapsed) { return pose_after(0.8 * elapsed); }, 2000ms);
  }

  rclcpp::NodeOptions make_indoor_mapping_options(const std::filesystem::path& output_directory,
                                                  bool is_visualization_enabled) const {
    rclcpp::NodeOptions options = make_mapping_options(output_directory);
    std::vector<rclcpp::Parameter> overrides = options.parameter_overrides();
    overrides.emplace_back("gps_topic", "/lightnav/gnss_disabled");
    overrides.emplace_back("allow_mapping_without_gps", true);
    overrides.emplace_back("gps_timeout_s", 1.0);
    overrides.emplace_back("visualization_enabled", is_visualization_enabled);
    overrides.emplace_back("visualization_rate_hz", 5.0);
    options.parameter_overrides(overrides);
    return options;
  }

  // Mapping for 2 s, moving along +x. Returns the last pose sent.
  Eigen::Isometry3d drive_mapping_forward() {
    return drive_mapping(
        [](double elapsed) {
          Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
          pose.translation() = Eigen::Vector3d(2.0 + 2.0 * elapsed, 0.0, 1.0);
          return pose;
        },
        2000ms);
  }

  // Contents of map.pcd, trajectory.csv and map.yaml in this order, with their modification times.
  std::vector<std::pair<std::string, std::filesystem::file_time_type>> snapshot_map_files(
      const std::filesystem::path& directory) const {
    std::vector<std::pair<std::string, std::filesystem::file_time_type>> files;
    for (const char* name : {"map.pcd", "trajectory.csv", "map.yaml"}) {
      std::ifstream stream(directory / name, std::ios::binary);
      std::stringstream buffer;
      buffer << stream.rdbuf();
      files.emplace_back(buffer.str(), std::filesystem::last_write_time(directory / name));
    }
    return files;
  }

  // Issue #134: ~/save_map and the stop-time save write a new directory in "maps" next to map_output_dir (all the
  // mapping tests put map_output_dir in temp_directory_). The only one there, or an empty path (with a failure).
  std::filesystem::path only_saved_map_directory() const {
    std::vector<std::filesystem::path> directories;
    std::error_code error;
    for (const auto& entry : std::filesystem::directory_iterator(temp_directory_ / "maps", error)) {
      if (entry.is_directory()) directories.push_back(entry.path());
    }
    EXPECT_EQ(directories.size(), 1U) << "saved map directories in " << (temp_directory_ / "maps");
    return directories.size() == 1U ? directories.front() : std::filesystem::path();
  }

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr map_cloud_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_subscription_;
  std::optional<sensor_msgs::msg::PointCloud2> last_map_cloud_;
  std::optional<nav_msgs::msg::Path> last_path_;

  std::filesystem::path temp_directory_;
  std::filesystem::path map_file_;
  std::filesystem::path map_yaml_;
  std::filesystem::path no_origin_yaml_;
  std::unique_ptr<SyntheticWorld> world_;
  std::shared_ptr<LocalizationNode> node_;
  std::shared_ptr<rclcpp::Node> helper_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr wheel_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr gps_publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::Subscription<LocalizationStatus>::SharedPtr status_subscription_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_subscription_;
  rclcpp::Client<SetInitialPose>::SharedPtr set_initial_pose_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr save_map_client_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster_;
  nav_msgs::msg::Odometry last_odom_;
  LocalizationStatus last_status_;
  std::map<std::string, std::string> last_gnss_diagnostics_;
  uint8_t last_gnss_diagnostics_level_ = 255;
  int published_fix_count_ = 0;
  std::set<int64_t> published_wheel_stamps_;
  // Every state published on /lightnav/localization/status since the last clear().
  std::set<uint8_t> observed_states_;
  // Position variance of the fixes sent by publish_gps_at (sigma 0.6 m by default).
  double gps_variance_m2_ = 0.36;
  int odom_count_ = 0;
  int status_count_ = 0;
  int complete_diagnostics_count_ = 0;
  bool saw_scan_timing_ = false;
  std::map<std::string, std::map<std::string, std::string>> diagnostics_values_;
  std::map<std::string, uint8_t> diagnostics_levels_;
  std::map<std::string, std::string> diagnostics_messages_;
  bool all_odom_stamps_matched_ = true;
  std::mt19937 gps_random_{20261106};
  std::normal_distribution<double> gps_normal_{0.0, 1.0};
  int gps_fix_count_ = 0;
};
