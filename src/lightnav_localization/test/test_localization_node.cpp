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

geometry_msgs::msg::Quaternion quaternion_from_yaw(double yaw) {
  geometry_msgs::msg::Quaternion quaternion;
  quaternion.z = std::sin(0.5 * yaw);
  quaternion.w = std::cos(0.5 * yaw);
  return quaternion;
}

double yaw_from_quaternion(const geometry_msgs::msg::Quaternion& quaternion) {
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
std::vector<TrajectoryRow> read_trajectory_rows(const std::filesystem::path& file_path) {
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
         rclcpp::Parameter("status_rate_hz", 10.0)});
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
    message.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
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

TEST_F(LocalizationNodeTest, PublishesAllDiagnosticsTogether) {
  create_node(make_options(map_file_.string(), map_yaml_.string()));
  bring_up();
  start_tracking_at_truth();
  run_for(5000ms, kInputWheel | kInputScans);
  EXPECT_GE(complete_diagnostics_count_, 3);
  EXPECT_TRUE(saw_scan_timing_);
  EXPECT_EQ(last_gnss_diagnostics_level_, diagnostic_msgs::msg::DiagnosticStatus::OK);
  const auto& performance = diagnostics_values_.at("localization_node: performance");
  EXPECT_GE(std::stod(performance.at("cpu_percent")), 0.0);
#ifdef __linux__
  EXPECT_GT(std::stod(performance.at("memory_rss_mb")), 0.0);
#else
  EXPECT_EQ(performance.at("memory_rss_mb"), "unavailable");
#endif
}

TEST_F(LocalizationNodeTest, MapMatchDiagnosticsCountEachRejectionReason) {
  create_node(make_options(map_file_.string(), map_yaml_.string()));
  bring_up();
  start_tracking_at_truth();
  run_for(1200ms, kInputWheel | kInputScans);
  const auto initial_match = diagnostics_values_.at("localization_node: map match");
  int attempt = 0;
  node_->set_map_match_hook_for_test([&attempt](MatchResult& result) {
    ++attempt;
    if (attempt > 4) {
      result.converged = true;
      result.inlier_ratio = 1.0;
      result.target_to_source.translation() = kTruthPosition;
      result.target_to_source.linear() =
          Eigen::AngleAxisd(kTruthYaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      return;
    }
    if (attempt == 1) result.converged = false;
    if (attempt == 2) {
      result.converged = true;
      result.inlier_ratio = 0.0;
    }
    if (attempt == 3) {
      result.converged = true;
      result.inlier_ratio = 1.0;
      result.target_to_source.translation().x() += 100.0;
    }
    if (attempt == 4) {
      result.converged = true;
      result.inlier_ratio = 1.0;
      result.target_to_source.linear() =
          result.target_to_source.linear() *
          Eigen::AngleAxisd(1.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    }
  });
  run_for(5000ms, kInputWheel | kInputScans);
  ASSERT_GE(attempt, 4);
  const auto& match = diagnostics_values_.at("localization_node: map match");
  EXPECT_EQ(std::stoi(match.at("rejected_not_converged_total")) -
                std::stoi(initial_match.at("rejected_not_converged_total")),
            1);
  EXPECT_EQ(std::stoi(match.at("rejected_inlier_total")) -
                std::stoi(initial_match.at("rejected_inlier_total")),
            1);
  EXPECT_EQ(std::stoi(match.at("rejected_translation_gate_total")) -
                std::stoi(initial_match.at("rejected_translation_gate_total")),
            1);
  EXPECT_EQ(std::stoi(match.at("rejected_rotation_gate_total")) -
                std::stoi(initial_match.at("rejected_rotation_gate_total")),
            1);
}

TEST_F(LocalizationNodeTest, StateDiagnosticsWarnOnOdomOnlyAndErrorOnLost) {
  auto options = make_options(map_file_.string(), map_yaml_.string());
  options.append_parameter_override("tracking_window_s", 0.5);
  options.append_parameter_override("gps_timeout_s", 0.1);
  options.append_parameter_override("odom_only_max_s", 3.0);
  create_node(options);
  bring_up();
  start_tracking_at_truth();
  node_->set_map_match_hook_for_test([](MatchResult& result) { result.converged = false; });
  bool observed_odom_only = false;
  bool observed_lost = false;
  for (int index = 0; index < 35 && !observed_lost; ++index) {
    run_for(200ms, kInputWheel | kInputScans);
    const auto found = diagnostics_values_.find("localization_node: state");
    if (found == diagnostics_values_.end()) continue;
    if (found->second.at("state") == "ODOM_ONLY") {
      EXPECT_EQ(diagnostics_levels_.at("localization_node: state"),
                diagnostic_msgs::msg::DiagnosticStatus::WARN);
      observed_odom_only = true;
    }
    if (found->second.at("state") == "LOST") {
      EXPECT_EQ(diagnostics_levels_.at("localization_node: state"),
                diagnostic_msgs::msg::DiagnosticStatus::ERROR);
      observed_lost = true;
    }
  }
  EXPECT_TRUE(observed_odom_only);
  EXPECT_TRUE(observed_lost);
}

TEST_F(LocalizationNodeTest, MappingOdomOnlyStateIsOk) {
  rclcpp::NodeOptions options;
  options.parameter_overrides(
      {rclcpp::Parameter("mode", "mapping"),
       rclcpp::Parameter("map_output_dir", (temp_directory_ / "mapping_diagnostics").string()),
       rclcpp::Parameter("allow_mapping_without_gps", true),
       rclcpp::Parameter("gps_timeout_s", 0.5)});
  create_node(options);
  bring_up();
  run_for(4000ms, kInputWheel | kInputScans);
  ASSERT_EQ(diagnostics_values_.at("localization_node: state").at("state"), "ODOM_ONLY");
  EXPECT_EQ(diagnostics_levels_.at("localization_node: state"),
            diagnostic_msgs::msg::DiagnosticStatus::OK);
}

TEST_F(LocalizationNodeTest, OptimizationFailureExpiresFromErrorDiagnostics) {
  auto options = make_options(map_file_.string(), map_yaml_.string());
  options.append_parameter_override("last_error_hold_s", 2.0);
  create_node(options);
  bring_up();
  start_tracking_at_truth();
  node_->inject_optimization_failure_for_test();
  bool observed_warning = false;
  bool observed_clear = false;
  for (int index = 0; index < 50 && !observed_clear; ++index) {
    run_for(200ms, kInputWheel | kInputScans);
    const auto found = diagnostics_values_.find("localization_node: errors");
    if (found == diagnostics_values_.end() || found->second.at("error_events_total") != "1")
      continue;
    if (diagnostics_levels_.at("localization_node: errors") ==
        diagnostic_msgs::msg::DiagnosticStatus::WARN)
      observed_warning = true;
    if (observed_warning &&
        diagnostics_levels_.at("localization_node: errors") ==
            diagnostic_msgs::msg::DiagnosticStatus::OK &&
        found->second.at("last_error").empty())
      observed_clear = true;
  }
  EXPECT_TRUE(observed_warning);
  EXPECT_TRUE(observed_clear);
}

TEST_F(LocalizationNodeTest, ConfigureFailsWithoutMapFile) {
  create_node(make_options((temp_directory_ / "missing.pcd").string(),
                           map_yaml_.string()));
  EXPECT_EQ(node_->configure().id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(LocalizationNodeTest, MappingModeSavesMapOnTrigger) {
  const std::filesystem::path output_directory = temp_directory_ / "mapping_output";
  rclcpp::NodeOptions options;
  options.parameter_overrides(
      {rclcpp::Parameter("mode", "mapping"),
       rclcpp::Parameter("map_output_dir", output_directory.string()),
       rclcpp::Parameter("init_travel_m", 0.5),
       rclcpp::Parameter("keyframe_time_s", 0.5),
       rclcpp::Parameter("keyframe_distance_m", 0.5),
       rclcpp::Parameter("status_rate_hz", 10.0)});
  create_node(options);
  bring_up();

  const auto start = std::chrono::steady_clock::now();
  auto next_wheel = start;
  auto next_scan = start;
  auto next_gps = start;
  while (std::chrono::steady_clock::now() - start < std::chrono::milliseconds(3000)) {
    const auto now = std::chrono::steady_clock::now();
    const double elapsed =
        std::chrono::duration<double>(now - start).count();
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() = Eigen::Vector3d(2.0 + 2.0 * elapsed, 0.0, 1.0);
    const rclcpp::Time stamp = node_->get_clock()->now();
    if (now >= next_wheel) {
      publish_wheel_at(stamp, pose);
      while (next_wheel <= now) next_wheel += 20ms;
    }
    if (now >= next_scan) {
      publish_scan_at(stamp, pose);
      while (next_scan <= now) next_scan += 100ms;
    }
    if (now >= next_gps) {
      publish_gps_at(stamp, pose);
      while (next_gps <= now) next_gps += 200ms;
    }
    executor_.spin_some(5ms);
  }
  ASSERT_GT(status_count_, 0);
  EXPECT_EQ(last_status_.mode, LocalizationStatus::MODE_MAPPING);
  ASSERT_GT(odom_count_, 0) << "last_error: " << last_status_.last_error;

  auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
  auto future = save_map_client_->async_send_request(request);
  const auto end = std::chrono::steady_clock::now() + 5000ms;
  while (future.wait_for(0ms) != std::future_status::ready &&
         std::chrono::steady_clock::now() < end) {
    executor_.spin_some(10ms);
  }
  ASSERT_EQ(future.wait_for(0ms), std::future_status::ready);
  const std::shared_ptr<std_srvs::srv::Trigger::Response> response = future.get();
  ASSERT_TRUE(response->success) << response->message;

  ASSERT_TRUE(std::filesystem::exists(output_directory / "map.pcd"));
  ASSERT_TRUE(std::filesystem::exists(output_directory / "map.yaml"));
  ASSERT_TRUE(std::filesystem::exists(output_directory / "trajectory.csv"));
  const PointList map_points = read_pcd((output_directory / "map.pcd").string());
  const MapMetadata metadata =
      read_map_metadata((output_directory / "map.yaml").string());
  EXPECT_FALSE(map_points.empty());
  EXPECT_GT(metadata.keyframe_count, 0);
  EXPECT_TRUE(metadata.batch_optimized);
  EXPECT_NEAR(metadata.voxel_size_m, 0.2, 1e-9);
  std::ifstream csv((output_directory / "trajectory.csv").string());
  ASSERT_TRUE(csv);
  std::string line;
  ASSERT_TRUE(std::getline(csv, line));
  EXPECT_EQ(line, "stamp_sec,x,y,z,roll,pitch,yaw,position_std_m");
  int row_count = 0;
  while (std::getline(csv, line)) {
    if (!line.empty()) ++row_count;
  }
  EXPECT_EQ(row_count, metadata.keyframe_count);
  std::printf("[ K_NODE ] keyframes=%d map_points=%zu message=%s\n",
              metadata.keyframe_count, map_points.size(), response->message.c_str());
}

TEST_F(LocalizationNodeTest, MappingSavesMapOnShutdown) {
  const std::filesystem::path output_directory = temp_directory_ / "mapping_shutdown";
  rclcpp::NodeOptions options;
  options.parameter_overrides(
      {rclcpp::Parameter("mode", "mapping"),
       rclcpp::Parameter("map_output_dir", output_directory.string()),
       rclcpp::Parameter("init_travel_m", 0.5),
       rclcpp::Parameter("keyframe_time_s", 0.5),
       rclcpp::Parameter("keyframe_distance_m", 0.5),
       rclcpp::Parameter("status_rate_hz", 10.0)});
  create_node(options);
  bring_up();
  drive_mapping(
      [](double elapsed) {
        Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
        pose.translation() = Eigen::Vector3d(2.0 + 2.0 * elapsed, 0.0, 1.0);
        return pose;
      },
      2000ms);
  ASSERT_GT(odom_count_, 0) << last_status_.last_error;
  ASSERT_EQ(node_->shutdown().id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);
  ASSERT_TRUE(std::filesystem::exists(output_directory / "map.pcd"));
  ASSERT_TRUE(std::filesystem::exists(output_directory / "map.yaml"));
  ASSERT_TRUE(std::filesystem::exists(output_directory / "trajectory.csv"));
  const MapMetadata metadata =
      read_map_metadata((output_directory / "map.yaml").string());
  EXPECT_GT(metadata.keyframe_count, 0);
  EXPECT_TRUE(metadata.batch_optimized);
  std::printf("[ MAPPING_SHUTDOWN ] keyframes=%d saved=1\n", metadata.keyframe_count);
}

// Issue #43 D7 (2): after a successful save_map the recording stops, so the stop-time save is skipped
// even though stationary scans keep arriving (a keyframe is added every keyframe_time_s otherwise).
TEST_F(LocalizationNodeTest, MappingDoesNotSaveOnDeactivateAfterSaveMap) {
  const std::filesystem::path output_directory = temp_directory_ / "mapping_after_save_map";
  create_node(make_mapping_options(output_directory));
  bring_up();
  const Eigen::Isometry3d last_pose = drive_mapping_forward();
  ASSERT_GT(odom_count_, 0) << last_status_.last_error;

  const auto response = call_save_map();
  ASSERT_NE(response, nullptr);
  ASSERT_TRUE(response->success) << response->message;
  const auto saved = snapshot_map_files(output_directory);

  // Stationary scans for 3 s (six times keyframe_time_s).
  drive_mapping([&last_pose](double /*elapsed*/) { return last_pose; }, 3000ms);
  EXPECT_NE(last_status_.last_error.find("mapping recording stopped"), std::string::npos)
      << last_status_.last_error;
  ASSERT_EQ(node_->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  const auto after_deactivate = snapshot_map_files(output_directory);
  ASSERT_EQ(saved.size(), after_deactivate.size());
  for (std::size_t index = 0; index < saved.size(); ++index) {
    EXPECT_EQ(saved[index].first, after_deactivate[index].first) << "file " << index;
    EXPECT_EQ(saved[index].second, after_deactivate[index].second) << "file " << index;
  }
}

TEST_F(LocalizationNodeTest, MappingSavesOnceOnDeactivateWithoutSaveMap) {
  const std::filesystem::path output_directory = temp_directory_ / "mapping_deactivate";
  create_node(make_mapping_options(output_directory));
  bring_up();
  const Eigen::Isometry3d last_pose = drive_mapping_forward();
  ASSERT_GT(odom_count_, 0) << last_status_.last_error;
  drive_mapping([&last_pose](double /*elapsed*/) { return last_pose; }, 1000ms);
  ASSERT_FALSE(std::filesystem::exists(output_directory / "map.yaml"));

  ASSERT_EQ(node_->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  ASSERT_TRUE(std::filesystem::exists(output_directory / "map.pcd"));
  ASSERT_TRUE(std::filesystem::exists(output_directory / "trajectory.csv"));
  const MapMetadata metadata = read_map_metadata((output_directory / "map.yaml").string());
  EXPECT_GT(metadata.keyframe_count, 0);
  EXPECT_TRUE(metadata.batch_optimized);
}

TEST_F(LocalizationNodeTest, StaysInitializingWithoutGpsOrService) {
  create_node(make_options(map_file_.string(), map_yaml_.string()));
  bring_up();
  run_for(2000ms, kInputWheel | kInputScans);
  ASSERT_GT(status_count_, 0);
  EXPECT_EQ(last_status_.state, LocalizationStatus::INITIALIZING);
  EXPECT_EQ(odom_count_, 0);
}

TEST_F(LocalizationNodeTest, ReportsAMapWithoutGpsOriginInLastError) {
  create_node(make_options(map_file_.string(), no_origin_yaml_.string()));
  bring_up();
  ASSERT_TRUE(run_until([this]() { return status_count_ > 0; }, 2000ms, kInputWheel | kInputScans));
  EXPECT_EQ(last_status_.state, LocalizationStatus::INITIALIZING);
  EXPECT_EQ(odom_count_, 0);
  EXPECT_NE(last_status_.last_error.find("GPS origin"), std::string::npos)
      << last_status_.last_error;
  std::printf("[ NO_ORIGIN ] last_error=%s\n", last_status_.last_error.c_str());
}

TEST_F(LocalizationNodeTest, MissingGpsOriginNoteKeepsErrorsLevelOk) {
  create_node(make_options(map_file_.string(), no_origin_yaml_.string()));
  bring_up();
  ASSERT_TRUE(run_until(
      [this]() {
        return diagnostics_values_.count("localization_node: errors") > 0;
      },
      3000ms, kInputWheel | kInputScans));
  const auto &errors = diagnostics_values_.at("localization_node: errors");
  EXPECT_EQ(errors.at("last_error"), "map has no GPS origin: GPS disabled");
  EXPECT_EQ(errors.at("error_events_total"), "0");
  EXPECT_EQ(diagnostics_levels_.at("localization_node: errors"),
            diagnostic_msgs::msg::DiagnosticStatus::OK);
}

TEST_F(LocalizationNodeTest, GpsWithUnknownYawTracksAndWheelStopGoesStale) {
  create_node(make_options(map_file_.string(), map_yaml_.string()));
  bring_up();
  const auto test_start = std::chrono::steady_clock::now();
  const bool is_tracking = run_until(
      [this]() {
        if (last_status_.state != LocalizationStatus::TRACKING || odom_count_ == 0) {
          return false;
        }
        const Eigen::Vector2d error =
            Eigen::Vector2d(last_odom_.pose.pose.position.x,
                            last_odom_.pose.pose.position.y) -
            kTruthPosition.head<2>();
        return error.norm() < 0.1;
      },
      10000ms, kInputWheel | kInputScans | kInputGps);
  if (!is_tracking) {
    std::printf(
        "[ DIAG ] state=%u gps_status=%u inlier=%.3f lidar_inlier=%.3f "
        "seconds_since_match=%.3f std=(%.3f,%.3f,%.3f) odom_count=%d error=%s\n",
        static_cast<unsigned>(last_status_.state),
        static_cast<unsigned>(last_status_.gps_status), last_status_.last_inlier_ratio,
        last_status_.last_lidar_odom_inlier_ratio, last_status_.seconds_since_last_match,
        last_status_.position_std_m[0], last_status_.position_std_m[1],
        last_status_.position_std_m[2], odom_count_, last_status_.last_error.c_str());
  }
  ASSERT_TRUE(is_tracking) << "last_error: " << last_status_.last_error;
  ASSERT_GT(odom_count_, 0);
  ASSERT_GT(published_wheel_stamps_.size(), 0U);

  // N: frame ids, covariance and stamp contract.
  EXPECT_EQ(last_odom_.header.frame_id, "map");
  EXPECT_EQ(last_odom_.child_frame_id, "base_footprint");
  for (const std::size_t index : {0U, 7U, 14U, 21U, 28U, 35U}) {
    EXPECT_GT(last_odom_.pose.covariance[index], 0.0) << "covariance index " << index;
  }
  // lightnav_pose_adapter default max_position_variance_m2 = 4.0.
  EXPECT_LE(last_odom_.pose.covariance[0], 4.0);
  EXPECT_LE(last_odom_.pose.covariance[7], 4.0);
  EXPECT_NE(published_wheel_stamps_.find(rclcpp::Time(last_odom_.header.stamp).nanoseconds()),
            published_wheel_stamps_.end());
  EXPECT_TRUE(all_odom_stamps_matched_);

  const Eigen::Vector2d position_error =
      Eigen::Vector2d(last_odom_.pose.pose.position.x,
                      last_odom_.pose.pose.position.y) -
      kTruthPosition.head<2>();
  EXPECT_LT(position_error.norm(), 0.2);
  const double yaw_error =
      std::abs(yaw_from_quaternion(last_odom_.pose.pose.orientation) - kTruthYaw);
  EXPECT_LT(yaw_error, 0.1);
  EXPECT_TRUE(std::isfinite(last_status_.seconds_since_last_match));
  EXPECT_GE(last_status_.seconds_since_last_match, 0.0F);
  EXPECT_LT(last_status_.seconds_since_last_match, 2.0F);
  EXPECT_GT(last_status_.last_inlier_ratio, 0.5F);
  std::printf(
      "[ J ] time_to_tracking_with_error=%.3f s position_error=%.4f m yaw_error=%.4f rad "
      "inlier_ratio=%.3f seconds_since_last_match=%.3f\n",
      std::chrono::duration<double>(std::chrono::steady_clock::now() - test_start).count(),
      position_error.norm(), yaw_error, last_status_.last_inlier_ratio,
      last_status_.seconds_since_last_match);
  std::printf(
      "[ N ] frame_id=%s child_frame_id=%s covariance_diagonal=(%.4f,%.4f,%.4f) "
      "stamp_matched_input=1\n",
      last_odom_.header.frame_id.c_str(), last_odom_.child_frame_id.c_str(),
      last_odom_.pose.covariance[0], last_odom_.pose.covariance[7],
      last_odom_.pose.covariance[35]);

  // G: no wheel samples -> no odom, status INPUT_STALE within the timeout + 0.1 s.
  const auto wheel_stopped_at = std::chrono::steady_clock::now();
  const auto count_when_wheel_stopped = odom_count_;
  const bool is_stale = run_until(
      [this]() { return last_status_.state == LocalizationStatus::INPUT_STALE; },
      1000ms, kInputScans | kInputGps);
  const double stale_after_s =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - wheel_stopped_at)
          .count();
  EXPECT_TRUE(is_stale) << "last state: " << static_cast<int>(last_status_.state)
                        << " last_error: " << last_status_.last_error;
  EXPECT_LE(stale_after_s, 0.3);  // wheel_timeout_s (0.2) + 0.1 s
  const auto count_after_timeout = odom_count_;
  run_for(100ms, kInputScans | kInputGps);
  EXPECT_EQ(odom_count_, count_after_timeout);
  EXPECT_GE(count_after_timeout, count_when_wheel_stopped);
  std::printf("[ G ] stale_after_wheel_stop=%.3f s odom_stopped=1\n", stale_after_s);
}

TEST_F(LocalizationNodeTest, SetInitialPoseWithYawTracks) {
  create_node(make_options(map_file_.string(), map_yaml_.string()));
  bring_up();
  run_for(600ms, kInputWheel | kInputScans);
  const auto service_start = std::chrono::steady_clock::now();

  auto request = std::make_shared<SetInitialPose::Request>();
  request->pose.header.frame_id = "map";
  const Eigen::Vector3d requested_position =
      kTruthPosition + Eigen::Vector3d(0.3, 0.0, 0.0);
  const double requested_yaw = kTruthYaw + 0.05;
  request->pose.pose.pose.position.x = requested_position.x();
  request->pose.pose.pose.position.y = requested_position.y();
  request->pose.pose.pose.position.z = requested_position.z();
  request->pose.pose.pose.orientation = quaternion_from_yaw(requested_yaw);
  request->pose.pose.covariance[35] = 0.0;  // yaw is specified
  auto future = set_initial_pose_client_->async_send_request(request);
  ASSERT_TRUE(run_until(
      [&future]() { return future.wait_for(0ms) == std::future_status::ready; }, 3000ms,
      kInputWheel | kInputScans));
  const std::shared_ptr<SetInitialPose::Response> response = future.get();
  ASSERT_EQ(response->accepted, true) << response->message;

  const bool is_tracking = run_until(
      [this]() {
        if (last_status_.state != LocalizationStatus::TRACKING || odom_count_ == 0) {
          return false;
        }
        const Eigen::Vector2d error =
            Eigen::Vector2d(last_odom_.pose.pose.position.x,
                            last_odom_.pose.pose.position.y) -
            kTruthPosition.head<2>();
        return error.norm() < 0.1;
      },
      10000ms, kInputWheel | kInputScans);
  ASSERT_TRUE(is_tracking) << "last_error: " << last_status_.last_error;
  ASSERT_GT(odom_count_, 0);
  const Eigen::Vector2d position_error =
      Eigen::Vector2d(last_odom_.pose.pose.position.x,
                      last_odom_.pose.pose.position.y) -
      kTruthPosition.head<2>();
  EXPECT_LT(position_error.norm(), 0.2);
  std::printf("[ SET_INITIAL_POSE ] time_to_tracking=%.3f s position_error=%.4f m\n",
              std::chrono::duration<double>(std::chrono::steady_clock::now() - service_start)
                  .count(),
              position_error.norm());
}

TEST_F(LocalizationNodeTest, ConfigureFailsWithInvalidGnssInputParameters) {
  create_node(make_gnss_options(3, 0.0));
  EXPECT_EQ(node_->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  close_node();
  create_node(make_gnss_options(-1, -0.5));
  EXPECT_EQ(node_->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(LocalizationNodeTest, ConfigureRejectsInvalidMapMatcherParameters) {
  for (const auto& parameter : {rclcpp::Parameter("map_match_method", "invalid"),
                                rclcpp::Parameter("map_vgicp_voxel_m", 0.0),
                                rclcpp::Parameter("map_vgicp_coarse_voxel_m", -1.0),
                                rclcpp::Parameter("map_vgicp_coarse_correspondence_m", 0.0),
                                rclcpp::Parameter("map_max_correspondence_distance_m", 0.0)}) {
    auto options = make_gnss_options(-1, 0.0);
    options.append_parameter_override(parameter.get_name(), parameter.get_parameter_value());
    create_node(options);
    EXPECT_EQ(node_->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    close_node();
  }
}

TEST_F(LocalizationNodeTest, WheelSlipDeclaredDefaultsAreDisabled) {
  create_node(make_options(map_file_.string(), map_yaml_.string()));
  EXPECT_DOUBLE_EQ(node_->get_parameter("lidar_odom_slip_gate_yaw_rad").as_double(), 0.0);
  EXPECT_DOUBLE_EQ(node_->get_parameter("wheel_yaw_slip_threshold_rad").as_double(), 0.0);
}

TEST_F(LocalizationNodeTest, ConfigureFailsWithInvalidWheelSlipParameters) {
  const std::vector<rclcpp::Parameter> invalid_parameters = {
      rclcpp::Parameter("lidar_odom_slip_wheel_rate_window_s", 0.0),
      rclcpp::Parameter("lidar_odom_slip_wheel_rate_window_s", std::numeric_limits<double>::infinity()),
      rclcpp::Parameter("lidar_odom_slip_wheel_rate_window_s", std::numeric_limits<double>::quiet_NaN()),
      rclcpp::Parameter("wheel_yaw_slip_threshold_rad", -1.0),
      rclcpp::Parameter("wheel_yaw_slip_threshold_rad", std::numeric_limits<double>::infinity()),
      rclcpp::Parameter("wheel_yaw_slip_threshold_rad", std::numeric_limits<double>::quiet_NaN()),
      rclcpp::Parameter("wheel_robust_kernel", "unknown"),
      rclcpp::Parameter("wheel_robust_k", 0.0),
      rclcpp::Parameter("wheel_robust_k", -1.0),
      rclcpp::Parameter("wheel_robust_k", std::numeric_limits<double>::infinity()),
      rclcpp::Parameter("wheel_robust_k", std::numeric_limits<double>::quiet_NaN()),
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

TEST_F(LocalizationNodeTest, DiagnosticsCountAcceptedGateAndTimeGapFixes) {
  create_node(make_gnss_options(-1, 0.0));
  bring_up();
  start_tracking_at_truth();

  // The Localizer drops a fix older than its 3 s wheel buffer without counting it, so the fix must
  // lie inside the buffer and still be more than gps_keyframe_max_gap_s (1.2 s) before the first
  // keyframe, which was added when tracking started a moment ago.
  const rclcpp::Time stale = node_->get_clock()->now() - rclcpp::Duration::from_seconds(2.5);
  gps_publisher_->publish(make_gnss_fix(stale, 1, 0.0));
  ASSERT_TRUE(wait_for_gnss_diagnostics(
      [this]() { return gnss_diagnostics_value("time_gap_rejected_total") >= 1; }))
      << "time_gap_rejected_total=" << gnss_diagnostics_value("time_gap_rejected_total");
  EXPECT_EQ(gnss_diagnostics_value("accepted_total"), 0);
  EXPECT_EQ(gnss_diagnostics_value("gate_rejected_total"), 0);

  gps_publisher_->publish(make_gnss_fix(node_->get_clock()->now(), 2, 0.0));
  ASSERT_TRUE(wait_for_gnss_diagnostics([this]() { return gnss_diagnostics_value("accepted_total") >= 1; }))
      << "accepted_total=" << gnss_diagnostics_value("accepted_total");
  EXPECT_EQ(gnss_diagnostics_value("gate_rejected_total"), 0);
  EXPECT_EQ(gnss_diagnostics_value("gps_status"), 2);
  EXPECT_TRUE(wait_for_gnss_diagnostics([this]() { return last_status_.gps_status == 2; }));

  const int accepted_before = gnss_diagnostics_value("accepted_total");
  gps_publisher_->publish(make_gnss_fix(node_->get_clock()->now(), 1, 30.0));  // 30 m off: gate
  ASSERT_TRUE(wait_for_gnss_diagnostics(
      [this]() { return gnss_diagnostics_value("gate_rejected_total") >= 1; }))
      << "gate_rejected_total=" << gnss_diagnostics_value("gate_rejected_total");
  EXPECT_EQ(gnss_diagnostics_value("accepted_total"), accepted_before);
  EXPECT_GE(gnss_diagnostics_value("conflict_window_rejects"), 1);
  EXPECT_EQ(gnss_diagnostics_value("time_gap_rejected_total"), 1);
  EXPECT_EQ(gnss_diagnostics_value("gps_status"), 1);
  std::printf("[ GNSS_DIAG ] accepted=%d gate=%d time_gap=%d window=%d\n",
              gnss_diagnostics_value("accepted_total"), gnss_diagnostics_value("gate_rejected_total"),
              gnss_diagnostics_value("time_gap_rejected_total"),
              gnss_diagnostics_value("conflict_window_rejects"));
}

TEST_F(LocalizationNodeTest, GpsMinIntervalLimitsFixesReachingTheLocalizer) {
  create_node(make_gnss_options(-1, 1.0));
  bring_up();
  start_tracking_at_truth();
  ASSERT_TRUE(wait_for_gnss_diagnostics([this]() { return gnss_diagnostics_value("accepted_total") >= 0; }));

  // 5 Hz of fixes the gate rejects: the rejections still happen at most once per second.
  const int gate_before = gnss_diagnostics_value("gate_rejected_total");
  const int published_before = published_fix_count_;
  run_with_fixes(3000ms, 200ms, 1, 30.0);
  ASSERT_TRUE(wait_for_gnss_diagnostics([this, gate_before]() {
    return gnss_diagnostics_value("gate_rejected_total") > gate_before;
  }));
  run_for(1200ms, kInputWheel | kInputScans);  // let the last diagnostics through
  const int published_fixes = published_fix_count_ - published_before;
  const int rejected = gnss_diagnostics_value("gate_rejected_total") - gate_before;
  EXPECT_GE(published_fixes, 12);
  EXPECT_GE(rejected, 2);
  EXPECT_LE(rejected, 4) << "published " << published_fixes << " fixes in 3 s";

  // The same for accepted fixes: one factor per second, not five.
  const int accepted_before = gnss_diagnostics_value("accepted_total");
  run_with_fixes(3000ms, 200ms, 1, 0.0);
  run_for(1200ms, kInputWheel | kInputScans);
  const int accepted = gnss_diagnostics_value("accepted_total") - accepted_before;
  EXPECT_GE(accepted, 2);
  EXPECT_LE(accepted, 4);
  std::printf("[ GNSS_THIN ] gate_rejected=%d accepted=%d of %d fixes\n", rejected, accepted,
              published_fixes);
}

TEST_F(LocalizationNodeTest, GpsMinStatusKeepsSinglePointOutOfEverythingButTheStatus) {
  create_node(make_gnss_options(1, 0.0));
  bring_up();

  // Status 0 fixes (the single-point solution) must not initialise the pose, even with wheel and scans.
  run_with_fixes(2500ms, 200ms, 0, 0.0);
  EXPECT_EQ(last_status_.state, LocalizationStatus::INITIALIZING);
  EXPECT_EQ(odom_count_, 0);
  EXPECT_EQ(last_status_.gps_status, 0) << "the dropped fix is still reported";
  EXPECT_FLOAT_EQ(last_status_.gps_std_m, 2.0F);

  start_tracking_at_truth();
  run_with_fixes(1500ms, 200ms, 0, 30.0);  // far and single point: neither a factor nor a rejection
  ASSERT_TRUE(wait_for_gnss_diagnostics([this]() { return gnss_diagnostics_value("gps_status") == 0; }));
  EXPECT_EQ(gnss_diagnostics_value("accepted_total"), 0);
  EXPECT_EQ(gnss_diagnostics_value("gate_rejected_total"), 0);
  EXPECT_EQ(gnss_diagnostics_value("time_gap_rejected_total"), 0);
  EXPECT_EQ(gnss_diagnostics_value("conflict_window_rejects"), 0);

  // A Float fix goes through, so the zeros above are not a dead GNSS path.
  gps_publisher_->publish(make_gnss_fix(node_->get_clock()->now(), 1, 0.0));
  EXPECT_TRUE(wait_for_gnss_diagnostics(
      [this]() { return gnss_diagnostics_value("accepted_total") >= 1; }));
  EXPECT_EQ(gnss_diagnostics_value("gps_status"), 1);
}

// Issue #43 section 12 (indoors, no GNSS), acceptance (a). gps_topic points at a topic nobody publishes, as
// docker/config/localization_indoor.yaml does: a fix on /gps/fix (sigma 1.0 m passes init_gps_max_std_m) would
// otherwise become the map origin. The map origin and +x are the pose of the vehicle when mapping starts.
TEST_F(LocalizationNodeTest, MappingWithoutGpsStartsAtTheStartPoseAndDrivesAlongPlusX) {
  constexpr double kStartX = 5.0;
  constexpr double kStartY = 3.0;
  constexpr double kStartYaw = 0.7;
  constexpr double kForwardSpeedMps = 0.8;
  constexpr double kForwardSeconds = 2.0;
  constexpr double kForwardDistanceM = kForwardSpeedMps * kForwardSeconds;
  constexpr double kMaxStartPositionErrorM = 0.05;
  constexpr double kMaxStartYawErrorRad = 0.02;
  constexpr double kMaxLateralRatio = 0.1;
  constexpr double kMaxHeightM = 0.1;

  // The corridor around y = 3 holds the start pose (the fixture corridor is around y = 0).
  world_ = std::make_unique<SyntheticWorld>(
      std::vector<Eigen::Vector2d>{Eigen::Vector2d(0.0, kStartY), Eigen::Vector2d(30.0, kStartY)},
      true);
  const std::filesystem::path output_directory = temp_directory_ / "mapping_without_gps";
  rclcpp::NodeOptions options = make_mapping_options(output_directory);
  std::vector<rclcpp::Parameter> overrides = options.parameter_overrides();
  overrides.emplace_back("gps_topic", "/lightnav/gnss_disabled");
  overrides.emplace_back("allow_mapping_without_gps", true);
  overrides.emplace_back("gps_timeout_s", 1.0);
  options.parameter_overrides(overrides);
  create_node(options);
  gps_variance_m2_ = 1.0;
  bring_up();

  Eigen::Isometry3d start_pose = Eigen::Isometry3d::Identity();
  start_pose.translation() = Eigen::Vector3d(kStartX, kStartY, kSensorHeightM);
  start_pose.linear() =
      Eigen::AngleAxisd(kStartYaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Vector3d heading(std::cos(kStartYaw), std::sin(kStartYaw), 0.0);
  const auto pose_after = [&start_pose, &heading](double distance_m) {
    Eigen::Isometry3d pose = start_pose;
    pose.translation() += distance_m * heading;
    return pose;
  };

  // Stand still until the node leaves INITIALIZING (gps_timeout_s), drive straight ahead, stop.
  drive_mapping([&start_pose](double /*elapsed*/) { return start_pose; }, 1500ms);
  drive_mapping(
      [&pose_after](double elapsed) { return pose_after(kForwardSpeedMps * elapsed); },
      std::chrono::milliseconds(static_cast<int>(kForwardSeconds * 1000.0)));
  drive_mapping([&pose_after](double /*elapsed*/) { return pose_after(kForwardDistanceM); },
                1000ms);
  ASSERT_GT(odom_count_, 0) << "last_error: " << last_status_.last_error;
  EXPECT_EQ(observed_states_.count(LocalizationStatus::LOST), 0U);

  const auto response = call_save_map();
  ASSERT_NE(response, nullptr);
  ASSERT_TRUE(response->success) << response->message;
  const MapMetadata metadata = read_map_metadata((output_directory / "map.yaml").string());
  EXPECT_FALSE(metadata.has_gps_origin);

  const std::vector<TrajectoryRow> rows = read_trajectory_rows(output_directory / "trajectory.csv");
  ASSERT_GE(rows.size(), 2U);
  const TrajectoryRow& first = rows.front();
  const TrajectoryRow& last = rows.back();
  EXPECT_LT(std::hypot(first.x, first.y), kMaxStartPositionErrorM);
  EXPECT_LT(std::abs(first.yaw), kMaxStartYawErrorRad);
  EXPECT_GT(last.x, 0.75 * kForwardDistanceM);
  EXPECT_LT(last.x, 1.25 * kForwardDistanceM);
  EXPECT_LT(std::abs(last.y), kMaxLateralRatio * last.x);
  for (const TrajectoryRow& row : rows) {
    EXPECT_LT(std::abs(row.z), kMaxHeightM);
  }
  std::printf("[ INDOOR_MAPPING ] keyframes=%zu first=(%.3f,%.3f,yaw %.3f) last=(%.3f,%.3f,z %.3f)\n",
              rows.size(), first.x, first.y, first.yaw, last.x, last.y, last.z);
}

// Live preview for Foxglove (Issue #43 replay tooling): the map cloud and the path are latched topics.
TEST_F(LocalizationNodeTest, MappingPublishesTheLivePreviewMapCloudAndPath) {
  constexpr double kMinDrivenDistanceM = 0.5;
  world_ = std::make_unique<SyntheticWorld>(
      std::vector<Eigen::Vector2d>{Eigen::Vector2d(0.0, 3.0), Eigen::Vector2d(30.0, 3.0)}, true);
  create_node(make_indoor_mapping_options(temp_directory_ / "preview", true));
  subscribe_visualization();
  gps_variance_m2_ = 1.0;
  bring_up();

  drive_mapping_without_gps_along_x();
  spin_for(500ms);

  ASSERT_TRUE(last_map_cloud_.has_value());
  EXPECT_EQ(last_map_cloud_->header.frame_id, "map");
  EXPECT_GT(last_map_cloud_->width, 100U);
  ASSERT_TRUE(last_path_.has_value());
  EXPECT_EQ(last_path_->header.frame_id, "map");
  ASSERT_GE(last_path_->poses.size(), 2U);
  const double driven_x =
      last_path_->poses.back().pose.position.x - last_path_->poses.front().pose.position.x;
  EXPECT_GT(driven_x, kMinDrivenDistanceM);
}

TEST_F(LocalizationNodeTest, VisualizationEnabledFalsePublishesNeitherMapCloudNorPath) {
  create_node(make_indoor_mapping_options(temp_directory_ / "preview_off", false));
  bring_up();

  drive_mapping_without_gps_along_x();

  EXPECT_EQ(helper_->count_publishers("/lightnav/localization/map_cloud"), 0U);
  EXPECT_EQ(helper_->count_publishers("/lightnav/localization/path"), 0U);
}

TEST_F(LocalizationNodeTest, LocalizationModePublishesThePriorMapCloudOnActivate) {
  create_node(make_options(map_file_.string(), map_yaml_.string()));
  subscribe_visualization();

  bring_up();

  ASSERT_TRUE(last_map_cloud_.has_value());
  EXPECT_EQ(last_map_cloud_->header.frame_id, "map");
  EXPECT_GT(last_map_cloud_->width, 100U);
}

// Acceptance (b): a map without a GPS origin plus set_initial_pose (with yaw) keeps TRACKING with only the
// wheel and the point cloud, for longer than gps_timeout_s (3 s) + tracking_window_s (5 s).
TEST_F(LocalizationNodeTest, TracksWithoutGpsOnAMapWithoutGpsOrigin) {
  constexpr auto kHold = 10000ms;
  create_node(make_options(map_file_.string(), no_origin_yaml_.string()));
  bring_up();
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
  const std::shared_ptr<SetInitialPose::Response> response = future.get();
  ASSERT_TRUE(response->accepted) << response->message;
  ASSERT_TRUE(run_until(
      [this]() { return last_status_.state == LocalizationStatus::TRACKING && odom_count_ > 0; },
      10000ms, kInputWheel | kInputScans))
      << "last_error: " << last_status_.last_error;

  observed_states_.clear();
  run_for(kHold, kInputWheel | kInputScans);
  EXPECT_EQ(observed_states_, std::set<uint8_t>{LocalizationStatus::TRACKING})
      << "last_error: " << last_status_.last_error;
  const Eigen::Vector2d position_error =
      Eigen::Vector2d(last_odom_.pose.pose.position.x, last_odom_.pose.pose.position.y) -
      kTruthPosition.head<2>();
  EXPECT_LT(position_error.norm(), 0.2);
}

// ---- Issue #93: save_map twice, the stop-time save without loops, the reported-std limit, preliminary maps.

TEST_F(LocalizationNodeTest, SecondSaveMapWithoutNewKeyframesSucceedsWithoutSavingAgain) {
  const std::filesystem::path output_directory = temp_directory_ / "mapping_save_twice";
  create_node(make_mapping_options(output_directory));
  bring_up();
  const Eigen::Isometry3d last_pose = drive_mapping_forward();
  ASSERT_GT(odom_count_, 0) << last_status_.last_error;

  const auto first = call_save_map();
  ASSERT_NE(first, nullptr);
  ASSERT_TRUE(first->success) << first->message;
  EXPECT_NE(first->message.find("loop closures: off"), std::string::npos) << first->message;
  const auto saved = snapshot_map_files(output_directory);

  drive_mapping([&last_pose](double /*elapsed*/) { return last_pose; }, 1000ms);
  const auto second = call_save_map();
  ASSERT_NE(second, nullptr);
  EXPECT_TRUE(second->success) << second->message;
  EXPECT_EQ(second->message, lightnav_localization::kMapAlreadySavedMessage);
  const auto after_second = snapshot_map_files(output_directory);
  ASSERT_EQ(saved.size(), after_second.size());
  for (std::size_t index = 0; index < saved.size(); ++index) {
    EXPECT_EQ(saved[index].first, after_second[index].first) << "file " << index;
    EXPECT_EQ(saved[index].second, after_second[index].second) << "file " << index;
  }
}

rclcpp::NodeOptions with_loop_closing_enabled(rclcpp::NodeOptions options) {
  std::vector<rclcpp::Parameter> overrides = options.parameter_overrides();
  overrides.emplace_back("loop_closure_enabled", true);
  options.parameter_overrides(overrides);
  return options;
}

TEST_F(LocalizationNodeTest, StopTimeSaveDoesNotRunLoopClosingEvenWhenEnabled) {
  const std::filesystem::path output_directory = temp_directory_ / "mapping_stop_without_loops";
  create_node(with_loop_closing_enabled(make_mapping_options(output_directory)));
  bring_up();
  const Eigen::Isometry3d last_pose = drive_mapping_forward();
  ASSERT_GT(odom_count_, 0) << last_status_.last_error;
  drive_mapping([&last_pose](double /*elapsed*/) { return last_pose; }, 500ms);

  ASSERT_EQ(node_->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  const MapMetadata metadata = read_map_metadata((output_directory / "map.yaml").string());
  EXPECT_EQ(metadata.save_stage, lightnav_localization::MapSaveStage::kFinal);
  EXPECT_FALSE(metadata.loop_closure_count.has_value());
}

TEST_F(LocalizationNodeTest, SaveMapRunsLoopClosingWhenEnabledAndReportsTheCount) {
  const std::filesystem::path output_directory = temp_directory_ / "mapping_save_with_loops";
  create_node(with_loop_closing_enabled(make_mapping_options(output_directory)));
  bring_up();
  drive_mapping_forward();
  ASSERT_GT(odom_count_, 0) << last_status_.last_error;

  const auto response = call_save_map();
  ASSERT_NE(response, nullptr);
  ASSERT_TRUE(response->success) << response->message;
  EXPECT_EQ(response->message.find("loop closures: off"), std::string::npos) << response->message;
  EXPECT_NE(response->message.find("loop closures: "), std::string::npos) << response->message;
  const MapMetadata metadata = read_map_metadata((output_directory / "map.yaml").string());
  EXPECT_EQ(metadata.save_stage, lightnav_localization::MapSaveStage::kFinal);
  // A straight drive has no loop: the detection ran and found none (0), which is not the same as not run.
  ASSERT_TRUE(metadata.loop_closure_count.has_value());
  EXPECT_EQ(*metadata.loop_closure_count, 0);
}

namespace {
constexpr double kLargeReportedStdM = 5.0;
constexpr double kReportedStdLimitM = 1.0;
}  // namespace

// A fix that reports `reported_std_m` (the receiver's own estimate: DIAGONAL_KNOWN, as the real driver does).
TEST_F(LocalizationNodeTest, MappingOriginWaitsForTheReportedStdAndTheWaitNoteDisappears) {
  const std::filesystem::path output_directory = temp_directory_ / "mapping_reported_std";
  rclcpp::NodeOptions options = make_mapping_options(output_directory);
  std::vector<rclcpp::Parameter> overrides = options.parameter_overrides();
  overrides.emplace_back("init_gps_reported_std_max_m", kReportedStdLimitM);
  options.parameter_overrides(overrides);
  create_node(options);
  bring_up();

  const auto publish_fix_reporting = [this](double reported_std_m) {
    sensor_msgs::msg::NavSatFix fix = make_gnss_fix(node_->get_clock()->now(), 0, 0.0);
    fix.position_covariance[0] = reported_std_m * reported_std_m;
    fix.position_covariance[4] = reported_std_m * reported_std_m;
    gps_publisher_->publish(fix);
  };
  ASSERT_TRUE(run_until(
      [&]() {
        publish_fix_reporting(kLargeReportedStdM);
        return last_status_.last_error.find("waiting for a GPS fix with reported std <= 1.0 m") !=
               std::string::npos;
      },
      4000ms, kInputWheel | kInputScans))
      << last_status_.last_error;
  EXPECT_NE(last_status_.last_error.find("(latest 5.0 m)"), std::string::npos) << last_status_.last_error;
  EXPECT_EQ(odom_count_, 0);

  ASSERT_TRUE(run_until(
      [&]() {
        publish_fix_reporting(0.5);
        return last_status_.last_error.find("waiting for a GPS fix") == std::string::npos;
      },
      4000ms, kInputWheel | kInputScans))
      << last_status_.last_error;
}

TEST_F(LocalizationNodeTest, LocalizationInitialAlignmentWaitsForTheReportedStdAndATrustedFixClearsTheNote) {
  rclcpp::NodeOptions options = make_options(map_file_.string(), map_yaml_.string());
  options.append_parameter_override("init_gps_reported_std_max_m", kReportedStdLimitM);
  create_node(options);
  bring_up();

  const auto publish_fix_reporting = [this](double reported_std_m) {
    sensor_msgs::msg::NavSatFix fix = make_gnss_fix(node_->get_clock()->now(), 0, 0.0);
    fix.position_covariance[0] = reported_std_m * reported_std_m;
    fix.position_covariance[4] = reported_std_m * reported_std_m;
    gps_publisher_->publish(fix);
  };
  ASSERT_TRUE(run_until(
      [&]() {
        publish_fix_reporting(kLargeReportedStdM);
        return last_status_.last_error.find("waiting for a GPS fix with reported std <= 1.0 m") !=
               std::string::npos;
      },
      4000ms, kInputWheel | kInputScans))
      << last_status_.last_error;
  EXPECT_EQ(last_status_.state, LocalizationStatus::INITIALIZING);
  EXPECT_EQ(odom_count_, 0);

  ASSERT_TRUE(run_until(
      [&]() {
        publish_fix_reporting(0.5);
        return last_status_.last_error.find("waiting for a GPS fix") == std::string::npos;
      },
      4000ms, kInputWheel | kInputScans))
      << last_status_.last_error;
}

TEST_F(LocalizationNodeTest, ReportedStdLimitOfZeroAndAFixWithoutAReportAreNotRefused) {
  rclcpp::NodeOptions options = make_options(map_file_.string(), map_yaml_.string());
  options.append_parameter_override("init_gps_reported_std_max_m", kReportedStdLimitM);
  create_node(options);
  bring_up();
  ASSERT_TRUE(run_until(
      [this]() {
        sensor_msgs::msg::NavSatFix fix = make_gnss_fix(node_->get_clock()->now(), 0, 0.0);
        fix.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
        gps_publisher_->publish(fix);
        return status_count_ > 0;
      },
      3000ms, kInputWheel | kInputScans));
  EXPECT_EQ(last_status_.last_error.find("waiting for a GPS fix"), std::string::npos)
      << last_status_.last_error;
}

TEST_F(LocalizationNodeTest, PreliminaryMapAddsANoteToLastErrorAndAnOptimizedMapDoesNot) {
  const std::filesystem::path preliminary_yaml = temp_directory_ / "map_preliminary.yaml";
  MapMetadata preliminary;
  preliminary.has_gps_origin = true;
  preliminary.origin_latitude_deg = kOrigin.latitude_deg;
  preliminary.origin_longitude_deg = kOrigin.longitude_deg;
  preliminary.origin_altitude_m = kOrigin.altitude_m;
  preliminary.batch_optimized = false;
  write_map_metadata(preliminary_yaml.string(), preliminary);
  create_node(make_options(map_file_.string(), preliminary_yaml.string()));
  bring_up();
  ASSERT_TRUE(run_until([this]() { return status_count_ > 0; }, 2000ms, kInputWheel | kInputScans));
  EXPECT_NE(last_status_.last_error.find(lightnav_localization::kPreliminaryMapNote), std::string::npos)
      << last_status_.last_error;
  close_node();

  create_node(make_options(map_file_.string(), map_yaml_.string()));
  bring_up();
  ASSERT_TRUE(run_until([this]() { return status_count_ > 0; }, 2000ms, kInputWheel | kInputScans));
  EXPECT_EQ(last_status_.last_error.find(lightnav_localization::kPreliminaryMapNote), std::string::npos)
      << last_status_.last_error;
}

// config/localization.yaml lists every parameter of this issue, with the value the node declares as default.
TEST_F(LocalizationNodeTest, LocalizationYamlListsTheNewParametersWithTheNodeDefaults) {
  const std::filesystem::path config_path =
      std::filesystem::path(__FILE__).parent_path().parent_path() / "config" / "localization.yaml";
  std::ifstream stream(config_path);
  ASSERT_TRUE(stream) << config_path;
  std::map<std::string, std::string> yaml_values;
  std::string line;
  while (std::getline(stream, line)) {
    const std::size_t indent = line.find_first_not_of(' ');
    if (indent != 4 || line[indent] == '#') continue;
    const std::size_t separator = line.find(':', indent);
    if (separator == std::string::npos) continue;
    const std::size_t value_begin = line.find_first_not_of(' ', separator + 1);
    yaml_values[line.substr(indent, separator - indent)] =
        value_begin == std::string::npos ? "" : line.substr(value_begin);
  }
  create_node(make_options(map_file_.string(), map_yaml_.string()));
  for (const char* name :
       {"absolute_sigma_tilt_rad", "absolute_sigma_z_m", "init_gps_reported_std_max_m",
        "loop_closure_enabled", "loop_closure_min_path_gap_m", "loop_closure_query_spacing_m",
        "loop_closure_search_radius_m", "loop_closure_search_radius_per_m",
        "loop_closure_max_search_radius_m", "loop_closure_max_rounds", "map_save_keyframe_clouds"}) {
    const auto found = yaml_values.find(name);
    ASSERT_NE(found, yaml_values.end()) << name << " is missing from config/localization.yaml";
    const rclcpp::Parameter declared = node_->get_parameter(name);
    switch (declared.get_type()) {
      case rclcpp::ParameterType::PARAMETER_BOOL:
        EXPECT_EQ(found->second == "true", declared.as_bool()) << name;
        break;
      case rclcpp::ParameterType::PARAMETER_INTEGER:
        EXPECT_EQ(std::stoll(found->second), declared.as_int()) << name;
        break;
      case rclcpp::ParameterType::PARAMETER_DOUBLE:
        EXPECT_DOUBLE_EQ(std::stod(found->second), declared.as_double()) << name;
        break;
      default:
        ADD_FAILURE() << name << " has an unexpected type";
    }
  }
}

// ---- External IMU (Issue #92 L3) ----

namespace {

constexpr char kImuTopic[] = "/imu/data_raw";
constexpr char kImuDiagnosticsName[] = "localization_node: IMU";

rclcpp::NodeOptions with_imu_topic(rclcpp::NodeOptions options, const std::string& imu_topic) {
  options.append_parameter_override("imu_topic", imu_topic);
  return options;
}

}  // namespace

TEST_F(LocalizationNodeTest, ImuParametersDeclareTheContractDefaults) {
  create_node(make_options(map_file_.string(), map_yaml_.string()));
  EXPECT_EQ(node_->get_parameter("imu_topic").as_string(), "");
  EXPECT_TRUE(node_->get_parameter("imu_yaw_prediction_enabled").as_bool());
  EXPECT_DOUBLE_EQ(node_->get_parameter("imu_gyro_noise_density_rad_s_sqrt_hz").as_double(), 1.0e-3);
  EXPECT_DOUBLE_EQ(node_->get_parameter("imu_gyro_bias_sigma_rad_s").as_double(), 5.0e-4);
  EXPECT_DOUBLE_EQ(node_->get_parameter("imu_gyro_scale_sigma").as_double(), 0.01);
  EXPECT_DOUBLE_EQ(node_->get_parameter("imu_max_gap_s").as_double(), 0.05);
  EXPECT_DOUBLE_EQ(node_->get_parameter("imu_max_rate_rad_s").as_double(), 10.0);
  EXPECT_DOUBLE_EQ(node_->get_parameter("imu_stationary_window_s").as_double(), 2.0);
  EXPECT_DOUBLE_EQ(node_->get_parameter("imu_bias_max_abs_rad_s").as_double(), 0.05);
  EXPECT_DOUBLE_EQ(node_->get_parameter("imu_bias_max_std_rad_s").as_double(), 0.1);
  EXPECT_DOUBLE_EQ(node_->get_parameter("imu_up_axis_warn_deg").as_double(), 10.0);
  EXPECT_DOUBLE_EQ(node_->get_parameter("imu_timeout_s").as_double(), 0.5);
}

// config/localization.yaml lists every IMU parameter with the value the node declares as default.
TEST_F(LocalizationNodeTest, LocalizationYamlListsTheImuParametersWithTheNodeDefaults) {
  const std::filesystem::path config_path =
      std::filesystem::path(__FILE__).parent_path().parent_path() / "config" / "localization.yaml";
  std::ifstream stream(config_path);
  ASSERT_TRUE(stream) << config_path;
  std::map<std::string, std::string> yaml_values;
  std::string line;
  while (std::getline(stream, line)) {
    const std::size_t indent = line.find_first_not_of(' ');
    if (indent != 4 || line[indent] == '#') continue;
    const std::size_t separator = line.find(':', indent);
    if (separator == std::string::npos) continue;
    const std::size_t value_begin = line.find_first_not_of(' ', separator + 1);
    yaml_values[line.substr(indent, separator - indent)] =
        value_begin == std::string::npos ? "" : line.substr(value_begin);
  }
  create_node(make_options(map_file_.string(), map_yaml_.string()));
  ASSERT_NE(yaml_values.find("imu_topic"), yaml_values.end());
  EXPECT_EQ(yaml_values.at("imu_topic"), "\"\"");
  EXPECT_EQ(node_->get_parameter("imu_topic").as_string(), "");
  ASSERT_NE(yaml_values.find("imu_yaw_prediction_enabled"), yaml_values.end());
  EXPECT_EQ(yaml_values.at("imu_yaw_prediction_enabled") == "true",
            node_->get_parameter("imu_yaw_prediction_enabled").as_bool());
  for (const char* name :
       {"imu_gyro_noise_density_rad_s_sqrt_hz", "imu_gyro_bias_sigma_rad_s", "imu_gyro_scale_sigma",
        "imu_max_gap_s", "imu_max_rate_rad_s", "imu_stationary_window_s", "imu_bias_max_abs_rad_s",
        "imu_bias_max_std_rad_s", "imu_up_axis_warn_deg", "imu_timeout_s"}) {
    const auto found = yaml_values.find(name);
    ASSERT_NE(found, yaml_values.end()) << name << " is missing from config/localization.yaml";
    EXPECT_DOUBLE_EQ(std::stod(found->second), node_->get_parameter(name).as_double()) << name;
  }
}

// imu_topic "" means: no Imu subscription, and the /diagnostics names are the five of today.
TEST_F(LocalizationNodeTest, EmptyImuTopicCreatesNoSubscriptionAndNoImuDiagnostics) {
  create_node(make_options(map_file_.string(), map_yaml_.string()));
  bring_up();
  run_for(1500ms, kInputWheel);
  EXPECT_EQ(helper_->count_subscribers(kImuTopic), 0U);
  // No sensor_msgs/msg/Imu subscription of the node on any topic.
  for (const auto& [topic_name, type_names] : helper_->get_topic_names_and_types()) {
    if (std::find(type_names.begin(), type_names.end(), "sensor_msgs/msg/Imu") == type_names.end()) continue;
    for (const auto& subscription : helper_->get_subscriptions_info_by_topic(topic_name)) {
      EXPECT_NE(subscription.node_name(), "localization_node") << topic_name;
    }
  }
  EXPECT_EQ(diagnostics_levels_.size(), 5U);
  EXPECT_EQ(diagnostics_levels_.count("localization_node: GNSS"), 1U);
  EXPECT_EQ(diagnostics_levels_.count("localization_node: state"), 1U);
  EXPECT_EQ(diagnostics_levels_.count("localization_node: map match"), 1U);
  EXPECT_EQ(diagnostics_levels_.count("localization_node: errors"), 1U);
  EXPECT_EQ(diagnostics_levels_.count("localization_node: performance"), 1U);
  EXPECT_EQ(diagnostics_levels_.count(kImuDiagnosticsName), 0U);
}

TEST_F(LocalizationNodeTest, ImuTopicCreatesABestEffortDeepSubscription) {
  create_node(with_imu_topic(make_options(map_file_.string(), map_yaml_.string()), kImuTopic));
  bring_up();
  spin_for(300ms);
  EXPECT_EQ(helper_->count_subscribers(kImuTopic), 1U);
  const auto subscriptions = helper_->get_subscriptions_info_by_topic(kImuTopic);
  ASSERT_EQ(subscriptions.size(), 1U);
  EXPECT_EQ(subscriptions.front().node_name(), "localization_node");
  // The QoS the node asked for. (The graph reports the depth and the reliability differently on each RMW:
  // on Linux CI it showed depth 0 and an odd reliability value, so they are not read from the graph.)
  const std::optional<rclcpp::QoS> qos = node_->imu_subscription_qos_for_test();
  ASSERT_TRUE(qos.has_value());
  EXPECT_EQ(qos->reliability(), rclcpp::ReliabilityPolicy::BestEffort);
  EXPECT_EQ(qos->history(), rclcpp::HistoryPolicy::KeepLast);
  EXPECT_EQ(qos->depth(), 2000U);
}

TEST_F(LocalizationNodeTest, CleanupRemovesTheImuSubscriptionAndConfigureCreatesItAgain) {
  create_node(with_imu_topic(make_options(map_file_.string(), map_yaml_.string()), kImuTopic));
  bring_up();
  spin_for(300ms);
  ASSERT_EQ(helper_->count_subscribers(kImuTopic), 1U);
  ASSERT_EQ(node_->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(node_->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  spin_for(300ms);
  EXPECT_EQ(helper_->count_subscribers(kImuTopic), 0U);
  ASSERT_EQ(node_->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  spin_for(300ms);
  EXPECT_EQ(helper_->count_subscribers(kImuTopic), 1U);
}

// The three noise values must be positive and finite, the seconds and thresholds too; checked even
// while imu_topic is empty.
TEST_F(LocalizationNodeTest, ConfigureFailsWithInvalidImuParameters) {
  const std::vector<rclcpp::Parameter> invalid_parameters = {
      rclcpp::Parameter("imu_gyro_noise_density_rad_s_sqrt_hz", 0.0),
      rclcpp::Parameter("imu_gyro_noise_density_rad_s_sqrt_hz", -1.0e-3),
      rclcpp::Parameter("imu_gyro_bias_sigma_rad_s", 0.0),
      rclcpp::Parameter("imu_gyro_bias_sigma_rad_s", -1.0),
      rclcpp::Parameter("imu_gyro_scale_sigma", 0.0),
      rclcpp::Parameter("imu_gyro_scale_sigma", -0.01),
      rclcpp::Parameter("imu_gyro_scale_sigma", std::numeric_limits<double>::quiet_NaN()),
      rclcpp::Parameter("imu_max_gap_s", 0.0),
      rclcpp::Parameter("imu_max_rate_rad_s", -1.0),
      rclcpp::Parameter("imu_stationary_window_s", 0.0),
      rclcpp::Parameter("imu_stationary_window_s", 3.0),
      rclcpp::Parameter("imu_bias_max_abs_rad_s", 0.0),
      rclcpp::Parameter("imu_bias_max_std_rad_s", std::numeric_limits<double>::infinity()),
      rclcpp::Parameter("imu_up_axis_warn_deg", 0.0),
      rclcpp::Parameter("imu_timeout_s", -0.5)};
  for (const std::string& imu_topic : std::vector<std::string>{std::string(), std::string(kImuTopic)}) {
    for (const auto& parameter : invalid_parameters) {
      auto options = with_imu_topic(make_options(map_file_.string(), map_yaml_.string()), imu_topic);
      options.append_parameter_override(parameter.get_name(), parameter.get_parameter_value());
      create_node(options);
      EXPECT_EQ(node_->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED)
          << parameter.get_name() << " with imu_topic '" << imu_topic << "'";
      close_node();
    }
  }
}

// ---- IMU in the wheel callback and /diagnostics (Issue #92 L3, second part) ----

class LocalizationNodeImuTest : public LocalizationNodeTest {
 protected:
  void TearDown() override {
    imu_publisher_.reset();
    LocalizationNodeTest::TearDown();
  }

  void create_imu_node() {
    create_node(with_imu_topic(make_options(map_file_.string(), map_yaml_.string()), kImuTopic));
    imu_publisher_ = helper_->create_publisher<sensor_msgs::msg::Imu>(
        kImuTopic, rclcpp::SensorDataQoS().keep_last(2000));
  }

  void publish_imu(const rclcpp::Time& stamp, double yaw_rate_rad_s) {
    sensor_msgs::msg::Imu message;
    message.header.stamp = stamp;
    message.header.frame_id = "imu_link";
    message.angular_velocity.x = 0.001;
    message.angular_velocity.y = -0.002;
    message.angular_velocity.z = kImuBiasZ + yaw_rate_rad_s;
    message.linear_acceleration.z = 9.80665;  // gravity is +z: the board is level
    imu_publisher_->publish(message);
  }

  // Wheel at 50 Hz (the truth pose, standing still) and, when `has_imu`, the IMU at 200 Hz.
  void run_standing_still(std::chrono::milliseconds duration, bool has_imu) {
    const auto end = std::chrono::steady_clock::now() + duration;
    auto next_wheel = std::chrono::steady_clock::now();
    auto next_imu = next_wheel;
    while (std::chrono::steady_clock::now() < end) {
      const auto now = std::chrono::steady_clock::now();
      const rclcpp::Time stamp = node_->get_clock()->now();
      if (has_imu && now >= next_imu) {
        publish_imu(stamp, 0.0);
        while (next_imu <= now) next_imu += 5ms;
      }
      if (now >= next_wheel) {
        publish_wheel(stamp);
        while (next_wheel <= now) next_wheel += 20ms;
      }
      executor_.spin_some(5ms);
    }
  }

  const std::map<std::string, std::string>& imu_values() const {
    static const std::map<std::string, std::string> kEmpty;
    const auto found = diagnostics_values_.find(kImuDiagnosticsName);
    return found == diagnostics_values_.end() ? kEmpty : found->second;
  }

  static constexpr double kImuBiasZ = 0.003;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;
};

// ---- Consistency, increments and the test seams, driven by an in-place turn (Issue #92 L3) ----
//
// Everything below waits for a condition (with an upper limit) instead of a fixed time, because the
// inputs are published in real time and a busy machine makes fixed waits flaky.

namespace {

constexpr double kTurnRateRadPerSec = 0.5236;  // 90 deg in 3 s
constexpr double kQuickTurnRateRadPerSec = 1.0472;  // 90 deg in 1.5 s (keeps the tests short)
constexpr double kQuickTurnSec = 1.5;
constexpr double kSlowTurnRateRadPerSec = 0.3;
constexpr double kOverScaledGyro = 1.5;  // a gyro of 1.5 times the scale: wheels and LiDAR outvote it
constexpr double kWaitLimitSec = 8.0;
constexpr double kWheelRateHz = 50.0;

bool contains_imu_wording(const std::string& text) {
  std::string lower = text;
  std::transform(lower.begin(), lower.end(), lower.begin(),
                 [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
  return lower.find("imu") != std::string::npos || lower.find("gyro") != std::string::npos;
}

}  // namespace

class LocalizationNodeImuTurnTest : public LocalizationNodeImuTest {
 protected:
  using Condition = std::function<bool()>;

  // Wheel 50 Hz, scans 10 Hz, IMU 200 Hz (unless `is_imu_published` is false). The robot turns in place
  // at `true_yaw_rate_rad_s`; the IMU reports `gyro_scale` times that rate (-1: opposite sign). Phases
  // chain: the heading carries over. `wheel_scale` is how many times the true rotation the wheel
  // odometry reports (1.4: a slip).
  void run_phase(double duration_s, double true_yaw_rate_rad_s, double gyro_scale,
                 double wheel_scale = 1.0, bool is_imu_published = true) {
    const rclcpp::Time phase_start = node_->get_clock()->now();
    const double start_yaw = kTruthYaw + heading_offset_rad_;
    const double wheel_start_yaw = kTruthYaw + wheel_offset_rad_;
    auto next_wheel = std::chrono::steady_clock::now();
    auto next_scan = next_wheel;
    auto next_imu = next_wheel;
    const auto end = next_wheel + std::chrono::duration<double>(duration_s);
    while (std::chrono::steady_clock::now() < end) {
      const auto now = std::chrono::steady_clock::now();
      const rclcpp::Time stamp = node_->get_clock()->now();
      const double elapsed_s = (stamp - phase_start).seconds();
      Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
      pose.translation() = kTruthPosition;
      pose.linear() = Eigen::AngleAxisd(start_yaw + true_yaw_rate_rad_s * elapsed_s,
                                        Eigen::Vector3d::UnitZ()).toRotationMatrix();
      Eigen::Isometry3d wheel_pose = pose;
      wheel_pose.linear() = Eigen::AngleAxisd(wheel_start_yaw + wheel_scale * true_yaw_rate_rad_s * elapsed_s,
                                              Eigen::Vector3d::UnitZ()).toRotationMatrix();
      if (is_imu_published && now >= next_imu) {
        publish_imu(stamp, gyro_scale * true_yaw_rate_rad_s);
        while (next_imu <= now) next_imu += 5ms;
      }
      if (now >= next_wheel) {
        publish_wheel_at(stamp, wheel_pose);
        while (next_wheel <= now) next_wheel += 20ms;
      }
      if (now >= next_scan) {
        publish_scan_at(stamp, pose);
        while (next_scan <= now) next_scan += 100ms;
      }
      executor_.spin_some(5ms);
    }
    const double phase_seconds = (node_->get_clock()->now() - phase_start).seconds();
    heading_offset_rad_ += true_yaw_rate_rad_s * phase_seconds;
    wheel_offset_rad_ += wheel_scale * true_yaw_rate_rad_s * phase_seconds;
  }

  // Runs 0.2 s phases until `condition` holds; false when `timeout_s` has passed first.
  bool run_phase_until(const Condition& condition, double timeout_s, double true_yaw_rate_rad_s = 0.0,
                       double gyro_scale = 1.0, double wheel_scale = 1.0, bool is_imu_published = true) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
    while (!condition()) {
      if (std::chrono::steady_clock::now() >= end) return false;
      run_phase(0.2, true_yaw_rate_rad_s, gyro_scale, wheel_scale, is_imu_published);
    }
    return true;
  }

  // Waits for `count` more /diagnostics arrays, so that the values read afterwards come from the
  // state after the call (the first array may have been built before it).
  bool wait_for_fresh_diagnostics(int count = 2, bool is_imu_published = true) {
    const int target = complete_diagnostics_count_ + count;
    return run_phase_until([this, target] { return complete_diagnostics_count_ >= target; }, kWaitLimitSec,
                           0.0, 1.0, 1.0, is_imu_published);
  }

  std::string imu_value(const std::string& key) const {
    const auto found = imu_values().find(key);
    return found == imu_values().end() ? std::string() : found->second;
  }
  bool imu_value_is(const std::string& key, const std::string& value) const { return imu_value(key) == value; }
  std::size_t imu_count(const std::string& key) const { return std::stoul(imu_values().at(key)); }

  // Tracking at the truth, then standing still until the IMU is ready (bias and up axis known).
  void start_and_wait_until_ready() {
    start_tracking_at_truth();
    ASSERT_TRUE(run_phase_until([this] { return imu_value_is("state", "ready"); }, kWaitLimitSec));
    ASSERT_EQ(imu_value("consistency"), "unverified");
  }

  void reload_map_and_set_initial_pose_at_the_current_heading() {
    auto reload_client = helper_->create_client<std_srvs::srv::Trigger>("/localization_node/reload_map");
    auto reload_future =
        reload_client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    ASSERT_TRUE(run_phase_until(
        [&reload_future] { return reload_future.wait_for(0ms) == std::future_status::ready; }, 3.0));
    ASSERT_TRUE(reload_future.get()->success);
    auto request = std::make_shared<SetInitialPose::Request>();
    request->pose.header.frame_id = "map";
    request->pose.pose.pose.position.x = kTruthPosition.x();
    request->pose.pose.pose.position.y = kTruthPosition.y();
    request->pose.pose.pose.position.z = kTruthPosition.z();
    request->pose.pose.pose.orientation = quaternion_from_yaw(kTruthYaw + heading_offset_rad_);
    request->pose.pose.covariance[35] = 0.0;
    auto pose_future = set_initial_pose_client_->async_send_request(request);
    ASSERT_TRUE(run_phase_until(
        [&pose_future] { return pose_future.wait_for(0ms) == std::future_status::ready; }, 3.0));
    ASSERT_TRUE(pose_future.get()->accepted);
    ASSERT_TRUE(wait_for_fresh_diagnostics(3));  // the new Localizer has reported (about 2 s)
  }

  // |published yaw - true yaw| in degrees, in the map frame (the map starts at the truth).
  double truth_yaw_error_deg() const {
    const double error_rad = yaw_from_quaternion(last_odom_.pose.pose.orientation) -
                             (kTruthYaw + heading_offset_rad_);
    return std::abs(std::remainder(error_rad, 2.0 * M_PI)) * 180.0 / M_PI;
  }

  double heading_offset_rad_ = 0.0;  // the true heading, relative to kTruthYaw
  double wheel_offset_rad_ = 0.0;    // the heading the wheel odometry reports, relative to kTruthYaw
};

// waiting_for_data -> ready (gravity up axis and bias) -> the TF up axis is compared with gravity ->
// the IMU stops: stale, and the estimate goes on (Issue #92 section 4.4).
TEST_F(LocalizationNodeImuTurnTest, TheStateGoesFromWaitingForDataToReadyAndStaleAndAStoppedImuDoesNotStopTheEstimate) {
  create_imu_node();
  bring_up();
  start_tracking_at_truth();  // wheel and scans, no IMU yet
  ASSERT_TRUE(wait_for_fresh_diagnostics(2, false));
  ASSERT_EQ(diagnostics_levels_.count(kImuDiagnosticsName), 1U);
  EXPECT_EQ(diagnostics_levels_.at(kImuDiagnosticsName), diagnostic_msgs::msg::DiagnosticStatus::WARN);
  EXPECT_EQ(imu_value("state"), "waiting_for_data");
  EXPECT_EQ(imu_value("consistency"), "unverified");
  EXPECT_EQ(imu_value("up_axis_in_imu"), "unavailable");

  ASSERT_TRUE(run_phase_until([this] { return imu_value_is("state", "ready"); }, kWaitLimitSec));
  EXPECT_EQ(imu_value("consistency"), "unverified");
  EXPECT_EQ(diagnostics_levels_.at(kImuDiagnosticsName), diagnostic_msgs::msg::DiagnosticStatus::OK);
  EXPECT_EQ(imu_value("up_axis_in_imu").substr(0, 8), "0.000000");
  EXPECT_NEAR(std::stod(imu_value("yaw_bias_rad_s")), kImuBiasZ, 1e-6);
  EXPECT_GE(imu_count("bias_updates_total"), 1U);
  EXPECT_GT(std::stod(imu_value("sample_rate_hz")), 100.0);
  EXPECT_EQ(imu_value("tf_up_axis_disagreement_deg"), "unavailable");  // no TF: still OK

  // An IMU TF turned by 90 degrees disagrees with the gravity-based up axis by 90 degrees (a warning).
  geometry_msgs::msg::TransformStamped transform;
  transform.header.stamp = helper_->now();
  transform.header.frame_id = "base_footprint";
  transform.child_frame_id = "imu_link";
  transform.transform.rotation.x = std::sin(M_PI / 4.0);  // 90 degrees about x
  transform.transform.rotation.w = std::cos(M_PI / 4.0);
  static_broadcaster_->sendTransform(transform);
  ASSERT_TRUE(run_phase_until(
      [this] { return imu_value("tf_up_axis_disagreement_deg") != "unavailable"; }, kWaitLimitSec));
  EXPECT_NEAR(std::stod(imu_value("tf_up_axis_disagreement_deg")), 90.0, 2.0);
  EXPECT_EQ(imu_value("state"), "ready");
  EXPECT_EQ(diagnostics_levels_.at(kImuDiagnosticsName), diagnostic_msgs::msg::DiagnosticStatus::WARN);

  // The IMU stops while the wheel and the scans go on: stale (WARN), but the output continues at the
  // wheel rate, the localization state never becomes INPUT_STALE and last_error says nothing about the IMU.
  observed_states_.clear();
  const int odom_count_before_stop = odom_count_;
  const auto stop_time = std::chrono::steady_clock::now();
  ASSERT_TRUE(run_phase_until([this] { return imu_value_is("state", "stale"); }, kWaitLimitSec, 0.0, 1.0, 1.0, false));
  EXPECT_EQ(diagnostics_levels_.at(kImuDiagnosticsName), diagnostic_msgs::msg::DiagnosticStatus::WARN);
  constexpr double kMinimumStoppedSec = 1.5;
  const double detection_sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - stop_time).count();
  // Section 4.4: stale within 2 s of the wheel stamps, plus the 1 s period of /diagnostics and some slack.
  constexpr double kMaximumStaleDetectionSec = 2.0 + 1.0 + 0.5;
  std::printf("[ MEASURED ] stale seen %.2f s after the IMU stopped\n", detection_sec);
  EXPECT_LE(detection_sec, kMaximumStaleDetectionSec);
  if (detection_sec < kMinimumStoppedSec) run_phase(kMinimumStoppedSec - detection_sec, 0.0, 1.0, 1.0, false);
  const double stopped_sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - stop_time).count();
  constexpr double kMinimumOdomRatio = 0.8;  // of the wheel rate; the loop and the executor are not exact
  EXPECT_GE(odom_count_ - odom_count_before_stop, kMinimumOdomRatio * kWheelRateHz * stopped_sec);
  EXPECT_EQ(observed_states_.count(LocalizationStatus::INPUT_STALE), 0U);
  EXPECT_NE(last_status_.state, LocalizationStatus::INPUT_STALE);
  EXPECT_FALSE(contains_imu_wording(last_status_.last_error)) << last_status_.last_error;
}

TEST_F(LocalizationNodeImuTurnTest, ATurnWithACorrectGyroMakesTheConsistencyActiveAndASlipAfterwardsIsCorrected) {
  create_imu_node();
  std::atomic<int> scan_hook_calls{0};
  node_->set_scan_processing_hook_for_test([&scan_hook_calls] { ++scan_hook_calls; });
  bring_up();
  start_and_wait_until_ready();
  run_phase(kQuickTurnSec, kQuickTurnRateRadPerSec, 1.0);
  ASSERT_TRUE(run_phase_until([this] { return imu_value_is("consistency", "active"); }, kWaitLimitSec));
  // The increments are counted only while active: they reach the Localizer through the wheel callback.
  ASSERT_TRUE(run_phase_until([this] { return imu_count("yaw_increments_gyro_total") > 20U; }, kWaitLimitSec));
  EXPECT_EQ(diagnostics_levels_.at(kImuDiagnosticsName), diagnostic_msgs::msg::DiagnosticStatus::OK);
  EXPECT_GE(imu_count("consistency_confirmed_total"), 1U);
  EXPECT_EQ(imu_count("consistency_outvoted_total"), 0U);
  EXPECT_GE(imu_count("rotation_factors_added_total"), 1U);
  EXPECT_GT(imu_count("yaw_increments_gyro_total"), 10U * imu_count("yaw_increments_wheel_total"));
  EXPECT_GT(scan_hook_calls.load(), 0);

  // The wheels now report 1.4 times the true rotation (a slip) while the gyro and the LiDAR see the
  // true one: the estimate follows the gyro.
  const std::size_t factors_before_slip = imu_count("rotation_factors_added_total");
  run_phase(kQuickTurnSec, kQuickTurnRateRadPerSec, 1.0, 1.4);
  ASSERT_TRUE(run_phase_until(
      [this, factors_before_slip] { return imu_count("rotation_factors_added_total") > factors_before_slip; },
      kWaitLimitSec));
  ASSERT_TRUE(wait_for_fresh_diagnostics(3));
  EXPECT_EQ(imu_value("consistency"), "active");
  EXPECT_EQ(imu_count("consistency_outvoted_total"), 0U);
  EXPECT_LT(truth_yaw_error_deg(), 3.0);
}

TEST_F(LocalizationNodeImuTurnTest, AGyroWithTheOppositeSignIsNeverUsed) {
  create_imu_node();
  bring_up();
  start_and_wait_until_ready();
  run_phase(3.2, kTurnRateRadPerSec, -1.0);
  ASSERT_TRUE(run_phase_until([this] { return imu_value_is("consistency", "inconsistent"); }, kWaitLimitSec,
                              0.0, -1.0));
  EXPECT_EQ(diagnostics_levels_.at(kImuDiagnosticsName), diagnostic_msgs::msg::DiagnosticStatus::WARN);
  EXPECT_EQ(imu_count("rotation_factors_added_total"), 0U);
  EXPECT_EQ(imu_count("yaw_increments_gyro_total"), 0U);
  EXPECT_GE(imu_count("consistency_rejected_total"), 3U);
}

constexpr char kGyroOutvotedMessage[] = "gyro outvoted by wheel and LiDAR (kept: the gyro is trusted)";

// J7 (Issue #101): the gyro is trusted. A gyro that wheels and LiDAR outvote stays active; the diagnostics show
// the lost vote as a WARN with its own message, and go back to OK once an interval is not lost.
TEST_F(LocalizationNodeImuTurnTest, AnOutvotedGyroStaysActiveAndTheDiagnosticsWarnWhileTheVotesAreLost) {
  create_imu_node();
  bring_up();
  start_and_wait_until_ready();
  run_phase(kQuickTurnSec, kQuickTurnRateRadPerSec, 1.0);
  ASSERT_TRUE(run_phase_until([this] { return imu_value_is("consistency", "active"); }, kWaitLimitSec));
  ASSERT_TRUE(wait_for_fresh_diagnostics(2));
  ASSERT_EQ(imu_value("consistency"), "active");
  ASSERT_EQ(imu_count("consistency_outvoted_total"), 0U);
  EXPECT_EQ(diagnostics_levels_.at(kImuDiagnosticsName), diagnostic_msgs::msg::DiagnosticStatus::OK);
  EXPECT_EQ(diagnostics_messages_.at(kImuDiagnosticsName), "OK");

  // A slow turn with a gyro of 1.5 times the scale: wheels and LiDAR agree and outvote it. The turn goes on
  // until a diagnostics array shows the lost vote (the flag only covers the previous keyframe interval).
  ASSERT_TRUE(run_phase_until(
      [this] { return diagnostics_messages_[kImuDiagnosticsName] == kGyroOutvotedMessage; },
      kWaitLimitSec, kSlowTurnRateRadPerSec, kOverScaledGyro));
  EXPECT_EQ(diagnostics_levels_.at(kImuDiagnosticsName), diagnostic_msgs::msg::DiagnosticStatus::WARN);
  EXPECT_EQ(imu_value("consistency"), "active");  // not suspended, not disabled
  EXPECT_GE(imu_count("consistency_outvoted_total"), 1U);
  const std::size_t outvoted_when_warned = imu_count("consistency_outvoted_total");

  // Standing still with a correct gyro: nothing is lost any more, the WARN goes away, the count stays.
  ASSERT_TRUE(run_phase_until(
      [this] { return diagnostics_messages_[kImuDiagnosticsName] == "OK"; }, kWaitLimitSec));
  ASSERT_TRUE(wait_for_fresh_diagnostics(2));
  EXPECT_EQ(diagnostics_levels_.at(kImuDiagnosticsName), diagnostic_msgs::msg::DiagnosticStatus::OK);
  EXPECT_EQ(imu_value("consistency"), "active");
  EXPECT_GE(imu_count("consistency_outvoted_total"), outvoted_when_warned);
}

// Across Localizer rebuilds (reload_map + set_initial_pose), one thing at a time (Issue #101):
//   active stays active; the count of lost votes goes on from where it was, and no number of lost votes
//   changes the state (the gyro is trusted); on_cleanup -> on_configure goes back to unverified and 0.
// The test seams reach every new Localizer. (suspended and disabled_inconsistent are no longer reached by
// votes; the Localizer carries them over, which test_localizer.cpp checks.)
TEST_F(LocalizationNodeImuTurnTest, TheConsistencyAndTheOutvoteCountSurviveLocalizerRebuilds) {
  create_imu_node();
  std::atomic<int> scan_hook_calls{0};
  node_->set_scan_processing_hook_for_test([&scan_hook_calls] { ++scan_hook_calls; });
  bring_up();
  start_and_wait_until_ready();
  run_phase(kQuickTurnSec, kQuickTurnRateRadPerSec, 1.0);
  ASSERT_TRUE(run_phase_until([this] { return imu_value_is("consistency", "active"); }, kWaitLimitSec));

  // 1. active survives.
  reload_map_and_set_initial_pose_at_the_current_heading();
  EXPECT_EQ(imu_value("state"), "ready");  // the tracker (bias, up axis) outlives the Localizer
  EXPECT_EQ(imu_value("consistency"), "active");
  EXPECT_EQ(imu_count("consistency_outvoted_total"), 0U);

  // 2. active survives with its count. A slow turn with a gyro of 1.5 times the scale: the wheels and
  // LiDAR agree and outvote it. (A gyro of the opposite sign would move the internal odometry so far that
  // the LiDAR match is refused.)
  ASSERT_TRUE(run_phase_until([this] { return imu_count("consistency_outvoted_total") >= 1U; }, kWaitLimitSec,
                              kSlowTurnRateRadPerSec, kOverScaledGyro));
  ASSERT_TRUE(wait_for_fresh_diagnostics(3));
  ASSERT_EQ(imu_value("consistency"), "active");
  const std::size_t outvoted_before_reload = imu_count("consistency_outvoted_total");
  ASSERT_GE(outvoted_before_reload, 1U);
  const int hook_calls_before_reload = scan_hook_calls.load();
  reload_map_and_set_initial_pose_at_the_current_heading();
  EXPECT_EQ(imu_value("consistency"), "active");
  EXPECT_EQ(imu_count("consistency_outvoted_total"), outvoted_before_reload);
  EXPECT_GT(scan_hook_calls.load(), hook_calls_before_reload);

  // 3. The count goes on across the rebuild and passes the 3 that used to disable the gyro.
  constexpr std::size_t kFormerLimitOfLostVotes = 3;
  ASSERT_TRUE(run_phase_until(
      [this] { return imu_count("consistency_outvoted_total") > kFormerLimitOfLostVotes; }, kWaitLimitSec,
      kSlowTurnRateRadPerSec, kOverScaledGyro));
  ASSERT_TRUE(wait_for_fresh_diagnostics(3));
  EXPECT_EQ(imu_value("consistency"), "active");
  EXPECT_GT(imu_count("consistency_outvoted_total"), kFormerLimitOfLostVotes);
  EXPECT_GE(imu_count("rotation_factors_added_total"), 1U);

  // 4. active survives one more rebuild with the larger count, and the gyro is still used.
  const std::size_t outvoted_before_second_reload = imu_count("consistency_outvoted_total");
  reload_map_and_set_initial_pose_at_the_current_heading();
  EXPECT_EQ(imu_value("consistency"), "active");
  EXPECT_EQ(imu_count("consistency_outvoted_total"), outvoted_before_second_reload);
  const std::size_t gyro_increments_before = imu_count("yaw_increments_gyro_total");
  run_phase(kQuickTurnSec, kQuickTurnRateRadPerSec, 1.0);
  ASSERT_TRUE(wait_for_fresh_diagnostics(3));
  EXPECT_EQ(imu_value("consistency"), "active");
  EXPECT_GT(imu_count("yaw_increments_gyro_total"), gyro_increments_before);

  // 5. on_cleanup -> on_configure goes back to unverified and 0.
  ASSERT_EQ(node_->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(node_->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_EQ(node_->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(node_->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  diagnostics_values_.clear();
  ASSERT_TRUE(wait_for_fresh_diagnostics(2));
  EXPECT_EQ(imu_value("consistency"), "unverified");
  EXPECT_EQ(imu_count("consistency_outvoted_total"), 0U);
}

// Nothing is passed to the Localizer while the consistency is disabled_inconsistent (the node's branch).
TEST(GyroYawDeltaForLocalizer, NothingIsPassedWhileDisabledInconsistent) {
  const std::optional<double> integrated = 0.01;
  EXPECT_EQ(gyro_yaw_delta_for_localizer(GyroConsistencyState::kDisabledInconsistent, integrated),
            std::nullopt);
  for (const GyroConsistencyState state :
       {GyroConsistencyState::kUnverified, GyroConsistencyState::kActive, GyroConsistencyState::kSuspended}) {
    EXPECT_EQ(gyro_yaw_delta_for_localizer(state, integrated), integrated);
    EXPECT_EQ(gyro_yaw_delta_for_localizer(state, std::nullopt), std::nullopt);
  }
}


// Load (Issue #92 section 4.4): the IMU at 966 Hz, the wheel at 50 Hz, the scans at 10 Hz, and every scan
// takes 50 ms inside the wheel callback. The inputs come from a second thread, so that the samples pile
// up in the subscriptions while the node is busy. Standing still, a 90 degree turn, standing still.
class LocalizationNodeImuLoadTest : public LocalizationNodeImuTurnTest {
 protected:
  static constexpr double kImuRateHz = 966.0;
  static constexpr double kStandstillSec = 3.0;
  static constexpr double kScenarioSec = 6.5;

  void publish_wheel_from_thread(const rclcpp::Time& stamp, const Eigen::Isometry3d& pose) {
    // Not publish_wheel_at: that one records the stamp in a set the executor thread reads.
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
    wheel_publisher_->publish(message);
  }

  void run_loaded_scenario() {
    const auto start = std::chrono::steady_clock::now();
    const rclcpp::Time start_stamp = node_->get_clock()->now();
    double next_wheel_sec = 0.0;
    double next_scan_sec = 0.0;
    const long long sample_count = static_cast<long long>(kScenarioSec * kImuRateHz);
    for (long long index = 0; index < sample_count; ++index) {
      const double scheduled_sec = static_cast<double>(index) / kImuRateHz;
      std::this_thread::sleep_until(start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                                std::chrono::duration<double>(scheduled_sec)));
      const rclcpp::Time stamp = start_stamp + rclcpp::Duration::from_seconds(scheduled_sec);
      const double turn_sec = std::clamp(scheduled_sec - kStandstillSec, 0.0, kQuickTurnSec);
      const bool is_turning = scheduled_sec >= kStandstillSec && scheduled_sec < kStandstillSec + kQuickTurnSec;
      Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
      pose.translation() = kTruthPosition;
      pose.linear() = Eigen::AngleAxisd(kTruthYaw + kQuickTurnRateRadPerSec * turn_sec,
                                        Eigen::Vector3d::UnitZ()).toRotationMatrix();
      publish_imu(stamp, is_turning ? kQuickTurnRateRadPerSec : 0.0);
      while (next_wheel_sec <= scheduled_sec) {
        publish_wheel_from_thread(start_stamp + rclcpp::Duration::from_seconds(next_wheel_sec), pose);
        next_wheel_sec += 0.02;
      }
      while (next_scan_sec <= scheduled_sec) {
        publish_scan_at(start_stamp + rclcpp::Duration::from_seconds(next_scan_sec), pose);
        next_scan_sec += 0.1;
      }
    }
    heading_offset_rad_ = kQuickTurnRateRadPerSec * kQuickTurnSec;
    wheel_offset_rad_ = heading_offset_rad_;
  }

  // Runs the scenario with the scan processing delayed by 50 ms and prints the measured numbers.
  double run_with_scan_delay_and_report() {
    create_imu_node();
    node_->set_scan_processing_hook_for_test([] { std::this_thread::sleep_for(50ms); });
    bring_up();
    start_tracking_at_truth();
    std::atomic<bool> is_done{false};
    std::thread publisher([this, &is_done] {
      run_loaded_scenario();
      is_done = true;
    });
    while (!is_done) executor_.spin_some(5ms);
    publisher.join();
    // Publish nothing more (a restart would leave a gap in the IMU and cost increments): just wait for
    // /diagnostics to report the final counts.
    const int fresh_diagnostics_target = complete_diagnostics_count_ + 2;
    const bool is_reported = run_until(
        [this, fresh_diagnostics_target] { return complete_diagnostics_count_ >= fresh_diagnostics_target; },
        std::chrono::milliseconds(static_cast<int>(kWaitLimitSec * 1000.0)), 0);
    EXPECT_TRUE(is_reported) << "/diagnostics did not report after the scenario";
    if (!is_reported) return 0.0;  // (the caller's ratio check fails too)
    const std::size_t gyro_total = imu_count("yaw_increments_gyro_total");
    const std::size_t wheel_total = imu_count("yaw_increments_wheel_total");
    const double ratio = static_cast<double>(gyro_total) / static_cast<double>(gyro_total + wheel_total);
    std::printf("[ MEASURED ] load: gyro increments %zu, wheel increments %zu, ratio %.4f, skipped factors %zu, "
                "added factors %zu, yaw error %.3f deg, consistency %s\n",
                gyro_total, wheel_total, ratio, imu_count("rotation_factors_skipped_total"),
                imu_count("rotation_factors_added_total"), truth_yaw_error_deg(),
                imu_values().at("consistency").c_str());
    return ratio;
  }
};

TEST_F(LocalizationNodeImuLoadTest, ScansOf50MsAt966HzImuStillGiveGyroIncrementsToTheLocalizer) {
  const double ratio = run_with_scan_delay_and_report();
  EXPECT_GE(ratio, 0.95);
  EXPECT_LE(imu_count("rotation_factors_skipped_total"), 1U);
  EXPECT_EQ(imu_values().at("consistency"), "active");
  EXPECT_LT(truth_yaw_error_deg(), 3.0);
}
