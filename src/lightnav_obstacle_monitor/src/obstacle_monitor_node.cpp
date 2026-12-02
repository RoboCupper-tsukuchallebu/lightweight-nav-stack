#include "lightnav_obstacle_monitor/obstacle_monitor_node.hpp"

#include <cmath>
#include <exception>
#include <limits>
#include <algorithm>
#include <climits>
#include <set>

#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/transform_listener.h>

#include "lightnav_obstacle_monitor/frame_processor.hpp"
#include "lightnav_obstacle_monitor/freshness.hpp"
#include "lightnav_obstacle_monitor/sensor_projection.hpp"

namespace lightnav
{

namespace
{
double secondsSince(
  ObstacleMonitorNode::SteadyClock::time_point origin,
  ObstacleMonitorNode::SteadyClock::time_point now)
{
  return std::chrono::duration<double>(now - origin).count();
}
}  // namespace

ObstacleMonitorNode::ObstacleMonitorNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("obstacle_monitor", options)
{
  const ObstacleMonitorParameters defaults;
  rcl_interfaces::msg::ParameterDescriptor readOnly;
  readOnly.read_only = true;
  declare_parameter("points_topic", "/velodyne_points", readOnly);
  declare_parameter("points_qos_reliability", "reliable", readOnly);
  declare_parameter("scan_topic", "", readOnly);
  // true: a stale scan stops the robot (is_input_stale). false: points alone decide while the scan is unavailable.
  declare_parameter("scan_required", true);
  declare_parameter("base_frame", "base_link", readOnly);
  declare_parameter("memory_frame", "odom", readOnly);
  declare_parameter("blind_radius_m", 0.6);
  // Age of cells the current frame can confirm (observable).
  declare_parameter("memory_max_age_s", 30.0);
  // Age of cells the current frame cannot confirm (blind radius, no returns). See README.
  declare_parameter("memory_unobserved_max_age_s", 10.0);
  declare_parameter("memory_max_range_m", 10.0, readOnly);
  declare_parameter("tf_max_age_s", 0.5, readOnly);
  declare_parameter("memory_reset_report_s", 2.0, readOnly);
  declare_parameter("memory_jump_distance_m", 1.0, readOnly);
  declare_parameter("memory_jump_angle_rad", 0.7853981634, readOnly);
  declare_parameter("points_timeout_s", 0.5);
  declare_parameter("scan_timeout_s", 0.5);
  declare_parameter("tf_timeout_s", 0.1);
  declare_parameter("grid_size_m", defaults.gridSizeMeters, readOnly);
  declare_parameter("cell_size_m", defaults.cellSizeMeters, readOnly);
  declare_parameter("grid_origin_x_m", defaults.gridOriginXMeters, readOnly);
  declare_parameter("grid_origin_y_m", defaults.gridOriginYMeters, readOnly);
  declare_parameter("z_max_m", defaults.zMaxMeters);
  declare_parameter("height_diff_threshold_m", defaults.heightDifferenceThresholdMeters);
  declare_parameter("step_neighbor_radius_m", defaults.stepNeighborRadiusMeters, readOnly);
  declare_parameter("min_points_per_cell", defaults.minPointsPerCell);
  declare_parameter("scan_max_use_range_m", defaults.scanMaxUseRangeMeters);
  declare_parameter("inflation_radius_m", defaults.inflationRadiusMeters);
  declare_parameter("stop_zone_x_m", defaults.stopZoneXMeters);
  declare_parameter("stop_zone_y_half_m", defaults.stopZoneYHalfMeters);
  declare_parameter("slow_zone_x_m", defaults.slowZoneXMeters);
  declare_parameter("slow_zone_y_half_m", defaults.slowZoneYHalfMeters);
  declare_parameter("min_cell_count", defaults.minCellCount);
  declare_parameter("occupied_min_frames", defaults.occupiedMinFrames);
  declare_parameter("clear_hold_s", defaults.clearHoldSeconds);
  declare_parameter("watchdog_hz", 10.0, readOnly);
  // Robot body box in base_frame. Disabled by default; widening it hides obstacles, so read-only.
  declare_parameter("body_box_enabled", false, readOnly);
  for (const auto & name : {"body_box_min_x_m", "body_box_max_x_m", "body_box_min_y_m",
      "body_box_max_y_m", "body_box_min_z_m", "body_box_max_z_m"})
  {
    declare_parameter(name, 0.0, readOnly);
  }
  for (const auto & name : list_parameters({}, 1).names) {
    startupParameters_.emplace(name, get_parameter(name));
  }
  appliedParameters_ = startupParameters_;
  validationHandle_ = add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & changes) {
      auto result = validateParameters(changes, true);
      if (!result.successful) {RCLCPP_WARN(get_logger(), "parameter rejected: %s", result.reason.c_str());}
      return result;
    });
  applicationHandle_ = add_post_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & changes) {applyParameters(changes);});
}


rcl_interfaces::msg::SetParametersResult ObstacleMonitorNode::validateParameters(
  const std::vector<rclcpp::Parameter> & changes, bool runtime) const
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = false;
  auto reject = [&](const std::string & reason) {result.reason = reason; return result;};
  const std::set<std::string> increasing = {"z_max_m", "scan_max_use_range_m",
    "inflation_radius_m", "stop_zone_x_m", "stop_zone_y_half_m", "slow_zone_x_m",
    "slow_zone_y_half_m", "clear_hold_s", "blind_radius_m", "memory_max_age_s",
    "memory_unobserved_max_age_s"};
  const std::set<std::string> decreasing = {"height_diff_threshold_m", "min_points_per_cell",
    "min_cell_count", "occupied_min_frames", "points_timeout_s", "scan_timeout_s", "tf_timeout_s"};
  auto values = startupParameters_;
  for (auto & entry : values) {entry.second = get_parameter(entry.first);}
  for (const auto & parameter : changes) {
    const auto & name = parameter.get_name();
    if (name.rfind("qos_overrides.", 0) == 0 && !has_parameter(name)) {
      continue;  // rclcpp declares read-only QoS overrides when subscriptions are created.
    }
    if (name == "use_sim_time") {return reject("use_sim_time is read-only after construction");}
    if (name == "scan_required") {
      if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
        return reject(name + ": wrong type");
      }
      // Making the scan optional lowers safety, so a running node may only return to the startup value or to true.
      if (runtime && startupParameters_.at(name).as_bool() && !parameter.as_bool()) {
        return reject(name + ": must be on the conservative side of startup value (baseline=" +
          startupParameters_.at(name).value_to_string() + ", requested=" + parameter.value_to_string() + ")");
      }
      continue;
    }
    if (!increasing.count(name) && !decreasing.count(name)) {
      return reject(name + ": read-only parameter");
    }
    const auto & baseline = startupParameters_.at(name);
    if (parameter.get_type() != baseline.get_type()) {return reject(name + ": wrong type");}
    const double requested = parameter.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ?
      static_cast<double>(parameter.as_int()) : parameter.as_double();
    const double initial = baseline.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ?
      static_cast<double>(baseline.as_int()) : baseline.as_double();
    if (!(std::isfinite(requested) && std::isfinite(initial)) ||
      (runtime && !((increasing.count(name) && requested >= initial) ||
      (decreasing.count(name) && requested <= initial)))) {
      return reject(name + ": must be finite and on the conservative side of startup value (baseline=" +
        baseline.value_to_string() + ", requested=" + parameter.value_to_string() + ")");
    }
    values.insert_or_assign(name, parameter);
  }
  auto number = [&](const char * name) {
      const auto & value = values.at(name);
      return value.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ?
             static_cast<double>(value.as_int()) : value.as_double();
    };
  for (const auto & name : increasing) {
    if (!std::isfinite(number(name.c_str())) || number(name.c_str()) < 0.0) {
      return reject(name + ": must be finite and nonnegative");
    }
  }
  for (const auto & name : decreasing) {
    const double value = number(name.c_str());
    if (!std::isfinite(value) || value <= 0.0 || value > INT_MAX) {
      return reject(name + ": must be finite and positive");
    }
  }
  for (const auto & name : {"memory_max_age_s", "memory_unobserved_max_age_s"}) {
    if (number(name) <= 0.0) {
      return reject(std::string(name) + ": must be positive");
    }
  }
  const double size = number("grid_size_m"), cell = number("cell_size_m");
  const double originX = number("grid_origin_x_m"), originY = number("grid_origin_y_m");
  if (!(std::isfinite(size) && std::isfinite(cell) && std::isfinite(originX) &&
    std::isfinite(originY) && size > 0 && cell > 0 && size / cell <= INT_MAX &&
    originX <= 0 && originY <= -number("slow_zone_y_half_m") &&
    originY + size >= number("slow_zone_y_half_m") &&
    originX + size >= number("slow_zone_x_m") &&
    number("stop_zone_x_m") <= number("slow_zone_x_m") &&
    number("stop_zone_y_half_m") <= number("slow_zone_y_half_m"))) {
    return reject("stop zone must fit inside slow zone and grid");
  }
  result.successful = true;
  return result;
}

void ObstacleMonitorNode::applyParameters(const std::vector<rclcpp::Parameter> & changes)
{
  auto updated = parameters_;
  auto pointsTimeout = pointsTimeoutSeconds_, scanTimeout = scanTimeoutSeconds_;
  auto tfTimeout = tfTimeoutSeconds_;
  for (const auto & value : changes) {
    const auto & name = value.get_name();
    if (name == "z_max_m") {updated.zMaxMeters = value.as_double();}
    if (name == "height_diff_threshold_m") {updated.heightDifferenceThresholdMeters = value.as_double();}
    if (name == "min_points_per_cell") {updated.minPointsPerCell = static_cast<int>(value.as_int());}
    if (name == "scan_max_use_range_m") {updated.scanMaxUseRangeMeters = value.as_double();}
    if (name == "inflation_radius_m") {updated.inflationRadiusMeters = value.as_double();}
    if (name == "stop_zone_x_m") {updated.stopZoneXMeters = value.as_double();}
    if (name == "stop_zone_y_half_m") {updated.stopZoneYHalfMeters = value.as_double();}
    if (name == "slow_zone_x_m") {updated.slowZoneXMeters = value.as_double();}
    if (name == "slow_zone_y_half_m") {updated.slowZoneYHalfMeters = value.as_double();}
    if (name == "min_cell_count") {updated.minCellCount = static_cast<int>(value.as_int());}
    if (name == "occupied_min_frames") {updated.occupiedMinFrames = static_cast<int>(value.as_int());}
    if (name == "clear_hold_s") {updated.clearHoldSeconds = value.as_double();}
    if (name == "points_timeout_s") {pointsTimeout = value.as_double();}
    if (name == "scan_timeout_s") {scanTimeout = value.as_double();}
    if (name == "tf_timeout_s") {tfTimeout = value.as_double();}
    if (name == "blind_radius_m") {blindRadiusMeters_ = value.as_double();}
    if (name == "memory_max_age_s") {memoryMaxAgeSeconds_ = value.as_double();}
    if (name == "memory_unobserved_max_age_s") {memoryUnobservedMaxAgeSeconds_ = value.as_double();}
    if (name == "scan_required" && isScanRequired_ != value.as_bool()) {
      isScanRequired_ = value.as_bool();
      // The availability log is not kept up to date while the scan is required, so report from scratch.
      hasReportedScanUnavailable_ = false;
    }
  }
  parameters_ = updated;
  pointsTimeoutSeconds_ = pointsTimeout;
  scanTimeoutSeconds_ = scanTimeout;
  tfTimeoutSeconds_ = tfTimeout;
  if (memory_) {
    memory_->updateSafetyParameters(
      blindRadiusMeters_, memoryMaxAgeSeconds_, memoryUnobservedMaxAgeSeconds_);
  }
  if (stopHysteresis_) {
    stopHysteresis_->updateParameters(updated.minCellCount, updated.occupiedMinFrames, updated.clearHoldSeconds);
    slowHysteresis_->updateParameters(updated.minCellCount, updated.occupiedMinFrames, updated.clearHoldSeconds);
  }
  for (const auto & value : changes) {
    auto previousEntry = appliedParameters_.find(value.get_name());
    if (previousEntry == appliedParameters_.end()) {continue;}
    auto & previous = previousEntry->second;
    if (previous != value) {
      RCLCPP_INFO(get_logger(), "parameter changed: %s %s -> %s", value.get_name().c_str(),
        previous.value_to_string().c_str(), value.value_to_string().c_str());
      previous = value;
    }
  }
}

ObstacleMonitorNode::CallbackReturn ObstacleMonitorNode::on_configure(const rclcpp_lifecycle::State &)
{
  parameters_.gridSizeMeters = get_parameter("grid_size_m").as_double();
  parameters_.cellSizeMeters = get_parameter("cell_size_m").as_double();
  parameters_.gridOriginXMeters = get_parameter("grid_origin_x_m").as_double();
  parameters_.gridOriginYMeters = get_parameter("grid_origin_y_m").as_double();
  parameters_.zMaxMeters = get_parameter("z_max_m").as_double();
  parameters_.heightDifferenceThresholdMeters = get_parameter("height_diff_threshold_m").as_double();
  parameters_.stepNeighborRadiusMeters = get_parameter("step_neighbor_radius_m").as_double();
  parameters_.minPointsPerCell = static_cast<int>(get_parameter("min_points_per_cell").as_int());
  parameters_.scanMaxUseRangeMeters = get_parameter("scan_max_use_range_m").as_double();
  parameters_.inflationRadiusMeters = get_parameter("inflation_radius_m").as_double();
  parameters_.stopZoneXMeters = get_parameter("stop_zone_x_m").as_double();
  parameters_.stopZoneYHalfMeters = get_parameter("stop_zone_y_half_m").as_double();
  parameters_.slowZoneXMeters = get_parameter("slow_zone_x_m").as_double();
  parameters_.slowZoneYHalfMeters = get_parameter("slow_zone_y_half_m").as_double();
  parameters_.minCellCount = static_cast<int>(get_parameter("min_cell_count").as_int());
  parameters_.occupiedMinFrames = static_cast<int>(get_parameter("occupied_min_frames").as_int());
  parameters_.clearHoldSeconds = get_parameter("clear_hold_s").as_double();
  baseFrame_ = get_parameter("base_frame").as_string();
  memoryFrame_ = get_parameter("memory_frame").as_string();
  blindRadiusMeters_ = get_parameter("blind_radius_m").as_double();
  memoryMaxAgeSeconds_ = get_parameter("memory_max_age_s").as_double();
  memoryUnobservedMaxAgeSeconds_ = get_parameter("memory_unobserved_max_age_s").as_double();
  memoryMaxRangeMeters_ = get_parameter("memory_max_range_m").as_double();
  tfMaxAgeSeconds_ = get_parameter("tf_max_age_s").as_double();
  memoryResetReportSeconds_ = get_parameter("memory_reset_report_s").as_double();
  jumpDistanceMeters_ = get_parameter("memory_jump_distance_m").as_double();
  jumpAngleRadians_ = get_parameter("memory_jump_angle_rad").as_double();
  pointsTopic_ = get_parameter("points_topic").as_string();
  scanTopic_ = get_parameter("scan_topic").as_string();
  isScanRequired_ = get_parameter("scan_required").as_bool();
  const std::string pointsQosReliability = get_parameter("points_qos_reliability").as_string();
  pointsTimeoutSeconds_ = get_parameter("points_timeout_s").as_double();
  scanTimeoutSeconds_ = get_parameter("scan_timeout_s").as_double();
  tfTimeoutSeconds_ = get_parameter("tf_timeout_s").as_double();
  watchdogHz_ = get_parameter("watchdog_hz").as_double();

  const auto validation = validateParameters({}, false);
  if (!validation.successful) {
    RCLCPP_ERROR(get_logger(), "invalid parameters: %s", validation.reason.c_str());
    return CallbackReturn::FAILURE;
  }
  parameters_.bodyBox = readBodyBox();
  if (get_parameter("body_box_enabled").as_bool() && !parameters_.bodyBox) {
    RCLCPP_ERROR(get_logger(), "invalid parameters: body_box_min_*_m must be finite and smaller than body_box_max_*_m on every axis");
    return CallbackReturn::FAILURE;
  }

  rclcpp::QoS pointsQos(5);
  if (pointsQosReliability == "reliable") {
    pointsQos.reliable();
  } else if (pointsQosReliability == "best_effort") {
    pointsQos.best_effort();
  } else {
    RCLCPP_ERROR(
      get_logger(), "invalid points_qos_reliability '%s': must be 'reliable' or 'best_effort'",
      pointsQosReliability.c_str());
    return CallbackReturn::FAILURE;
  }
  pointsQos.durability_volatile();

  const bool isValid = parameters_.cellSizeMeters > 0.0 && parameters_.gridSizeMeters > 0.0 &&
    std::isfinite(parameters_.stepNeighborRadiusMeters) &&
    parameters_.stepNeighborRadiusMeters >= 0.0 && watchdogHz_ > 0.0 &&
    (!pointsTopic_.empty() || !scanTopic_.empty()) && (isScanRequired_ || !pointsTopic_.empty()) &&
    !memoryFrame_.empty() &&
    std::isfinite(blindRadiusMeters_) && blindRadiusMeters_ >= 0.0 &&
    std::isfinite(memoryMaxAgeSeconds_) && memoryMaxAgeSeconds_ > 0.0 &&
    std::isfinite(memoryUnobservedMaxAgeSeconds_) && memoryUnobservedMaxAgeSeconds_ > 0.0 &&
    std::isfinite(memoryMaxRangeMeters_) && memoryMaxRangeMeters_ > 0.0 &&
    std::isfinite(tfMaxAgeSeconds_) && tfMaxAgeSeconds_ > 0.0 &&
    std::isfinite(memoryResetReportSeconds_) && memoryResetReportSeconds_ > 0.0 &&
    std::isfinite(jumpDistanceMeters_) && jumpDistanceMeters_ > 0.0 &&
    std::isfinite(jumpAngleRadians_) && jumpAngleRadians_ > 0.0;
  if (!isValid) {
    RCLCPP_ERROR(get_logger(), "invalid parameters: sizes and watchdog_hz must be positive, step_neighbor_radius_m must be finite and nonnegative, at least one input topic and memory_frame are needed; scan_required=false needs points_topic; blind_radius_m must be finite and nonnegative; memory_max_age_s, memory_unobserved_max_age_s, memory_max_range_m, tf_max_age_s, memory_reset_report_s, memory_jump_distance_m and memory_jump_angle_rad must be finite and positive");
    return CallbackReturn::FAILURE;
  }
  geometry_ = GridGeometry::fromParameters(parameters_);
  memory_.emplace(geometry_, blindRadiusMeters_, memoryMaxAgeSeconds_, jumpDistanceMeters_,
    jumpAngleRadians_, memoryMaxRangeMeters_, memoryUnobservedMaxAgeSeconds_);
  worldFromBase_.reset();
  poseUpdate_.reset();
  memoryReset_.reset();
  stopHysteresis_.emplace(
    parameters_.minCellCount, parameters_.occupiedMinFrames, parameters_.clearHoldSeconds);
  slowHysteresis_.emplace(
    parameters_.minCellCount, parameters_.occupiedMinFrames, parameters_.clearHoldSeconds);
  pointsState_ = {};
  scanState_ = {};
  hasReportedScanUnavailable_ = false;
  lastPublish_.reset();

  tfBuffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tfListener_ = std::make_shared<tf2_ros::TransformListener>(*tfBuffer_, this, false);
  statusPublisher_ = create_publisher<lightnav_msgs::msg::ObstacleStatus>(
    "/lightnav/obstacle_status", rclcpp::QoS(10).reliable().durability_volatile());
  gridPublisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
    "/lightnav/local_grid", rclcpp::QoS(1).reliable().durability_volatile());
  if (!pointsTopic_.empty()) {
    pointsSubscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      pointsTopic_, pointsQos,
      [this](sensor_msgs::msg::PointCloud2::SharedPtr cloud) {handlePointCloud(cloud);});
  }
  if (!scanTopic_.empty()) {
    scanSubscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scanTopic_, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::SharedPtr scan) {handleLaserScan(scan);});
  }
  clearMemoryService_ = create_service<std_srvs::srv::Trigger>(
    "~/clear_memory",
    [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response) {handleClearMemory(*response);});
  return CallbackReturn::SUCCESS;
}

std::optional<BodyBox> ObstacleMonitorNode::readBodyBox() const
{
  if (!get_parameter("body_box_enabled").as_bool()) {
    return std::nullopt;
  }
  const BodyBox box{get_parameter("body_box_min_x_m").as_double(),
    get_parameter("body_box_max_x_m").as_double(), get_parameter("body_box_min_y_m").as_double(),
    get_parameter("body_box_max_y_m").as_double(), get_parameter("body_box_min_z_m").as_double(),
    get_parameter("body_box_max_z_m").as_double()};
  const auto isValidRange = [](double minimum, double maximum) {
      return std::isfinite(minimum) && std::isfinite(maximum) && minimum < maximum;
    };
  if (!(isValidRange(box.minXMeters, box.maxXMeters) && isValidRange(box.minYMeters, box.maxYMeters) &&
    isValidRange(box.minZMeters, box.maxZMeters)))
  {
    return std::nullopt;
  }
  return box;
}

void ObstacleMonitorNode::reportMemoryReset()
{
  memoryReset_ = SteadyClock::now();
  pointsState_.occupiedCells.clear();
  scanState_.occupiedCells.clear();
}

void ObstacleMonitorNode::handleClearMemory(std_srvs::srv::Trigger::Response & response)
{
  if (!memory_) {
    response.success = false;
    response.message = "obstacle memory is not configured";
    return;
  }
  const std::size_t clearedCount = memory_->size();
  memory_->clear();
  reportMemoryReset();
  response.success = true;
  response.message = "cleared " + std::to_string(clearedCount) + " remembered cells";
  RCLCPP_WARN(get_logger(), "obstacle memory cleared by service (%zu cells)", clearedCount);
}

ObstacleMonitorNode::CallbackReturn ObstacleMonitorNode::on_activate(const rclcpp_lifecycle::State &)
{
  statusPublisher_->on_activate();
  gridPublisher_->on_activate();
  hasReportedScanUnavailable_ = false;
  watchdogTimer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / watchdogHz_)),
    [this]() {handleWatchdog();});
  return CallbackReturn::SUCCESS;
}

void ObstacleMonitorNode::releaseActiveResources()
{
  watchdogTimer_.reset();
  if (statusPublisher_) {
    statusPublisher_->on_deactivate();
  }
  if (gridPublisher_) {
    gridPublisher_->on_deactivate();
  }
}

ObstacleMonitorNode::CallbackReturn ObstacleMonitorNode::on_deactivate(const rclcpp_lifecycle::State &)
{
  releaseActiveResources();
  return CallbackReturn::SUCCESS;
}

ObstacleMonitorNode::CallbackReturn ObstacleMonitorNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  pointsSubscription_.reset();
  scanSubscription_.reset();
  clearMemoryService_.reset();
  statusPublisher_.reset();
  gridPublisher_.reset();
  memory_.reset();
  worldFromBase_.reset();
  tfListener_.reset();
  tfBuffer_.reset();
  return CallbackReturn::SUCCESS;
}

ObstacleMonitorNode::CallbackReturn ObstacleMonitorNode::on_shutdown(const rclcpp_lifecycle::State &)
{
  releaseActiveResources();
  pointsSubscription_.reset();
  scanSubscription_.reset();
  clearMemoryService_.reset();
  return CallbackReturn::SUCCESS;
}

std::optional<Eigen::Isometry3d> ObstacleMonitorNode::lookupBaseFromSensor(
  const std::string & sensorFrame, SensorState & state)
{
  state.sensorFrame = sensorFrame;
  try {
    const auto transform =
      tfBuffer_->lookupTransform(baseFrame_, sensorFrame, tf2::TimePointZero);
    state.hasLastTransformFailed = false;
    return tf2::transformToEigen(transform);
  } catch (const tf2::TransformException & exception) {
    state.hasLastTransformFailed = true;
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "TF %s -> %s unavailable: %s", sensorFrame.c_str(),
      baseFrame_.c_str(), exception.what());
    return std::nullopt;
  }
}

bool ObstacleMonitorNode::updateMemory(const ObstacleGrid & grid,
  const Eigen::Isometry3d & baseFromSensor, const builtin_interfaces::msg::Time & stamp,
  bool & memoryTfStale)
{
  try {
    const rclcpp::Time frameTime(stamp, get_clock()->get_clock_type());
    if (frameTime.nanoseconds() == 0 || std::abs((get_clock()->now() - frameTime).seconds()) > tfMaxAgeSeconds_) {
      throw tf2::TransformException("sensor timestamp is stale");
    }
    geometry_msgs::msg::TransformStamped transform;
    try {
      transform = tfBuffer_->lookupTransform(memoryFrame_, baseFrame_, frameTime);
    } catch (const tf2::ExtrapolationException &) {
      transform = tfBuffer_->lookupTransform(memoryFrame_, baseFrame_, tf2::TimePointZero);
      const rclcpp::Time latestTime(transform.header.stamp, get_clock()->get_clock_type());
      // Only accept a slightly older pose; never substitute a future pose.
      if (latestTime.nanoseconds() == 0 || latestTime > frameTime ||
        (frameTime - latestTime).seconds() > tfMaxAgeSeconds_) {
        throw tf2::TransformException("latest memory transform is outside the allowed age");
      }
    }
    const rclcpp::Time transformTime(transform.header.stamp, get_clock()->get_clock_type());
    if (transformTime.nanoseconds() != 0 &&
      std::abs((get_clock()->now() - transformTime).seconds()) > tfMaxAgeSeconds_) {
      throw tf2::TransformException("memory transform is stale");
    }
    worldFromBase_ = tf2::transformToEigen(transform);
    poseUpdate_ = SteadyClock::now();
    memoryTfStale = false;
  } catch (const tf2::TransformException & exception) {
    memoryTfStale = true;
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "memory TF unavailable: %s", exception.what());
    return false;
  }
  const double nowSeconds = std::chrono::duration<double>(SteadyClock::now().time_since_epoch()).count();
  if (memory_->update(grid.occupiedCells(), grid.groundCells(), *worldFromBase_,
      baseFromSensor.translation(), nowSeconds)) {
    reportMemoryReset();
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "memory cleared after TF jump");
  }
  return true;
}

void ObstacleMonitorNode::handlePointCloud(const sensor_msgs::msg::PointCloud2::SharedPtr cloud)
{
  const auto frameStart = SteadyClock::now();
  const auto baseFromSensor = lookupBaseFromSensor(cloud->header.frame_id, pointsState_);
  if (!baseFromSensor) {
    publishResult(frameStart, false);
    return;
  }
  ObstacleGrid grid(geometry_, parameters_);
  try {
    projectPointCloud(*cloud, *baseFromSensor, grid);
  } catch (const std::exception & exception) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "%s", exception.what());
    publishResult(frameStart, false);
    return;
  }
  if (!updateMemory(grid, *baseFromSensor, cloud->header.stamp, pointsState_.memoryTfStale)) {
    publishResult(frameStart, false);
    return;
  }
  pointsState_.occupiedCells = grid.occupiedCells();
  pointsState_.lastUpdate = SteadyClock::now();
  publishResult(frameStart, true);
}

void ObstacleMonitorNode::handleLaserScan(const sensor_msgs::msg::LaserScan::SharedPtr scan)
{
  const auto frameStart = SteadyClock::now();
  const auto baseFromSensor = lookupBaseFromSensor(scan->header.frame_id, scanState_);
  if (!baseFromSensor) {
    return;
  }
  ObstacleGrid grid(geometry_, parameters_);
  projectLaserScan(*scan, *baseFromSensor, parameters_.scanMaxUseRangeMeters, grid);
  if (!updateMemory(grid, *baseFromSensor, scan->header.stamp, scanState_.memoryTfStale)) {
    publishResult(frameStart, false);
    return;
  }
  scanState_.occupiedCells = grid.occupiedCells();
  scanState_.lastUpdate = SteadyClock::now();
  // The 3D cloud drives publishing when enabled; the scan drives it only when it is alone.
  if (pointsTopic_.empty()) {
    publishResult(frameStart, true);
  }
}

void ObstacleMonitorNode::handleWatchdog()
{
  const auto now = SteadyClock::now();
  const double publishPeriodSeconds = 1.0 / watchdogHz_;
  if (!lastPublish_ || secondsSince(*lastPublish_, now) >= publishPeriodSeconds) {
    publishResult(now, false);
  }
}

// ObstacleStatus has no field for a degraded optional input (contract: Issue #1), so a change is logged once.
void ObstacleMonitorNode::reportOptionalScanAvailability(const std::vector<std::string> & staleSources)
{
  const bool isUnavailable = !staleSources.empty();
  if (isUnavailable == hasReportedScanUnavailable_) {
    return;
  }
  hasReportedScanUnavailable_ = isUnavailable;
  if (!isUnavailable) {
    RCLCPP_INFO(get_logger(), "scan recovered: using it again (scan_required=false)");
    return;
  }
  std::string causes;
  for (const auto & cause : staleSources) {
    causes += (causes.empty() ? "" : ", ") + cause;
  }
  RCLCPP_WARN(
    get_logger(),
    "scan unavailable (%s): not marking the input stale because scan_required=false; deciding with points only",
    causes.c_str());
}

void ObstacleMonitorNode::publishResult(
  SteadyClock::time_point frameStart, bool shouldUpdateHysteresis)
{
  if (!statusPublisher_ || !statusPublisher_->is_activated()) {
    return;
  }
  const auto now = SteadyClock::now();
  const double nowSeconds = std::chrono::duration<double>(now.time_since_epoch()).count();
  const auto toSeconds = [](const std::optional<SteadyClock::time_point> & time) {
      return time ? std::optional<double>(
        std::chrono::duration<double>(time->time_since_epoch()).count()) : std::nullopt;
    };
  lightnav_msgs::msg::ObstacleStatus status;
  std::vector<std::uint8_t> occupiedCells;
  const auto collect = [&](const char * name, const std::string & topic, const SensorState & state,
      double timeoutSeconds, bool isRequired) {
      if (topic.empty()) {
        return;
      }
      const auto staleSources = findStaleSources(
        name, state.sensorFrame, toSeconds(state.lastUpdate), state.hasLastTransformFailed,
        nowSeconds, timeoutSeconds);
      if (!isRequired) {
        // An optional input never makes the status stale and adds nothing to the grid while unavailable.
        reportOptionalScanAvailability(staleSources);
        if (staleSources.empty()) {
          occupiedCells = combineOccupiedCells(occupiedCells, state.occupiedCells);
        }
        return;
      }
      status.stale_sources.insert(
        status.stale_sources.end(), staleSources.begin(), staleSources.end());
      if (staleSources.empty()) {
        occupiedCells = combineOccupiedCells(occupiedCells, state.occupiedCells);
      }
    };
  collect("points", pointsTopic_, pointsState_, pointsTimeoutSeconds_, true);
  collect("scan", scanTopic_, scanState_, scanTimeoutSeconds_, isScanRequired_);
  if ((!pointsTopic_.empty() && pointsState_.memoryTfStale) ||
    (!scanTopic_.empty() && isScanRequired_ && scanState_.memoryTfStale) || !poseUpdate_ || secondsSince(*poseUpdate_, now) > tfMaxAgeSeconds_) {
    status.stale_sources.push_back("tf:" + memoryFrame_);
  }
  if (memoryReset_ && secondsSince(*memoryReset_, now) < memoryResetReportSeconds_) {
    status.stale_sources.push_back("obstacle_memory_reset");
  }
  status.is_input_stale = !status.stale_sources.empty();
  status.header.stamp = get_clock()->now();
  status.header.frame_id = baseFrame_;
  status.nearest_distance_m = std::numeric_limits<float>::infinity();

  if (!status.is_input_stale && worldFromBase_) {
    occupiedCells = combineOccupiedCells(occupiedCells, memory_->cells(*worldFromBase_, nowSeconds));
    const auto summary = summarizeOccupiedCells(occupiedCells, geometry_, parameters_);
    if (shouldUpdateHysteresis) {
      stopHysteresis_->update(summary.stopZoneCellCount, nowSeconds);
      slowHysteresis_->update(summary.slowZoneCellCount, nowSeconds);
    }
    status.stop_zone_cell_count = summary.stopZoneCellCount;
    status.slow_zone_cell_count = summary.slowZoneCellCount;
    status.nearest_distance_m = summary.nearestDistanceMeters;
    auto gridMessage = buildOccupancyGridMessage(summary.inflatedCells, geometry_, baseFrame_);
    gridMessage.header.stamp = status.header.stamp;
    gridPublisher_->publish(gridMessage);
  }
  // While an input is stale no grid is published, so the controller's grid timeout fires.
  status.is_stop_zone_occupied = stopHysteresis_->isOccupied();
  status.is_slow_zone_occupied = slowHysteresis_->isOccupied();
  status.processing_time_ms =
    std::chrono::duration<float, std::milli>(SteadyClock::now() - frameStart).count();
  statusPublisher_->publish(status);
  lastPublish_ = now;
}

}  // namespace lightnav
