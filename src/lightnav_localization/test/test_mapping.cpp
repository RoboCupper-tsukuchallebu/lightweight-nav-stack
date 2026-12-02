#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <limits>
#include <map>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "lightnav_localization/localizer.hpp"
#include "lightnav_localization/map_builder.hpp"
#include "lightnav_localization/map_metadata.hpp"
#include "lightnav_localization/map_save.hpp"
#include "lightnav_localization/mapping_initialization.hpp"
#include "lightnav_localization/pcd_io.hpp"
#include "synthetic_world.hpp"

using namespace lightnav_localization;
using namespace lightnav_localization::testing;

namespace {

constexpr double kDt = 0.02;
constexpr double kScanDuration = 0.1;
constexpr double kSpeed = 0.6;
// Batch trajectory error limits for GPS sigma 1.0 m (Issue #43 D4: K 0.4 m from the pixi
// measurement 0.366 m and K2 1.0 m from 0.848 m; the apt/Docker build measures 0.410 m and 0.847 m, so K is 0.45 m).
constexpr double kSigma1KMaximumErrorM = 0.45;
constexpr double kSigma1K2MaximumErrorM = 1.0;
constexpr double kTurnRate = 0.4;
constexpr double kMetersPerDegreeLatitude = 110959.00067472785;
constexpr double kMetersPerDegreeLongitude = 90163.68782156157;
const GpsOrigin kOrigin{36.0, 140.0, 0.0};

struct Course {
  std::vector<double> leg_lengths_m;
  std::vector<double> turn_signs;

  double leg_duration_sec(std::size_t leg) const { return leg_lengths_m[leg] / kSpeed; }
  static double turn_duration_sec() { return (M_PI / 2) / kTurnRate; }
  double total_sec() const {
    double total = turn_duration_sec() * turn_signs.size();
    for (const double length : leg_lengths_m) total += length / kSpeed;
    return total;
  }
  std::vector<Eigen::Vector2d> centerline() const {
    std::vector<Eigen::Vector2d> points{{0, 0}};
    double heading = 0.0;
    for (std::size_t leg = 0; leg < leg_lengths_m.size(); ++leg) {
      points.push_back(points.back() +
                       leg_lengths_m[leg] * Eigen::Vector2d(std::cos(heading), std::sin(heading)));
      if (leg < turn_signs.size()) heading += turn_signs[leg] * M_PI / 2;
    }
    return points;
  }
  Eigen::Isometry3d truth_at(double time_sec) const {
    Eigen::Vector2d start(0, 0);
    double heading = 0.0;
    double remaining = time_sec;
    for (std::size_t leg = 0; leg < leg_lengths_m.size(); ++leg) {
      if (remaining <= leg_duration_sec(leg)) return arc_pose(remaining, start, heading, kSpeed, 0.0);
      remaining -= leg_duration_sec(leg);
      start += leg_lengths_m[leg] * Eigen::Vector2d(std::cos(heading), std::sin(heading));
      if (leg >= turn_signs.size()) break;
      if (remaining <= turn_duration_sec()) {
        return arc_pose(remaining, start, heading, 0.0, turn_signs[leg] * kTurnRate);
      }
      remaining -= turn_duration_sec();
      heading += turn_signs[leg] * M_PI / 2;
    }
    return arc_pose(0.0, start, heading, 0.0, 0.0);
  }
};

const Course kKCourse{{20.0, 20.0}, {1.0}};
const Course kSpecCourse{{70.0, 60.0, 70.0}, {1.0, -1.0}};
// 80 m: leaves room for a 60 s hole in the input (36 m); the corner is at 83 s, after the point (75 s)
// where the sub-map is inspected.
// Time after a gap at which the sub-map is inspected, while keyframes from before the fix would still
// be in it (later they roll out of the sub-map and the stacking is no longer visible).
constexpr double kSecondsToObserveAfterGap = 5.0;
const Course kGapCourse{{50.0, 30.0}, {1.0}};
const Course kLoopCourse{{40.0, 40.0, 40.0, 40.0}, {1.0, 1.0, 1.0, 1.0}};

GpsFix fix_at_enu(double east_m, double north_m) {
  GpsFix fix;
  fix.latitude_deg = kOrigin.latitude_deg + north_m / kMetersPerDegreeLatitude;
  fix.longitude_deg = kOrigin.longitude_deg + east_m / kMetersPerDegreeLongitude;
  fix.status = GpsFixStatus::kFix;
  fix.has_known_covariance = true;
  fix.known_std_m = 1.0;
  return fix;
}

struct CsvRow {
  double stamp_sec = 0.0;
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  double position_std_m = 0.0;
};

std::vector<CsvRow> read_trajectory(const std::string& file_path) {
  std::ifstream stream(file_path);
  if (!stream) throw std::runtime_error("cannot read " + file_path);
  std::string line;
  std::getline(stream, line);  // header
  std::vector<CsvRow> rows;
  while (std::getline(stream, line)) {
    if (line.empty()) continue;
    std::stringstream line_stream(line);
    std::array<double, 8> values{};
    std::string field;
    std::size_t field_index = 0;
    while (std::getline(line_stream, field, ',') && field_index < values.size()) {
      values[field_index++] = std::stod(field);
    }
    rows.push_back({values[0], values[1], values[2], values[3],
                    values[4], values[5], values[6], values[7]});
  }
  return rows;
}

struct MappingRun {
  std::vector<CsvRow> trajectory;
  PointList map_points;
  MapMetadata metadata;
  double online_max_error_m = 0.0;
  double online_dropout_max_error_m = 0.0;
  std::size_t accepted_gps_factors = 0;
  std::size_t gps_gate_rejections = 0;
  std::size_t gps_time_gap_rejections = 0;
  std::size_t outputs_after_failure = 0;
  std::size_t loop_closure_count = 0;
  std::string loop_closure_report;
  bool online_moved_after_failure = false;
  std::string last_error;
  bool is_saved = false;
  std::string save_error;
  std::vector<std::pair<double, Eigen::Isometry3d>> online_poses;
  // Sub-map keyframes a few seconds after the input gap (empty without a gap).
  std::vector<Eigen::Isometry3d> lidar_keyframe_poses_after_gap;
};

MappingRun run_mapping(const Course& course, bool has_pillars,
                       double gps_off_begin_sec, double gps_off_end_sec,
                       bool gps_enabled, double wheel_scale, double gps_noise_m,
                       const std::filesystem::path& output_directory,
                       double fail_optimization_at_sec = -1.0,
                       double wheel_gap_begin_sec = -1.0, double wheel_gap_end_sec = -1.0,
                       const MapSaveProgress& report_progress = {},
                       const std::function<void(LocalizerParameters&)>& adjust_parameters = {},
                       bool should_close_loops_on_save = true,
                       const std::function<void(Localizer&, MapOutputParameters&)>& before_save = {},
                       const std::function<void(Localizer&, const MapOutputParameters&)>& after_save = {}) {
  SyntheticWorld world(course.centerline(), true);
  if (has_pillars) {
    world.add_pillars(0.1, 0.5, 1.25, 1.5, true);
  }
  const auto truth_at = [&course, &world](double time_sec) {
    Eigen::Isometry3d pose = course.truth_at(time_sec);
    pose.translation().z() += world.floor_height(pose.translation().x());
    return pose;
  };

  LocalizerParameters parameters;
  parameters.mapping = true;
  parameters.keyframe_cloud_voxel_m = 0.25;
  // K2 observes the online error through the whole 100 m GPS outage: mapping mode does not apply
  // the 50 m / 60 s ODOM_ONLY limits (Issue #43 D5), so no override is needed here.
  if (adjust_parameters) adjust_parameters(parameters);
  Localizer localizer(parameters, PointList{}, std::optional<GpsOrigin>(kOrigin));

  Eigen::Isometry3d initial_pose = truth_at(0.0);
  localizer.initialize(initial_pose);

  std::mt19937 random_generator(31);
  std::normal_distribution<double> noise(0.0, 1.0);
  Eigen::Isometry3d odom = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d previous_truth = truth_at(0.0);
  MappingRun result;
  const int step_count = static_cast<int>(course.total_sec() / kDt);
  for (int step = 0; step <= step_count; ++step) {
    const double time_sec = step * kDt;
    const Eigen::Isometry3d truth = truth_at(time_sec);
    if (step > 0) {
      const Eigen::Isometry3d relative = previous_truth.inverse() * truth;
      const double distance = relative.translation().norm();
      Eigen::Isometry3d drifted = relative;
      drifted.translation() *= wheel_scale;
      drifted.translation().z() = 0.0;
      drifted.linear() =
          Eigen::AngleAxisd(std::atan2(relative.rotation()(1, 0), relative.rotation()(0, 0)) +
                                distance * (0.5 * M_PI / 180.0 / 10.0),
                            Eigen::Vector3d::UnitZ())
              .toRotationMatrix();
      odom = odom * drifted;
    }
    previous_truth = truth;
    // No wheel, scan or GPS input in the gap; the odometry keeps integrating (Issue #45).
    if (time_sec > wheel_gap_begin_sec && time_sec < wheel_gap_end_sec) continue;
    if (step > 0 && step % static_cast<int>(0.1 / kDt) == 0 && time_sec >= kScanDuration) {
      localizer.on_scan(time_sec,
                        world.synthesize_scan(truth_at, time_sec - kScanDuration, kScanDuration,
                                              true, 360, 8));
    }
    const bool is_gps_time = step % static_cast<int>(1.0 / kDt) == 13;
    const bool is_gps_off =
        !gps_enabled || (time_sec >= gps_off_begin_sec && time_sec <= gps_off_end_sec);
    if (is_gps_time && !is_gps_off) {
      GpsFix fix = fix_at_enu(truth.translation().x() + gps_noise_m * noise(random_generator),
                              truth.translation().y() + gps_noise_m * noise(random_generator));
      localizer.on_gps(time_sec, fix);
    }
    if (fail_optimization_at_sec >= 0.0 &&
        std::abs(time_sec - fail_optimization_at_sec) < kDt / 2) {
      localizer.inject_optimization_failure_for_test();
    }
    const auto output = localizer.on_wheel_odom(time_sec, odom);
    if (wheel_gap_end_sec >= 0.0 && time_sec >= wheel_gap_end_sec + kSecondsToObserveAfterGap &&
        result.lidar_keyframe_poses_after_gap.empty()) {
      result.lidar_keyframe_poses_after_gap = localizer.lidar_keyframe_poses_for_test();
    }
    if (output) {
      result.online_poses.push_back({time_sec, output->map_to_base});
      if (fail_optimization_at_sec >= 0.0 && time_sec > fail_optimization_at_sec + 1.0) {
        ++result.outputs_after_failure;
      }
      const double error =
          (output->map_to_base.translation() - truth.translation()).head<2>().norm();
      result.online_max_error_m = std::max(result.online_max_error_m, error);
      if (time_sec >= gps_off_begin_sec && time_sec <= gps_off_end_sec) {
        result.online_dropout_max_error_m =
            std::max(result.online_dropout_max_error_m, error);
      }
    }
  }

  MapOutputParameters output_parameters;
  output_parameters.map_output_dir = output_directory.string();
  output_parameters.map_voxel_size_m = 0.2;
  output_parameters.batch_max_iterations = 100;
  output_parameters.created = "2026-01-01T00:00:00Z";
  // Like ~/save_map of the node; the stop-time save passes false (a test asks for it with should_close_loops_on_save).
  output_parameters.should_close_loops = parameters.loop_closure.enabled && should_close_loops_on_save;
  if (before_save) before_save(localizer, output_parameters);
  MapOutputResult output_result;
  std::string error;
  result.is_saved = localizer.save_map(output_parameters, output_result, error, report_progress);
  result.save_error = error;
  if (after_save) after_save(localizer, output_parameters);
  result.loop_closure_count = output_result.loop_closure_count;
  result.loop_closure_report = output_result.loop_closure_report;
  // A test that cuts the save short passes a callback and checks is_saved itself.
  if (!report_progress) {
    EXPECT_TRUE(result.is_saved) << error;
  }
  result.accepted_gps_factors = localizer.accepted_gps_factor_count();
  result.gps_gate_rejections = localizer.gps_gate_rejection_count();
  result.gps_time_gap_rejections = localizer.gps_time_gap_rejection_count();
  result.last_error = localizer.last_error();
  if (fail_optimization_at_sec >= 0.0) {
    std::optional<Eigen::Isometry3d> at_failure;
    for (const auto& entry : result.online_poses) {
      if (entry.first >= fail_optimization_at_sec) {
        at_failure = entry.second;
        break;
      }
    }
    if (at_failure && !result.online_poses.empty()) {
      result.online_moved_after_failure =
          (result.online_poses.back().second.translation() - at_failure->translation())
              .head<2>()
              .norm() > 1.0;
    }
  }
  result.trajectory = read_trajectory((output_directory / "trajectory.csv").string());
  result.map_points = read_pcd((output_directory / "map.pcd").string());
  result.metadata = read_map_metadata((output_directory / "map.yaml").string());
  EXPECT_EQ(result.trajectory.size(), result.metadata.keyframe_count);
  return result;
}

struct ErrorSummary {
  double maximum = 0.0;
  double maximum_stamp_sec = 0.0;
  double first_quarter_maximum = 0.0;
  double middle_maximum = 0.0;
  double last_quarter_maximum = 0.0;
};

ErrorSummary summarize_trajectory_error(const Course& course,
                                        const std::vector<CsvRow>& trajectory) {
  ErrorSummary summary;
  const double total_sec = course.total_sec();
  for (const CsvRow& row : trajectory) {
    const Eigen::Vector3d truth = course.truth_at(row.stamp_sec).translation();
    const double error = Eigen::Vector2d(row.x - truth.x(), row.y - truth.y()).norm();
    if (error > summary.maximum) {
      summary.maximum = error;
      summary.maximum_stamp_sec = row.stamp_sec;
    }
    if (row.stamp_sec < 0.25 * total_sec) {
      summary.first_quarter_maximum = std::max(summary.first_quarter_maximum, error);
    } else if (row.stamp_sec > 0.75 * total_sec) {
      summary.last_quarter_maximum = std::max(summary.last_quarter_maximum, error);
    } else {
      summary.middle_maximum = std::max(summary.middle_maximum, error);
    }
  }
  return summary;
}

ErrorSummary summarize_error_in_window(const Course& course,
                                       const std::vector<CsvRow>& trajectory,
                                       double begin_sec, double end_sec) {
  ErrorSummary summary;
  for (const CsvRow& row : trajectory) {
    if (row.stamp_sec < begin_sec || row.stamp_sec > end_sec) continue;
    const Eigen::Vector3d truth = course.truth_at(row.stamp_sec).translation();
    const double error = Eigen::Vector2d(row.x - truth.x(), row.y - truth.y()).norm();
    if (error > summary.maximum) {
      summary.maximum = error;
      summary.maximum_stamp_sec = row.stamp_sec;
    }
  }
  return summary;
}

struct LocalizationRun {
  double max_error_m = 0.0;
  double max_yaw_error_deg = 0.0;
  double wheel_only_end_error_m = 0.0;
  int published_count = 0;
  bool published = false;
};

LocalizationRun run_localization(const Course& course, const PointList& map_points,
                                 bool has_pillars, double wheel_scale) {
  SyntheticWorld world(course.centerline(), true);
  if (has_pillars) world.add_pillars(0.1, 0.5, 1.25, 1.5, true);
  const auto truth_at = [&course, &world](double time_sec) {
    Eigen::Isometry3d pose = course.truth_at(time_sec);
    pose.translation().z() += world.floor_height(pose.translation().x());
    return pose;
  };
  LocalizerParameters parameters;
  Localizer localizer(parameters, map_points, std::optional<GpsOrigin>(kOrigin));
  localizer.initialize(truth_at(0.0));
  std::mt19937 random_generator(41);
  std::normal_distribution<double> noise(0.0, 1.0);
  Eigen::Isometry3d odom = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d wheel_only = truth_at(0.0);
  Eigen::Isometry3d previous_truth = truth_at(0.0);
  LocalizationRun result;
  const int step_count = static_cast<int>(course.total_sec() / kDt);
  for (int step = 0; step <= step_count; ++step) {
    const double time_sec = step * kDt;
    const Eigen::Isometry3d truth = truth_at(time_sec);
    if (step > 0) {
      const Eigen::Isometry3d relative = previous_truth.inverse() * truth;
      const double distance = relative.translation().norm();
      Eigen::Isometry3d drifted = relative;
      drifted.translation() *= wheel_scale;
      drifted.translation().z() = 0.0;
      drifted.linear() =
          Eigen::AngleAxisd(std::atan2(relative.rotation()(1, 0), relative.rotation()(0, 0)) +
                                distance * (0.5 * M_PI / 180.0 / 10.0),
                            Eigen::Vector3d::UnitZ())
              .toRotationMatrix();
      odom = odom * drifted;
      wheel_only = wheel_only * drifted;
    }
    previous_truth = truth;
    if (step > 0 && step % static_cast<int>(0.1 / kDt) == 0 && time_sec >= kScanDuration) {
      localizer.on_scan(time_sec,
                        world.synthesize_scan(truth_at, time_sec - kScanDuration, kScanDuration,
                                              true, 360, 8));
    }
    if (step % static_cast<int>(1.0 / kDt) == 13) {
      localizer.on_gps(time_sec,
                       fix_at_enu(truth.translation().x() + noise(random_generator),
                                  truth.translation().y() + noise(random_generator)));
    }
    const auto output = localizer.on_wheel_odom(time_sec, odom);
    if (output) {
      result.published = true;
      ++result.published_count;
      const double error =
          (output->map_to_base.translation() - truth.translation()).head<2>().norm();
      result.max_error_m = std::max(result.max_error_m, error);
      const Eigen::Matrix3d rotation_error =
          truth.rotation().transpose() * output->map_to_base.rotation();
      const double yaw_error =
          std::abs(std::atan2(rotation_error(1, 0), rotation_error(0, 0))) * 180.0 / M_PI;
      result.max_yaw_error_deg = std::max(result.max_yaw_error_deg, yaw_error);
    }
  }
  result.wheel_only_end_error_m =
      (wheel_only.translation() - truth_at(course.total_sec()).translation()).head<2>().norm();
  return result;
}

std::string unique_directory(const std::string& name) {
  const auto unique =
      std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
  const std::filesystem::path path =
      std::filesystem::temp_directory_path() / ("lightnav_mapping_" + name + "_" + unique);
  std::filesystem::create_directories(path);
  return path.string();
}

// Largest gap between clusters of wall points near the loop start (the double-wall seam).
double start_cap_double_wall_gap(const PointList& map_points) {
  std::vector<double> x_values;
  for (const Eigen::Vector3f& point : map_points) {
    if (std::abs(point.y()) < 1.2F && std::abs(point.x()) < 3.0F && point.z() > 0.3F &&
        point.z() < 2.5F) {
      x_values.push_back(point.x());
    }
  }
  if (x_values.size() < 4) return std::numeric_limits<double>::quiet_NaN();
  std::sort(x_values.begin(), x_values.end());
  double largest_gap = 0.0;
  double left_mean = x_values.front();
  double right_sum = 0.0;
  std::size_t right_count = 0;
  for (std::size_t index = 1; index < x_values.size(); ++index) {
    if (x_values[index] - x_values[index - 1] > 0.15) {
      left_mean = x_values[index - 1];
      right_sum = x_values[index];
      right_count = 1;
      for (std::size_t next = index + 1; next < x_values.size(); ++next) {
        if (x_values[next] - x_values[next - 1] > 0.15) break;
        right_sum += x_values[next];
        ++right_count;
      }
      largest_gap = std::max(largest_gap, right_sum / right_count - left_mean);
      break;
    }
  }
  return largest_gap;
}

// Share of the wall-height points on the first straight leg of kGapCourse (corridor walls at
// y = +-2 m) that lie more than 0.5 m outside a wall: a map smeared by a wrong keyframe pose has them.
double straight_leg_points_outside_walls_ratio(const PointList& map_points) {
  std::size_t wall_height_count = 0;
  std::size_t outside_count = 0;
  for (const Eigen::Vector3f& point : map_points) {
    const bool is_wall_height = point.z() > 0.3F && point.z() < 2.5F;
    if (point.x() < 3.0F || point.x() > 45.0F || !is_wall_height) continue;
    ++wall_height_count;
    if (std::abs(point.y()) > 2.5F) ++outside_count;
  }
  return wall_height_count == 0 ? 1.0 : static_cast<double>(outside_count) / wall_height_count;
}

}  // namespace

TEST(MapBuilder, K_ClasSigma0p2_ShortCourse) {
  const std::string output_directory = unique_directory("k_clas");
  const MappingRun mapping =
      run_mapping(kKCourse, true, -1.0, -1.0, true, 1.01, 0.2, output_directory);
  const ErrorSummary summary = summarize_trajectory_error(kKCourse, mapping.trajectory);
  const LocalizationRun localization =
      run_localization(kKCourse, mapping.map_points, true, 1.01);
  std::printf(
      "[ K_CLAS ] keyframes=%zu map_points=%zu trajectory_errors_max=%.6f "
      "localization_max_error=%.6f localization_max_yaw_deg=%.6f\n",
      mapping.trajectory.size(), mapping.map_points.size(), summary.maximum,
      localization.max_error_m, localization.max_yaw_error_deg);
  EXPECT_GT(mapping.trajectory.size(), 10U);
  EXPECT_GT(mapping.map_points.size(), 100U);
  EXPECT_TRUE(mapping.metadata.batch_optimized);
  EXPECT_LT(summary.maximum, 0.2);
  EXPECT_TRUE(localization.published);
  EXPECT_LT(localization.max_error_m, 0.2);
  std::error_code error;
  std::filesystem::remove_all(output_directory, error);
}

TEST(MapBuilder, K2_ClasSigma0p1_SpecCourse) {
  const std::string dropout_directory = unique_directory("k2_clas");
  const double gps_off_begin_sec = 50.0 / kSpeed;
  const double gps_off_end_sec = 150.0 / kSpeed;
  const MappingRun mapping = run_mapping(kSpecCourse, false, gps_off_begin_sec, gps_off_end_sec,
                                         true, 1.01, 0.1, dropout_directory);
  const ErrorSummary summary = summarize_trajectory_error(kSpecCourse, mapping.trajectory);
  const ErrorSummary before_dropout =
      summarize_error_in_window(kSpecCourse, mapping.trajectory, 0.0, gps_off_begin_sec);
  const ErrorSummary in_dropout = summarize_error_in_window(
      kSpecCourse, mapping.trajectory, gps_off_begin_sec, gps_off_end_sec);
  const ErrorSummary after_dropout = summarize_error_in_window(
      kSpecCourse, mapping.trajectory, gps_off_end_sec, 1e9);
  std::printf(
      "[ K2_CLAS ] keyframes=%zu map_points=%zu online_max_error=%.6f "
      "online_dropout_max_error=%.6f batch_max_error=%.6f batch_max_stamp=%.3f "
      "batch_before_dropout=%.6f batch_in_dropout=%.6f batch_after_dropout=%.6f\n",
      mapping.trajectory.size(), mapping.map_points.size(), mapping.online_max_error_m,
      mapping.online_dropout_max_error_m, summary.maximum, summary.maximum_stamp_sec,
      before_dropout.maximum, in_dropout.maximum, after_dropout.maximum);
  EXPECT_GT(mapping.online_dropout_max_error_m, 0.5);
  EXPECT_LT(summary.maximum, 0.2);
  std::error_code dropout_error;
  std::filesystem::remove_all(dropout_directory, dropout_error);

  const std::string seam_directory = unique_directory("k2_seam");
  const MappingRun loop =
      run_mapping(kLoopCourse, false, 80.0 / kSpeed, 1e9, true, 1.01, 1.0, seam_directory);
  ASSERT_GE(loop.trajectory.size(), 2U);
  const CsvRow& first = loop.trajectory.front();
  const CsvRow& last = loop.trajectory.back();
  const double seam_pose_gap =
      Eigen::Vector2d(last.x - first.x, last.y - first.y).norm();
  const double double_wall_gap_m = start_cap_double_wall_gap(loop.map_points);
  std::printf("[ K2_SEAM ] keyframes=%zu seam_pose_gap_m=%.6f double_wall_gap_m=%.6f\n",
              loop.trajectory.size(), seam_pose_gap, double_wall_gap_m);
  EXPECT_GT(loop.trajectory.size(), 10U);
  std::error_code seam_error;
  std::filesystem::remove_all(seam_directory, seam_error);
}

TEST(MapBuilder, K_SpecCourseSigma1p0) {
  const std::string output_directory = unique_directory("k_spec");
  const MappingRun mapping =
      run_mapping(kSpecCourse, true, -1.0, -1.0, true, 1.01, 1.0, output_directory);
  const ErrorSummary summary = summarize_trajectory_error(kSpecCourse, mapping.trajectory);
  const LocalizationRun localization =
      run_localization(kSpecCourse, mapping.map_points, true, 1.01);
  std::printf(
      "[ K_SPEC ] keyframes=%zu map_points=%zu trajectory_errors_max=%.6f "
      "trajectory_max_stamp=%.3f first_quarter=%.6f middle=%.6f last_quarter=%.6f "
      "localization_max_error=%.6f localization_max_yaw_deg=%.6f "
      "wheel_only_end_error=%.6f published=%d\n",
      mapping.trajectory.size(), mapping.map_points.size(), summary.maximum,
      summary.maximum_stamp_sec, summary.first_quarter_maximum, summary.middle_maximum,
      summary.last_quarter_maximum, localization.max_error_m,
      localization.max_yaw_error_deg, localization.wheel_only_end_error_m,
      localization.published_count);
  EXPECT_LT(summary.maximum, kSigma1KMaximumErrorM);
  std::error_code error;
  std::filesystem::remove_all(output_directory, error);
}

TEST(MapBuilder, K2_SpecCourseSigma1p0) {
  const std::string output_directory = unique_directory("k2_spec");
  const double gps_off_begin_sec = 50.0 / kSpeed;
  const double gps_off_end_sec = 150.0 / kSpeed;
  const MappingRun mapping = run_mapping(kSpecCourse, false, gps_off_begin_sec, gps_off_end_sec,
                                         true, 1.01, 1.0, output_directory);
  const ErrorSummary summary = summarize_trajectory_error(kSpecCourse, mapping.trajectory);
  const ErrorSummary before_dropout =
      summarize_error_in_window(kSpecCourse, mapping.trajectory, 0.0, gps_off_begin_sec);
  const ErrorSummary in_dropout = summarize_error_in_window(
      kSpecCourse, mapping.trajectory, gps_off_begin_sec, gps_off_end_sec);
  const ErrorSummary after_dropout = summarize_error_in_window(
      kSpecCourse, mapping.trajectory, gps_off_end_sec, 1e9);
  std::printf(
      "[ K2_SPEC ] keyframes=%zu map_points=%zu online_max_error=%.6f "
      "online_dropout_max_error=%.6f batch_max_error=%.6f batch_max_stamp=%.3f "
      "batch_before_dropout=%.6f batch_in_dropout=%.6f batch_after_dropout=%.6f\n",
      mapping.trajectory.size(), mapping.map_points.size(), mapping.online_max_error_m,
      mapping.online_dropout_max_error_m, summary.maximum, summary.maximum_stamp_sec,
      before_dropout.maximum, in_dropout.maximum, after_dropout.maximum);
  EXPECT_LT(summary.maximum, kSigma1K2MaximumErrorM);
  std::error_code error;
  std::filesystem::remove_all(output_directory, error);
}

// Issue #45: a wheel-odometry gap (60 s) longer than the 30 s window must neither keep an unknown-node
// error nor smear the map: mapping continues after the gap and the sub-map keyframes are not stacked on one pose.
TEST(MapBuilder, MappingContinuesAfterWheelGapLongerThanTheWindow) {
  constexpr double kGapBeginSec = 10.0;
  constexpr double kGapEndSec = 70.0;
  const std::string output_directory = unique_directory("wheel_gap");
  const MappingRun mapping = run_mapping(kGapCourse, false, -1.0, -1.0, true, 1.01, 0.2,
                                         output_directory, -1.0, kGapBeginSec, kGapEndSec);
  EXPECT_EQ(mapping.last_error.find("unknown node"), std::string::npos) << mapping.last_error;
  EXPECT_TRUE(mapping.last_error.empty()) << mapping.last_error;
  std::size_t keyframes_after_gap = 0;
  for (const CsvRow& row : mapping.trajectory) {
    if (row.stamp_sec > kGapEndSec) ++keyframes_after_gap;
  }
  EXPECT_GE(keyframes_after_gap, 30u);  // about 1 keyframe/s for the 63 s after the gap
  const ErrorSummary after_gap = summarize_error_in_window(
      kGapCourse, mapping.trajectory, kGapEndSec, kGapCourse.total_sec());
  const double outside_ratio = straight_leg_points_outside_walls_ratio(mapping.map_points);
  std::printf("[ GAP ] keyframes_after_gap=%zu error_after_gap_m=%.3f points_outside_walls=%.4f\n",
              keyframes_after_gap, after_gap.maximum, outside_ratio);
  EXPECT_LT(after_gap.maximum, 0.5);
  EXPECT_LT(outside_ratio, 0.01);
  // The GPS and the match gate keep a stacked keyframe out of the saved map, so the map check above
  // alone would also pass without the fix; the sub-map keyframe poses just after the gap show the stacking.
  ASSERT_GE(mapping.lidar_keyframe_poses_after_gap.size(), 3u);
  for (std::size_t index = 1; index < mapping.lidar_keyframe_poses_after_gap.size(); ++index) {
    const double spacing_m = (mapping.lidar_keyframe_poses_after_gap[index].translation() -
                              mapping.lidar_keyframe_poses_after_gap[index - 1].translation()).norm();
    EXPECT_GT(spacing_m, 0.3) << "sub-map keyframe " << index << " is stacked on its predecessor";
  }
}

TEST(MapBuilder, MappingSaveSurvivesOptimizationFailure) {
  const std::string baseline_directory = unique_directory("recovery_baseline");
  const MappingRun baseline =
      run_mapping(kKCourse, true, -1.0, -1.0, true, 1.01, 0.2, baseline_directory);
  const double baseline_error =
      summarize_trajectory_error(kKCourse, baseline.trajectory).maximum;

  const std::string output_directory = unique_directory("recovery");
  const MappingRun mapping =
      run_mapping(kKCourse, true, -1.0, -1.0, true, 1.01, 0.2, output_directory, 20.0);
  const ErrorSummary summary = summarize_trajectory_error(kKCourse, mapping.trajectory);
  std::printf("[ MAPPING_RECOVERY ] keyframes=%zu first_stamp=%.3f last_stamp=%.3f "
              "trajectory_errors_max=%.6f baseline_max=%.6f outputs_after_failure=%zu "
              "online_moved_after_failure=%d last_error=%s\n",
              mapping.trajectory.size(),
              mapping.trajectory.empty() ? 0.0 : mapping.trajectory.front().stamp_sec,
              mapping.trajectory.empty() ? 0.0 : mapping.trajectory.back().stamp_sec,
              summary.maximum, baseline_error, mapping.outputs_after_failure,
              mapping.online_moved_after_failure ? 1 : 0, mapping.last_error.c_str());
  ASSERT_GT(mapping.trajectory.size(), 10U);
  EXPECT_LT(mapping.trajectory.front().stamp_sec, 20.0);
  EXPECT_GT(mapping.trajectory.back().stamp_sec, 20.0);
  EXPECT_TRUE(mapping.metadata.batch_optimized);
  EXPECT_GT(mapping.outputs_after_failure, 20U);
  EXPECT_TRUE(mapping.online_moved_after_failure);
  EXPECT_EQ(mapping.last_error.find("restart also failed"), std::string::npos)
      << mapping.last_error;
  EXPECT_LT(summary.maximum, 0.2);
  EXPECT_LT(summary.maximum, baseline_error + 0.05);
  std::error_code error;
  std::filesystem::remove_all(output_directory, error);
  std::filesystem::remove_all(baseline_directory, error);
}

// Issue #127 PR1: keyframes.bin of a real mapping run whose optimization failed once (the pose graph window
// restarted at 20 s) pairs with trajectory.csv by stamp, node index by node index. The row number of
// trajectory.csv is not the node index of the keyframe after the restart.
TEST(MapBuilder, SavedKeyframesPairWithTheTrajectoryByStampAfterAWindowRestart) {
  const std::filesystem::path output_directory = unique_directory("keyframes_pairing");
  const MappingRun mapping = run_mapping(
      kKCourse, true, -1.0, -1.0, true, 1.01, 0.2, output_directory, 20.0, -1.0, -1.0, {}, {}, true,
      [](Localizer&, MapOutputParameters& parameters) { parameters.should_write_keyframe_clouds = true; });
  ASSERT_TRUE(mapping.is_saved) << mapping.save_error;
  const std::vector<KeyframeCloud> keyframes = read_keyframe_clouds((output_directory / "keyframes.bin").string());
  const std::vector<TrajectoryPoint> rows = read_trajectory_csv((output_directory / "trajectory.csv").string());
  ASSERT_GT(keyframes.size(), 10U);

  const TrajectoryMatch match = match_trajectory_to_keyframes(keyframes, rows);

  EXPECT_TRUE(match.is_complete()) << describe_trajectory_mismatch(match);
  ASSERT_EQ(match.trajectory.size(), keyframes.size());
  int keyframes_numbered_differently_by_row = 0;
  for (std::size_t position = 0; position < keyframes.size(); ++position) {
    EXPECT_EQ(match.trajectory[position].node_index, keyframes[position].node_index);
    if (rows[position].node_index != keyframes[position].node_index) ++keyframes_numbered_differently_by_row;
  }
  // The restart really happened: the node index skips a number, so the row numbers drift from it.
  EXPECT_GT(keyframes_numbered_differently_by_row, 0);
  std::printf("[ KEYFRAMES ] keyframes=%zu rows=%zu last_node_index=%d numbered_differently_by_row=%d\n",
              keyframes.size(), rows.size(), keyframes.back().node_index, keyframes_numbered_differently_by_row);
  std::error_code error;
  std::filesystem::remove_all(output_directory, error);
}

// The stop-time save of the 2026-11-25 drive took 100 s against a 45 s limit and left no map at all.
// save_map now writes a complete map three times, so whatever stage was reached is on disk.
TEST(MapBuilder, SaveMapWritesThePreliminaryThenTheOptimizedThenTheFinalMap) {
  const std::string output_directory = unique_directory("staged_save");
  std::vector<std::string> stage_lines;
  const MappingRun mapping =
      run_mapping(kKCourse, true, -1.0, -1.0, true, 1.01, 0.2, output_directory, -1.0, -1.0, -1.0,
                  [&stage_lines](const std::string& line) { stage_lines.push_back(line); });

  EXPECT_TRUE(mapping.is_saved) << mapping.save_error;
  ASSERT_EQ(stage_lines.size(), 3U);
  EXPECT_EQ(stage_lines[0].rfind("preliminary", 0), 0U) << stage_lines[0];
  EXPECT_EQ(stage_lines[1].rfind("optimized", 0), 0U) << stage_lines[1];
  EXPECT_EQ(stage_lines[2].rfind("final", 0), 0U) << stage_lines[2];
  EXPECT_TRUE(mapping.metadata.batch_optimized);
  ASSERT_GT(mapping.trajectory.size(), 10U);
  for (const CsvRow& row : mapping.trajectory) {
    EXPECT_TRUE(std::isfinite(row.position_std_m)) << "stamp " << row.stamp_sec;
  }
  std::error_code error;
  std::filesystem::remove_all(output_directory, error);
}

// Throwing from the progress callback stands in for the process being killed right after a stage.
MapSaveProgress cut_short_after_stage(int stage_count, int& stages_seen) {
  return [stage_count, &stages_seen](const std::string& /*line*/) {
    if (++stages_seen >= stage_count) throw std::runtime_error("cut short");
  };
}

TEST(MapBuilder, SaveCutShortAfterTheFirstStageLeavesTheWholeDriveAsAPreliminaryMap) {
  const std::string output_directory = unique_directory("staged_save_cut_1");
  int stages_seen = 0;
  const MappingRun mapping =
      run_mapping(kKCourse, true, -1.0, -1.0, true, 1.01, 0.2, output_directory, -1.0, -1.0, -1.0,
                  cut_short_after_stage(1, stages_seen));

  EXPECT_FALSE(mapping.is_saved);
  EXPECT_EQ(stages_seen, 1);
  EXPECT_FALSE(mapping.metadata.batch_optimized);
  EXPECT_FALSE(mapping.map_points.empty());
  ASSERT_GT(mapping.trajectory.size(), 10U);
  EXPECT_GT(mapping.trajectory.back().stamp_sec, 0.9 * kKCourse.total_sec());
  for (const CsvRow& row : mapping.trajectory) {
    EXPECT_TRUE(std::isnan(row.position_std_m)) << "stamp " << row.stamp_sec;
  }
  std::error_code error;
  std::filesystem::remove_all(output_directory, error);
}

TEST(MapBuilder, SaveCutShortAfterTheSecondStageLeavesTheOptimizedMapWithoutStandardDeviations) {
  const std::string output_directory = unique_directory("staged_save_cut_2");
  int stages_seen = 0;
  const MappingRun mapping =
      run_mapping(kKCourse, true, -1.0, -1.0, true, 1.01, 0.2, output_directory, -1.0, -1.0, -1.0,
                  cut_short_after_stage(2, stages_seen));

  EXPECT_FALSE(mapping.is_saved);
  EXPECT_EQ(stages_seen, 2);
  EXPECT_TRUE(mapping.metadata.batch_optimized);
  ASSERT_GT(mapping.trajectory.size(), 10U);
  EXPECT_LT(summarize_trajectory_error(kKCourse, mapping.trajectory).maximum, 0.45);
  for (const CsvRow& row : mapping.trajectory) {
    EXPECT_TRUE(std::isnan(row.position_std_m)) << "stamp " << row.stamp_sec;
  }
  std::error_code error;
  std::filesystem::remove_all(output_directory, error);
}

// Distance between the first and the last pose of the saved trajectory.
double seam_gap_m(const MappingRun& mapping) {
  const CsvRow& first = mapping.trajectory.front();
  const CsvRow& last = mapping.trajectory.back();
  return Eigen::Vector2d(last.x - first.x, last.y - first.y).norm();
}

// kLoopCourse is a square of four identical corridors: every corner looks like the other three. The first
// version of the appearance candidates joined two of them (a 56 m "correction") and turned a lap that
// closed within 0.33 m into one that missed by 14 m. Candidates that would move the estimate implausibly
// far are no longer tried, so turning loop closing on must leave this map as good as it was.
TEST(MapBuilder, LoopClosureDoesNotJoinLookalikeCornersOfASymmetricLap) {
  const std::string open_directory = unique_directory("lap_open");
  const MappingRun open_lap = run_mapping(kLoopCourse, false, -1.0, -1.0, false, 1.03, 1.0, open_directory);
  const std::string closed_directory = unique_directory("lap_closed");
  const MappingRun closed_lap =
      run_mapping(kLoopCourse, false, -1.0, -1.0, false, 1.03, 1.0, closed_directory, -1.0, -1.0, -1.0, {},
                  [](LocalizerParameters& parameters) {
                    parameters.loop_closure.enabled = true;
                    parameters.loop_closure.search.maximum_range_m = 15.0;
                    // The bare synthetic corridor scores lower than a real scene (see test_loop_closure.cpp).
                    parameters.loop_closure.search.peaks.score_min = 0.45;
                    parameters.loop_closure.search.peaks.margin_min = 0.1;
                  });
  ASSERT_GE(open_lap.trajectory.size(), 2U);
  ASSERT_GE(closed_lap.trajectory.size(), 2U);
  std::printf("[ LAP_CLOSURE ] open_gap_m=%.3f closed_gap_m=%.3f closures=%zu report=%s\n",
              seam_gap_m(open_lap), seam_gap_m(closed_lap), closed_lap.loop_closure_count,
              closed_lap.loop_closure_report.c_str());

  EXPECT_TRUE(closed_lap.is_saved) << closed_lap.save_error;
  // An explicit save with loop_closure.enabled runs the detection (the lap is symmetric, so it may join nothing).
  EXPECT_FALSE(closed_lap.loop_closure_report.empty());
  EXPECT_NE(closed_lap.loop_closure_report.find("implausible"), std::string::npos)
      << closed_lap.loop_closure_report;
  EXPECT_LT(seam_gap_m(closed_lap), seam_gap_m(open_lap) + 0.05);
  EXPECT_LT(summarize_trajectory_error(kLoopCourse, closed_lap.trajectory).maximum,
            summarize_trajectory_error(kLoopCourse, open_lap.trajectory).maximum + 0.05);
  EXPECT_TRUE(closed_lap.metadata.batch_optimized);
  std::error_code error;
  std::filesystem::remove_all(open_directory, error);
  std::filesystem::remove_all(closed_directory, error);
}

// The stop-time save (deactivate / shutdown) must not close loops even when loop_closure_enabled is true:
// only an explicit ~/save_map does. Same lap as above, saved the way the node saves on stop.
TEST(MapBuilder, StopTimeSaveDoesNotCloseLoopsEvenWhenEnabled) {
  const auto enable_loop_closure = [](LocalizerParameters& parameters) {
    parameters.loop_closure.enabled = true;
    parameters.loop_closure.search.maximum_range_m = 15.0;
    parameters.loop_closure.search.peaks.score_min = 0.45;
    parameters.loop_closure.search.peaks.margin_min = 0.1;
  };
  const std::string stop_directory = unique_directory("lap_stop_save");
  const MappingRun stop_save = run_mapping(kLoopCourse, false, -1.0, -1.0, false, 1.03, 1.0, stop_directory,
                                           -1.0, -1.0, -1.0, {}, enable_loop_closure, false);
  ASSERT_TRUE(stop_save.is_saved) << stop_save.save_error;
  EXPECT_EQ(stop_save.loop_closure_count, 0U);
  EXPECT_TRUE(stop_save.loop_closure_report.empty()) << stop_save.loop_closure_report;
  EXPECT_TRUE(stop_save.metadata.batch_optimized);
  EXPECT_EQ(stop_save.metadata.save_stage, MapSaveStage::kFinal);
  EXPECT_FALSE(stop_save.metadata.loop_closure_count.has_value());
  std::error_code error;
  std::filesystem::remove_all(stop_directory, error);
}

// ---- loop closing failures and repeated saves, with a stand-in for the loop closing (the synthetic courses
// have no real closure to find). The stand-in adds one loop closure factor between the first and the last
// keyframe, at the relative pose they already have, so it does not move anything.
bool add_one_loop_closure(PoseGraph& graph, const std::vector<KeyframeCloud>& keyframes,
                          std::vector<LoopClosure>& closures, std::string& report) {
  std::map<int, Eigen::Isometry3d> pose_of_node;
  for (const BatchPose& pose : graph.batch_poses()) pose_of_node[pose.index] = pose.map_to_base;
  const int first_node = keyframes.front().node_index;
  const int last_node = keyframes.back().node_index;
  LoopClosure closure;
  closure.target_node_index = first_node;
  closure.query_node_index = last_node;
  closure.target_to_query = pose_of_node.at(first_node).inverse() * pose_of_node.at(last_node);
  graph.add_loop_closure_factor(first_node, last_node, closure.target_to_query, 0.1, 0.01);
  closures.push_back(closure);
  report += "stand-in: 1 accepted; ";
  return true;
}

Localizer::LoopClosingFunction stand_in_loop_closing(bool should_fail_after_adding) {
  return [should_fail_after_adding](PoseGraph& graph, const std::vector<KeyframeCloud>& keyframes,
                                    const LoopClosureParameters&, int, std::vector<LoopClosure>& closures,
                                    std::string& report, std::string& error) {
    add_one_loop_closure(graph, keyframes, closures, report);
    if (!should_fail_after_adding) return true;
    error = "loop closure detection failed: injected";
    return false;
  };
}

std::string read_whole_file(const std::filesystem::path& file_path) {
  std::ifstream stream(file_path, std::ios::binary);
  return std::string(std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>());
}

std::string read_map_files_as_text(const std::string& directory) {
  return read_whole_file(std::filesystem::path(directory) / "map.pcd") +
         read_whole_file(std::filesystem::path(directory) / "trajectory.csv") +
         read_whole_file(std::filesystem::path(directory) / "map.yaml");
}

// A save that was not cut short must not be judged by run_mapping's EXPECT_TRUE(is_saved): the tests below
// check is_saved themselves and so pass a progress callback.
const MapSaveProgress kIgnoreProgress = [](const std::string&) {};

TEST(MapBuilder, SaveMapWithLoopClosingWritesTheFinalMapWithTheClosureCount) {
  const std::string directory = unique_directory("save_with_loops");
  std::size_t factor_count = 0;
  const MappingRun mapping = run_mapping(
      kKCourse, true, -1.0, -1.0, true, 1.01, 0.2, directory, -1.0, -1.0, -1.0, kIgnoreProgress, {}, true,
      [](Localizer& localizer, MapOutputParameters& parameters) {
        localizer.set_loop_closing_for_test(stand_in_loop_closing(false));
        parameters.should_close_loops = true;
      },
      [&factor_count](Localizer& localizer, const MapOutputParameters&) {
        factor_count = localizer.loop_closure_factor_count_for_test();
      });
  EXPECT_TRUE(mapping.is_saved) << mapping.save_error;
  EXPECT_EQ(mapping.metadata.save_stage, MapSaveStage::kFinal);
  ASSERT_TRUE(mapping.metadata.loop_closure_count.has_value());
  EXPECT_EQ(*mapping.metadata.loop_closure_count, 1);
  EXPECT_EQ(mapping.loop_closure_count, 1U);
  EXPECT_EQ(factor_count, 1U);
  std::error_code error;
  std::filesystem::remove_all(directory, error);
}

TEST(MapBuilder, FailedLoopClosingKeepsTheOptimizedMapAndRemovesTheFactorsAgain) {
  const std::string directory = unique_directory("loop_failure");
  std::size_t factor_count_after_failure = 99;
  const MappingRun mapping = run_mapping(
      kKCourse, true, -1.0, -1.0, true, 1.01, 0.2, directory, -1.0, -1.0, -1.0, kIgnoreProgress, {}, true,
      [](Localizer& localizer, MapOutputParameters& parameters) {
        localizer.set_loop_closing_for_test(stand_in_loop_closing(true));
        parameters.should_close_loops = true;
      },
      [&factor_count_after_failure](Localizer& localizer, const MapOutputParameters&) {
        factor_count_after_failure = localizer.loop_closure_factor_count_for_test();
      });
  EXPECT_FALSE(mapping.is_saved);
  EXPECT_NE(mapping.save_error.find("loop closure"), std::string::npos) << mapping.save_error;
  EXPECT_EQ(mapping.metadata.save_stage, MapSaveStage::kOptimized);
  EXPECT_FALSE(mapping.metadata.loop_closure_count.has_value());
  EXPECT_EQ(factor_count_after_failure, 0U);
  std::error_code error;
  std::filesystem::remove_all(directory, error);
}

TEST(MapBuilder, StopTimeSaveAfterAFailedLoopClosingWritesTheFinalMapWithoutLoops) {
  const std::string directory = unique_directory("loop_failure_then_stop");
  std::size_t factor_count = 99;
  const MappingRun mapping = run_mapping(
      kKCourse, true, -1.0, -1.0, true, 1.01, 0.2, directory, -1.0, -1.0, -1.0, kIgnoreProgress, {}, true,
      [](Localizer& localizer, MapOutputParameters& parameters) {
        localizer.set_loop_closing_for_test(stand_in_loop_closing(true));
        parameters.should_close_loops = true;
      },
      [&factor_count](Localizer& localizer, const MapOutputParameters& first_parameters) {
        MapOutputParameters stop_parameters = first_parameters;
        stop_parameters.should_close_loops = false;
        MapOutputResult stop_result;
        std::string stop_error;
        EXPECT_TRUE(localizer.save_map(stop_parameters, stop_result, stop_error)) << stop_error;
        factor_count = localizer.loop_closure_factor_count_for_test();
      });
  EXPECT_FALSE(mapping.is_saved);
  EXPECT_EQ(mapping.metadata.save_stage, MapSaveStage::kFinal);
  EXPECT_FALSE(mapping.metadata.loop_closure_count.has_value());
  EXPECT_EQ(factor_count, 0U);
  for (const CsvRow& row : mapping.trajectory) EXPECT_TRUE(std::isfinite(row.position_std_m));
  std::error_code error;
  std::filesystem::remove_all(directory, error);
}

TEST(MapBuilder, SecondSaveWithLoopClosingAfterAFailureDoesNotAddTheFactorsTwice) {
  const std::string directory = unique_directory("loop_failure_then_retry");
  std::size_t factor_count = 99;
  const MappingRun mapping = run_mapping(
      kKCourse, true, -1.0, -1.0, true, 1.01, 0.2, directory, -1.0, -1.0, -1.0, kIgnoreProgress, {}, true,
      [](Localizer& localizer, MapOutputParameters& parameters) {
        localizer.set_loop_closing_for_test(stand_in_loop_closing(true));
        parameters.should_close_loops = true;
      },
      [&factor_count](Localizer& localizer, const MapOutputParameters& first_parameters) {
        localizer.set_loop_closing_for_test(stand_in_loop_closing(false));
        MapOutputResult retry_result;
        std::string retry_error;
        EXPECT_TRUE(localizer.save_map(first_parameters, retry_result, retry_error)) << retry_error;
        factor_count = localizer.loop_closure_factor_count_for_test();
      });
  EXPECT_FALSE(mapping.is_saved);
  EXPECT_EQ(mapping.metadata.save_stage, MapSaveStage::kFinal);
  ASSERT_TRUE(mapping.metadata.loop_closure_count.has_value());
  EXPECT_EQ(*mapping.metadata.loop_closure_count, 1);
  EXPECT_EQ(factor_count, 1U);
  std::error_code error;
  std::filesystem::remove_all(directory, error);
}

TEST(MapBuilder, StopTimeSaveDoesNotOverwriteAnOptimizedMapWithAPreliminaryOneWhenStageTwoFails) {
  const std::string directory = unique_directory("no_overwrite");
  std::string files_before;
  std::string files_after;
  bool is_stop_save_saved = true;
  const MappingRun mapping = run_mapping(
      kKCourse, true, -1.0, -1.0, true, 1.01, 0.2, directory, -1.0, -1.0, -1.0, kIgnoreProgress, {}, true,
      [](Localizer& localizer, MapOutputParameters& parameters) {
        localizer.set_loop_closing_for_test(stand_in_loop_closing(true));
        parameters.should_close_loops = true;
      },
      [&](Localizer& localizer, const MapOutputParameters& first_parameters) {
        files_before = read_map_files_as_text(directory);
        localizer.inject_batch_failure_for_test(0);  // the next batch optimisation is stage 2
        MapOutputParameters stop_parameters = first_parameters;
        stop_parameters.should_close_loops = false;
        MapOutputResult stop_result;
        std::string stop_error;
        is_stop_save_saved = localizer.save_map(stop_parameters, stop_result, stop_error);
        files_after = read_map_files_as_text(directory);
      });
  EXPECT_FALSE(mapping.is_saved);
  EXPECT_FALSE(is_stop_save_saved);
  EXPECT_FALSE(files_before.empty());
  EXPECT_EQ(files_before, files_after);
  EXPECT_EQ(mapping.metadata.save_stage, MapSaveStage::kOptimized);
  std::error_code error;
  std::filesystem::remove_all(directory, error);
}

TEST(MapBuilder, SaveMapMessageNamesTheClosuresTheDurationAndTheDirectory) {
  MapOutputResult result;
  result.keyframe_count = 1899;
  result.map_point_count = 1135156;
  result.loop_closure_count = 6;
  result.save_duration_s = 191.24;
  EXPECT_EQ(format_save_map_message(result, "/maps/a", true),
            "saved 1899 keyframes, 1135156 map points to /maps/a; loop closures: 6; 191.2 s");
  EXPECT_EQ(format_save_map_message(result, "/maps/a", false),
            "saved 1899 keyframes, 1135156 map points to /maps/a; loop closures: off; 191.2 s");
  EXPECT_STREQ(kMapAlreadySavedMessage, "map already saved (no keyframe added since)");
}

TEST(MapBuilder, TrajectoryCsvHasContractHeaderAndOneRowPerKeyframe) {
  const std::string output_directory = unique_directory("csv");
  std::vector<KeyframeCloud> keyframes;
  for (int index = 0; index < 3; ++index) {
    KeyframeCloud keyframe;
    keyframe.node_index = index;
    keyframe.stamp_sec = 10.0 + index;
    keyframe.points_in_base.push_back(Eigen::Vector3f(0.0F, 0.0F, 0.0F));
    keyframes.push_back(keyframe);
  }
  std::vector<TrajectoryPoint> trajectory;
  for (int index = 0; index < 3; ++index) {
    TrajectoryPoint point;
    point.node_index = index;
    point.stamp_sec = 10.0 + index;
    point.map_to_base.translation() = Eigen::Vector3d(index, 2.0 * index, 0.5);
    point.position_std_m = 0.1 + index;
    trajectory.push_back(point);
  }
  MapOutputParameters parameters;
  parameters.map_output_dir = output_directory;
  parameters.map_voxel_size_m = 0.2;
  parameters.batch_optimized = true;
  parameters.created = "2026-01-01T00:00:00Z";
  const MapOutputResult result = write_map_outputs(parameters, keyframes, trajectory);
  EXPECT_EQ(result.keyframe_count, 3U);
  EXPECT_EQ(read_trajectory((std::filesystem::path(output_directory) / "trajectory.csv").string()).size(),
            3U);
  const MapMetadata metadata =
      read_map_metadata((std::filesystem::path(output_directory) / "map.yaml").string());
  EXPECT_EQ(metadata.keyframe_count, 3);
  EXPECT_FALSE(metadata.has_gps_origin);
  EXPECT_TRUE(metadata.batch_optimized);
  std::error_code error;
  std::filesystem::remove_all(output_directory, error);
}

TEST(MapBuilder, MapYamlRecordsGpsOriginAndBatchFlags) {
  const std::string output_directory = unique_directory("yaml_origin");
  std::vector<KeyframeCloud> keyframes(1);
  keyframes.front().node_index = 0;
  keyframes.front().stamp_sec = 1.0;
  keyframes.front().points_in_base.push_back(Eigen::Vector3f(0.0F, 0.0F, 0.0F));
  std::vector<TrajectoryPoint> trajectory(1);
  trajectory.front().node_index = 0;
  trajectory.front().stamp_sec = 1.0;
  trajectory.front().map_to_base.translation() = Eigen::Vector3d(1.0, 2.0, 0.5);
  trajectory.front().position_std_m = 0.05;
  MapOutputParameters parameters;
  parameters.map_output_dir = output_directory;
  parameters.map_voxel_size_m = 0.2;
  parameters.has_gps_origin = true;
  parameters.gps_origin = GpsOrigin{36.123, 140.456, 12.5};
  parameters.batch_optimized = true;
  parameters.created = "2026-02-03T04:05:06Z";
  write_map_outputs(parameters, keyframes, trajectory);
  const MapMetadata metadata =
      read_map_metadata((std::filesystem::path(output_directory) / "map.yaml").string());
  EXPECT_TRUE(metadata.has_gps_origin);
  EXPECT_DOUBLE_EQ(metadata.origin_latitude_deg, 36.123);
  EXPECT_DOUBLE_EQ(metadata.origin_longitude_deg, 140.456);
  EXPECT_DOUBLE_EQ(metadata.origin_altitude_m, 12.5);
  EXPECT_TRUE(metadata.batch_optimized);
  EXPECT_EQ(metadata.keyframe_count, 1);
  EXPECT_EQ(metadata.created, "2026-02-03T04:05:06Z");
  std::error_code error;
  std::filesystem::remove_all(output_directory, error);
}

namespace {

// Drives straight on the first leg of kSpecCourse without GPS and without a map, so no absolute
// observation ever arrives. Returns the worst state seen and the number of mapping keyframes.
struct NoAbsoluteObservationRun {
  bool was_lost = false;
  std::size_t mapping_keyframes = 0;
  std::size_t mapping_keyframes_at_half = 0;
};

NoAbsoluteObservationRun drive_without_absolute_observations(bool is_mapping, double duration_sec) {
  SyntheticWorld world(kSpecCourse.centerline(), true);
  const auto truth_at = [&world](double time_sec) {
    Eigen::Isometry3d pose = kSpecCourse.truth_at(time_sec);
    pose.translation().z() += world.floor_height(pose.translation().x());
    return pose;
  };
  LocalizerParameters parameters;
  parameters.mapping = is_mapping;
  Localizer localizer(parameters, PointList{}, std::nullopt);
  localizer.initialize(truth_at(0.0));

  NoAbsoluteObservationRun run;
  Eigen::Isometry3d odom = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d previous_truth = truth_at(0.0);
  const int step_count = static_cast<int>(duration_sec / kDt);
  for (int step = 0; step <= step_count; ++step) {
    const double time_sec = step * kDt;
    const Eigen::Isometry3d truth = truth_at(time_sec);
    if (step > 0) odom = odom * (previous_truth.inverse() * truth);
    previous_truth = truth;
    if (step > 0 && step % static_cast<int>(0.1 / kDt) == 0 && time_sec >= kScanDuration) {
      localizer.on_scan(time_sec, world.synthesize_scan(truth_at, time_sec - kScanDuration,
                                                        kScanDuration, true, 360, 8));
    }
    const auto output = localizer.on_wheel_odom(time_sec, odom);
    if (output && output->state == LocalizationState::kLost) run.was_lost = true;
    if (localizer.poll_state(time_sec) == LocalizationState::kLost) run.was_lost = true;
    if (step == step_count / 2) run.mapping_keyframes_at_half = localizer.mapping_keyframe_count();
  }
  run.mapping_keyframes = localizer.mapping_keyframe_count();
  return run;
}

}  // namespace

// Issue #43 D5: 70 s (42 m) without GPS or map exceeds odom_only_max_s (60 s).
TEST(MapBuilder, MappingDoesNotGoLostAtTheOdomOnlyLimits) {
  constexpr double kDurationSec = 70.0;
  const NoAbsoluteObservationRun run = drive_without_absolute_observations(true, kDurationSec);
  std::printf("[ MAPPING_ODOM_ONLY ] lost=%d keyframes=%zu keyframes_at_half=%zu\n",
              run.was_lost ? 1 : 0, run.mapping_keyframes, run.mapping_keyframes_at_half);
  EXPECT_FALSE(run.was_lost);
  EXPECT_GT(run.mapping_keyframes, run.mapping_keyframes_at_half);
  EXPECT_GT(run.mapping_keyframes, 60U);
}

TEST(MapBuilder, LocalizationStillGoesLostAtTheOdomOnlyLimits) {
  const NoAbsoluteObservationRun run = drive_without_absolute_observations(false, 70.0);
  EXPECT_TRUE(run.was_lost);
}

namespace {

struct SavedFile {
  std::string name;
  std::string content;
};

std::vector<SavedFile> read_map_files(const std::string& directory) {
  std::vector<SavedFile> files;
  for (const char* name : {"map.pcd", "trajectory.csv", "map.yaml"}) {
    std::ifstream stream(std::filesystem::path(directory) / name, std::ios::binary);
    std::stringstream buffer;
    buffer << stream.rdbuf();
    files.push_back({name, buffer.str()});
  }
  return files;
}

void make_map_inputs(int keyframe_count, std::vector<KeyframeCloud>& keyframes,
                     std::vector<TrajectoryPoint>& trajectory) {
  for (int index = 0; index < keyframe_count; ++index) {
    KeyframeCloud keyframe;
    keyframe.node_index = index;
    keyframe.stamp_sec = 10.0 + index;
    keyframe.points_in_base.push_back(Eigen::Vector3f(1.0F + index, 0.0F, 0.0F));
    keyframes.push_back(keyframe);
    TrajectoryPoint point;
    point.node_index = index;
    point.stamp_sec = 10.0 + index;
    point.map_to_base.translation() = Eigen::Vector3d(index, 0.0, 0.0);
    trajectory.push_back(point);
  }
}

}  // namespace

// A keyframe without a pose does not enter the map, and no keyframes (or no poses) give an empty map.
TEST(MapBuilder, KeyframesWithoutAPoseAreLeftOutAndNoKeyframesGiveAnEmptyMap) {
  std::vector<KeyframeCloud> keyframes;
  std::vector<TrajectoryPoint> trajectory;
  make_map_inputs(3, keyframes, trajectory);
  const PointList full_map = build_map_points(keyframes, trajectory, 0.2);
  ASSERT_EQ(full_map.size(), 3U);

  KeyframeCloud keyframe_without_pose = keyframes.front();
  keyframe_without_pose.node_index = 1000;
  for (Eigen::Vector3f& point : keyframe_without_pose.points_in_base) point += Eigen::Vector3f(50.0F, 50.0F, 0.0F);
  std::vector<KeyframeCloud> keyframes_with_stray = keyframes;
  keyframes_with_stray.push_back(keyframe_without_pose);

  const PointList map_with_stray = build_map_points(keyframes_with_stray, trajectory, 0.2);

  ASSERT_EQ(map_with_stray.size(), full_map.size());
  for (std::size_t index = 0; index < full_map.size(); ++index) {
    EXPECT_TRUE(map_with_stray[index].isApprox(full_map[index])) << "point " << index;
  }
  EXPECT_TRUE(build_map_points({}, {}, 0.2).empty());
  EXPECT_TRUE(build_map_points(keyframes, {}, 0.2).empty());
}

// Issue #43 D7 (3): a failure while writing must not leave a new map.pcd next to an old map.yaml.
TEST(MapBuilder, FailedWriteKeepsThePreviousThreeFiles) {
  const std::string output_directory = unique_directory("atomic");
  MapOutputParameters parameters;
  parameters.map_output_dir = output_directory;
  parameters.map_voxel_size_m = 0.2;
  parameters.has_gps_origin = true;
  parameters.gps_origin = GpsOrigin{36.0, 140.0, 1.0};
  parameters.batch_optimized = true;
  parameters.created = "2026-01-01T00:00:00Z";
  std::vector<KeyframeCloud> first_keyframes;
  std::vector<TrajectoryPoint> first_trajectory;
  make_map_inputs(3, first_keyframes, first_trajectory);
  write_map_outputs(parameters, first_keyframes, first_trajectory);
  const std::vector<SavedFile> before = read_map_files(output_directory);

  // A directory in the way of map.yaml's temporary file makes the last write fail, after map.pcd
  // and trajectory.csv were already written under their temporary names.
  const std::filesystem::path blocker =
      std::filesystem::path(output_directory) / (std::string("map.yaml") + kTemporarySuffix);
  std::filesystem::create_directory(blocker);
  std::vector<KeyframeCloud> second_keyframes;
  std::vector<TrajectoryPoint> second_trajectory;
  make_map_inputs(5, second_keyframes, second_trajectory);
  parameters.created = "2026-02-02T00:00:00Z";
  EXPECT_THROW(write_map_outputs(parameters, second_keyframes, second_trajectory),
               std::runtime_error);

  const std::vector<SavedFile> after = read_map_files(output_directory);
  ASSERT_EQ(before.size(), after.size());
  for (std::size_t index = 0; index < before.size(); ++index) {
    EXPECT_EQ(before[index].content, after[index].content) << before[index].name;
  }
  for (const char* name : {"map.pcd", "trajectory.csv"}) {
    EXPECT_FALSE(std::filesystem::exists(std::filesystem::path(output_directory) /
                                         (std::string(name) + kTemporarySuffix)))
        << name;
  }

  std::filesystem::remove_all(blocker);
  write_map_outputs(parameters, second_keyframes, second_trajectory);
  EXPECT_EQ(read_map_metadata((std::filesystem::path(output_directory) / "map.yaml").string())
                .keyframe_count,
            5);
  std::error_code error;
  std::filesystem::remove_all(output_directory, error);
}

TEST(MappingInitialization, CurvedTravelYieldsCurrentHeading) {
  constexpr double kReferenceYaw = 0.2;
  constexpr double kWheelRotation = 0.5;
  constexpr double kChordRelativeToReference = 0.25;
  Eigen::Isometry3d wheel_delta = Eigen::Isometry3d::Identity();
  wheel_delta.linear() =
      Eigen::AngleAxisd(kWheelRotation, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  wheel_delta.translation() =
      Eigen::Vector3d(std::cos(kChordRelativeToReference),
                      std::sin(kChordRelativeToReference), 0.0);
  const Eigen::Vector3d gps_displacement(
      std::cos(kReferenceYaw + kChordRelativeToReference),
      std::sin(kReferenceYaw + kChordRelativeToReference), 0.0);
  const double yaw = mapping_initial_yaw(gps_displacement, wheel_delta);
  std::printf("[ MAPPING_YAW_UNIT ] yaw=%.6f expected=%.6f\n", yaw,
              kReferenceYaw + kWheelRotation);
  EXPECT_NEAR(yaw, kReferenceYaw + kWheelRotation, 1e-9);
}

// Issue #92: the rotation factors are kept in the factor history, so the saved map and trajectory
// (batch optimisation) carry the gyro too. The wheel over-reports an in-place turn by 40 %.
namespace {
double saved_final_yaw_error_deg(GyroConsistencyState initial_state, const std::string& name) {
  const SegmentedCourse course({5.0, 5.0}, {1.0}, 0.6, 0.5, 2.0);
  const SyntheticWorld world(course.centerline(), true);
  LocalizerParameters parameters;
  parameters.mapping = true;
  parameters.initial_gyro_consistency = initial_state;
  Localizer localizer(parameters, PointList{}, std::nullopt);
  localizer.set_lidar_match_hook_for_test([](MatchResult& result) { result.is_accepted = false; });
  const auto truth_at = [&course](double time_sec) { return course.truth_at(time_sec); };
  localizer.initialize(truth_at(0.0));
  constexpr double kStepSec = 0.02;
  Eigen::Isometry3d odom = Eigen::Isometry3d::Identity();
  for (int step = 0; step <= static_cast<int>(course.total_sec() / kStepSec); ++step) {
    const double time_sec = step * kStepSec;
    std::optional<double> gyro_increment;
    if (step > 0) {
      const Eigen::Isometry3d relative = truth_at(time_sec - kStepSec).inverse() * truth_at(time_sec);
      const double true_yaw = std::atan2(relative.rotation()(1, 0), relative.rotation()(0, 0));
      Eigen::Isometry3d reported = Eigen::Isometry3d::Identity();
      reported.translation().x() = relative.translation().norm();
      reported.linear() = Eigen::AngleAxisd(1.4 * true_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      odom = odom * reported;
      gyro_increment = true_yaw;
    }
    if (step > 0 && step % 5 == 0 && time_sec >= 0.1) {
      localizer.on_scan(time_sec, world.synthesize_scan(truth_at, time_sec - 0.1, 0.1, true, 360, 8));
    }
    localizer.on_wheel_odom(time_sec, odom, gyro_increment);
  }
  const std::string directory = unique_directory(name);
  MapOutputParameters output_parameters;
  output_parameters.map_output_dir = directory;
  output_parameters.map_voxel_size_m = 0.2;
  output_parameters.batch_max_iterations = 100;
  output_parameters.created = "2026-01-01T00:00:00Z";
  MapOutputResult output_result;
  std::string error;
  EXPECT_TRUE(localizer.save_map(output_parameters, output_result, error)) << error;
  const std::vector<CsvRow> trajectory = read_trajectory((std::filesystem::path(directory) / "trajectory.csv").string());
  std::error_code ignored;
  std::filesystem::remove_all(directory, ignored);
  if (trajectory.empty()) return 1.0e9;
  const Eigen::Isometry3d truth = truth_at(trajectory.back().stamp_sec);
  const double truth_yaw = std::atan2(truth.rotation()(1, 0), truth.rotation()(0, 0));
  return std::abs(std::remainder(trajectory.back().yaw - truth_yaw, 2.0 * M_PI)) * 180.0 / M_PI;
}
}  // namespace

TEST(MapBuilder, RotationFactorsReachTheSavedTrajectory) {
  const double with_gyro_deg = saved_final_yaw_error_deg(GyroConsistencyState::kActive, "gyro_saved_active");
  const double without_gyro_deg =
      saved_final_yaw_error_deg(GyroConsistencyState::kDisabledInconsistent, "gyro_saved_disabled");
  std::printf("[ MEASURED ] saved trajectory final yaw error: gyro %.3f deg, wheel only %.3f deg\n",
              with_gyro_deg, without_gyro_deg);
  EXPECT_LT(with_gyro_deg, 2.0);
  EXPECT_GT(without_gyro_deg, 15.0);
}
