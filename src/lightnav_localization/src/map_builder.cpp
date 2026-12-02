#include "lightnav_localization/map_builder.hpp"

#include <cstdlib>
#include <cstdint>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <map>
#include <stdexcept>

#include "lightnav_localization/downsample.hpp"
#include "lightnav_localization/map_metadata.hpp"

namespace lightnav_localization {
namespace {

constexpr std::size_t kMaxTrajectoryRows = 1000000;

double roll_of(const Eigen::Isometry3d& pose) {
  return std::atan2(pose.rotation()(2, 1), pose.rotation()(2, 2));
}
double pitch_of(const Eigen::Isometry3d& pose) {
  return std::asin(std::clamp(-pose.rotation()(2, 0), -1.0, 1.0));
}
double yaw_of(const Eigen::Isometry3d& pose) {
  return std::atan2(pose.rotation()(1, 0), pose.rotation()(0, 0));
}

std::string join_path(const std::string& directory, const std::string& name) {
  return (std::filesystem::path(directory) / name).string();
}

// The map outputs in the order they are renamed into place: map.yaml (the origin that makes the map usable)
// comes last, so an old map.pcd is never paired with a new map.yaml by a half-done save (a new map.pcd next
// to an old map.yaml is possible: nothing checks map.yaml against the other files yet).
constexpr const char* kKeyframeCloudsName = "keyframes.bin";
constexpr const char* kOutputNames[] = {"map.pcd", "trajectory.csv", "map.yaml"};

std::string temporary_name(const std::string& name) { return name + kTemporarySuffix; }

void remove_temporary_outputs(const std::string& directory) {
  for (const char* name : kOutputNames) {
    std::error_code ignored;
    std::filesystem::remove_all(join_path(directory, temporary_name(name)), ignored);
  }
}

void rename_outputs_into_place(const std::string& directory) {
  for (const char* name : kOutputNames) {
    std::error_code rename_error;
    std::filesystem::rename(join_path(directory, temporary_name(name)),
                            join_path(directory, name), rename_error);
    if (rename_error) {
      throw std::runtime_error(std::string("cannot rename ") + name + ": " + rename_error.message());
    }
  }
}

// A keyframes.bin killed in the middle of its write leaves up to 84 MB under the temporary name, and a save
// that does not write keyframes.bin would never overwrite it. Only a regular file is removed.
void remove_leftover_keyframe_clouds_temporary(const std::string& directory) {
  const std::string path = join_path(directory, temporary_name(kKeyframeCloudsName));
  std::error_code ignored;
  if (std::filesystem::is_regular_file(path, ignored)) std::filesystem::remove(path, ignored);
}

std::string current_utc_stamp() {
  const std::time_t now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
  std::tm utc{};
  gmtime_r(&now, &utc);
  char text[32];
  std::strftime(text, sizeof(text), "%Y%m%dT%H%M%SZ", &utc);
  return text;
}

// A keyframes.bin of an older save does not belong to the new trajectory.csv. It is renamed, never deleted
// and never overwritten (it can be a real drive): keyframes.bin.stale-<UTC time>, with "-1", "-2", ... when
// the name is taken. Returns true when there is nothing to move or it was moved; false (with a warning)
// when it could not be moved.
bool set_aside_old_keyframe_clouds(const std::string& directory, const std::string& stamp,
                                   std::vector<std::string>& warnings) {
  const std::string path = join_path(directory, kKeyframeCloudsName);
  std::error_code status_error;
  if (!std::filesystem::exists(std::filesystem::symlink_status(path, status_error))) return true;
  const std::string base_name = path + kStaleSuffix + "-" + (stamp.empty() ? current_utc_stamp() : stamp);
  for (int attempt = 0; attempt < kMaxStaleNameAttempts; ++attempt) {
    const std::string stale_path = attempt == 0 ? base_name : base_name + "-" + std::to_string(attempt);
    std::error_code taken_error;
    if (std::filesystem::exists(std::filesystem::symlink_status(stale_path, taken_error))) continue;
    std::error_code rename_error;
    std::filesystem::rename(path, stale_path, rename_error);
    if (!rename_error) return true;
    warnings.push_back(std::string("cannot move the old ") + kKeyframeCloudsName + " aside (it does not match the " +
                       "new map and stays where it is): " + rename_error.message());
    return false;
  }
  warnings.push_back(std::string("cannot move the old ") + kKeyframeCloudsName + " aside: all " +
                     std::to_string(kMaxStaleNameAttempts) + " stale names are taken (it stays where it is)");
  return false;
}

// Written after the map files are in place. The old keyframes.bin is set aside first, so that a process killed
// in the middle of the (84 MB) write never leaves it next to the new map. If it cannot be moved, the new
// keyframes.bin is not written (the old one, maybe a real drive, is never overwritten). The new one goes under
// the temporary name and is then renamed. A failure drops keyframes.bin only (the map stays) and is returned
// as a warning.
void write_keyframe_clouds_after_map(const std::string& directory, const std::string& stamp,
                                     const std::vector<KeyframeCloud>& keyframes,
                                     std::vector<std::string>& warnings) {
  if (!set_aside_old_keyframe_clouds(directory, stamp, warnings)) {
    warnings.push_back(std::string(kKeyframeCloudsName) + " was not written (the map is saved): " +
                       "the old one could not be moved aside and is kept, not overwritten");
    return;
  }
  const std::string temporary_path = join_path(directory, temporary_name(kKeyframeCloudsName));
  std::string failure;
  try {
    write_keyframe_clouds(temporary_path, keyframes);
    std::error_code rename_error;
    std::filesystem::rename(temporary_path, join_path(directory, kKeyframeCloudsName), rename_error);
    if (rename_error) failure = "cannot rename: " + rename_error.message();
  } catch (const std::exception& exception) {
    failure = exception.what();
  }
  if (failure.empty()) return;
  std::error_code ignored;
  std::filesystem::remove_all(temporary_path, ignored);
  warnings.push_back(std::string(kKeyframeCloudsName) + " was not written (the map is saved): " + failure);
}

}  // namespace

PointList build_map_points(const std::vector<KeyframeCloud>& keyframes,
                           const std::vector<TrajectoryPoint>& trajectory,
                           double map_voxel_size_m) {
  if (!(map_voxel_size_m > 0.0) || !std::isfinite(map_voxel_size_m)) {
    throw std::runtime_error("map_voxel_size_m must be positive and finite");
  }
  std::map<int, Eigen::Isometry3d> poses;
  for (const TrajectoryPoint& point : trajectory) poses[point.node_index] = point.map_to_base;
  // One allocation for the whole map. Reserving keyframe by keyframe copied everything assembled so far at
  // every keyframe, so the time grew with the square of the keyframe count: this function alone took 15.6 s
  // for a 37 min drive (1900 keyframes, 7 million points; 0.7 s with one allocation, measured on a Mac).
  std::size_t total_point_count = 0;
  for (const KeyframeCloud& keyframe : keyframes) {
    if (poses.count(keyframe.node_index) > 0) total_point_count += keyframe.points_in_base.size();
  }
  PointList assembled;
  assembled.reserve(total_point_count);
  for (const KeyframeCloud& keyframe : keyframes) {
    const auto found = poses.find(keyframe.node_index);
    if (found == poses.end()) continue;
    for (const Eigen::Vector3f& point : keyframe.points_in_base) {
      const Eigen::Vector3d transformed =
          found->second.linear() * point.cast<double>() + found->second.translation();
      assembled.push_back(transformed.cast<float>());
    }
  }
  return downsample_voxel(assembled, map_voxel_size_m);
}

void write_trajectory_csv(const std::string& file_path,
                          const std::vector<TrajectoryPoint>& trajectory) {
  if (trajectory.size() > kMaxTrajectoryRows) {
    throw std::runtime_error("trajectory has too many rows");
  }
  std::ofstream stream(file_path, std::ios::out | std::ios::trunc);
  if (!stream) throw std::runtime_error("cannot open trajectory.csv: " + file_path);
  stream << "stamp_sec,x,y,z,roll,pitch,yaw,position_std_m\n";
  stream << std::setprecision(12);
  for (const TrajectoryPoint& point : trajectory) {
    const Eigen::Vector3d position = point.map_to_base.translation();
    stream << point.stamp_sec << ',' << position.x() << ',' << position.y() << ','
           << position.z() << ',' << roll_of(point.map_to_base) << ','
           << pitch_of(point.map_to_base) << ',' << yaw_of(point.map_to_base) << ','
           << point.position_std_m << '\n';
  }
  stream.flush();
  if (!stream) throw std::runtime_error("cannot write trajectory.csv: " + file_path);
}

namespace {
constexpr char kKeyframeFileMagic[] = "LNKF1\n";
constexpr std::size_t kKeyframeFileMagicSize = sizeof(kKeyframeFileMagic) - 1;

template <typename Value>
void write_value(std::ofstream& stream, const Value& value) {
  stream.write(reinterpret_cast<const char*>(&value), sizeof(Value));
}

template <typename Value>
Value read_value(std::ifstream& stream) {
  Value value{};
  stream.read(reinterpret_cast<char*>(&value), sizeof(Value));
  return value;
}
}  // namespace

void write_keyframe_clouds(const std::string& file_path, const std::vector<KeyframeCloud>& keyframes) {
  std::ofstream stream(file_path, std::ios::binary | std::ios::trunc);
  if (!stream) throw std::runtime_error("cannot open for writing: " + file_path);
  stream.write(kKeyframeFileMagic, kKeyframeFileMagicSize);
  write_value<std::uint64_t>(stream, keyframes.size());
  for (const KeyframeCloud& keyframe : keyframes) {
    write_value<std::int32_t>(stream, keyframe.node_index);
    write_value<double>(stream, keyframe.stamp_sec);
    write_value<std::uint64_t>(stream, keyframe.points_in_base.size());
    for (const Eigen::Vector3f& point : keyframe.points_in_base) {
      stream.write(reinterpret_cast<const char*>(point.data()), 3 * sizeof(float));
    }
  }
  stream.flush();
  if (!stream) throw std::runtime_error("cannot write keyframe clouds: " + file_path);
}

std::vector<KeyframeCloud> read_keyframe_clouds(const std::string& file_path) {
  std::ifstream stream(file_path, std::ios::binary);
  if (!stream) throw std::runtime_error("cannot open: " + file_path);
  char magic[kKeyframeFileMagicSize];
  stream.read(magic, kKeyframeFileMagicSize);
  if (!stream || std::string(magic, kKeyframeFileMagicSize) != kKeyframeFileMagic) {
    throw std::runtime_error("not a keyframe cloud file: " + file_path);
  }
  const std::uint64_t keyframe_count = read_value<std::uint64_t>(stream);
  std::vector<KeyframeCloud> keyframes;
  keyframes.reserve(keyframe_count);
  for (std::uint64_t index = 0; index < keyframe_count; ++index) {
    KeyframeCloud keyframe;
    keyframe.node_index = read_value<std::int32_t>(stream);
    keyframe.stamp_sec = read_value<double>(stream);
    const std::uint64_t point_count = read_value<std::uint64_t>(stream);
    if (!stream) throw std::runtime_error("truncated keyframe cloud file: " + file_path);
    keyframe.points_in_base.resize(point_count);
    for (Eigen::Vector3f& point : keyframe.points_in_base) {
      stream.read(reinterpret_cast<char*>(point.data()), 3 * sizeof(float));
    }
    if (!stream) throw std::runtime_error("truncated keyframe cloud file: " + file_path);
    keyframes.push_back(std::move(keyframe));
  }
  return keyframes;
}

std::vector<TrajectoryPoint> read_trajectory_csv(const std::string& file_path) {
  std::ifstream stream(file_path);
  if (!stream) throw std::runtime_error("cannot open: " + file_path);
  std::string line;
  std::getline(stream, line);  // header
  std::vector<TrajectoryPoint> trajectory;
  int row_index = 0;
  while (std::getline(stream, line)) {
    if (line.empty()) continue;
    std::vector<double> values;
    std::size_t start = 0;
    while (start <= line.size()) {
      const std::size_t end = std::min(line.find(',', start), line.size());
      values.push_back(std::strtod(line.substr(start, end - start).c_str(), nullptr));
      start = end + 1;
    }
    if (values.size() < 7) throw std::runtime_error("malformed trajectory row in " + file_path);
    TrajectoryPoint point;
    point.node_index = row_index++;  // the file has no node index; rows are in keyframe order
    point.stamp_sec = values[0];
    point.map_to_base = Eigen::Isometry3d::Identity();
    point.map_to_base.translation() = Eigen::Vector3d(values[1], values[2], values[3]);
    point.map_to_base.linear() = (Eigen::AngleAxisd(values[6], Eigen::Vector3d::UnitZ()) *
                                  Eigen::AngleAxisd(values[5], Eigen::Vector3d::UnitY()) *
                                  Eigen::AngleAxisd(values[4], Eigen::Vector3d::UnitX())).toRotationMatrix();
    point.position_std_m = values.size() > 7 ? values[7] : 0.0;
    trajectory.push_back(point);
  }
  return trajectory;
}

namespace {

constexpr std::size_t kMaxListedMismatches = 5;

std::string join_numbers(const std::vector<std::size_t>& numbers) {
  std::string text;
  for (std::size_t index = 0; index < numbers.size() && index < kMaxListedMismatches; ++index) {
    text += (index == 0 ? "" : ", ") + std::to_string(numbers[index]);
  }
  if (numbers.size() > kMaxListedMismatches) text += ", ...";
  return text;
}

}  // namespace

TrajectoryMatch match_trajectory_to_keyframes(const std::vector<KeyframeCloud>& keyframes,
                                              const std::vector<TrajectoryPoint>& trajectory,
                                              double stamp_tolerance_s) {
  if (!(stamp_tolerance_s >= 0.0) || !std::isfinite(stamp_tolerance_s)) {
    throw std::invalid_argument("stamp_tolerance_s must be non-negative and finite");
  }
  // Keyframe positions ordered by stamp, so that each row finds its candidates by binary search.
  std::vector<std::size_t> positions_by_stamp;
  positions_by_stamp.reserve(keyframes.size());
  for (std::size_t position = 0; position < keyframes.size(); ++position) {
    if (std::isfinite(keyframes[position].stamp_sec)) positions_by_stamp.push_back(position);
  }
  std::sort(positions_by_stamp.begin(), positions_by_stamp.end(),
            [&keyframes](std::size_t left, std::size_t right) {
              return keyframes[left].stamp_sec < keyframes[right].stamp_sec;
            });

  constexpr std::size_t kNoKeyframe = static_cast<std::size_t>(-1);
  std::vector<std::size_t> keyframe_of_row(trajectory.size(), kNoKeyframe);
  std::vector<std::size_t> row_of_keyframe(keyframes.size(), kNoKeyframe);
  std::vector<bool> is_keyframe_claimed_twice(keyframes.size(), false);
  for (std::size_t row = 0; row < trajectory.size(); ++row) {
    const double stamp = trajectory[row].stamp_sec;
    if (!std::isfinite(stamp)) continue;
    const auto first_candidate = std::lower_bound(
        positions_by_stamp.begin(), positions_by_stamp.end(), stamp - stamp_tolerance_s,
        [&keyframes](std::size_t position, double earliest_stamp) {
          return keyframes[position].stamp_sec < earliest_stamp;
        });
    const auto is_within_tolerance = [&keyframes, stamp, stamp_tolerance_s](std::size_t position) {
      return std::abs(keyframes[position].stamp_sec - stamp) <= stamp_tolerance_s;
    };
    const bool has_candidate = first_candidate != positions_by_stamp.end() && is_within_tolerance(*first_candidate);
    if (!has_candidate) continue;
    const auto second_candidate = std::next(first_candidate);
    const bool has_several_candidates =
        second_candidate != positions_by_stamp.end() && is_within_tolerance(*second_candidate);
    if (has_several_candidates) continue;  // ambiguous: never guess the pairing
    keyframe_of_row[row] = *first_candidate;
    if (row_of_keyframe[*first_candidate] != kNoKeyframe) {
      is_keyframe_claimed_twice[*first_candidate] = true;
    }
    row_of_keyframe[*first_candidate] = row;
  }

  TrajectoryMatch match;
  for (std::size_t row = 0; row < trajectory.size(); ++row) {
    const std::size_t position = keyframe_of_row[row];
    if (position == kNoKeyframe || is_keyframe_claimed_twice[position]) {
      match.unmatched_trajectory_rows.push_back(row);
      continue;
    }
    TrajectoryPoint matched_point = trajectory[row];
    matched_point.node_index = keyframes[position].node_index;
    match.trajectory.push_back(matched_point);
  }
  for (std::size_t position = 0; position < keyframes.size(); ++position) {
    if (row_of_keyframe[position] == kNoKeyframe || is_keyframe_claimed_twice[position]) {
      match.unmatched_keyframe_positions.push_back(position);
    }
  }
  return match;
}

std::string describe_trajectory_mismatch(const TrajectoryMatch& match) {
  if (match.is_complete()) return "";
  return std::to_string(match.unmatched_keyframe_positions.size()) +
         " keyframe(s) without a trajectory row (positions " +
         join_numbers(match.unmatched_keyframe_positions) + "), " +
         std::to_string(match.unmatched_trajectory_rows.size()) +
         " trajectory row(s) without a keyframe (rows " + join_numbers(match.unmatched_trajectory_rows) + ")";
}

MapOutputResult write_map_outputs(const MapOutputParameters& parameters,
                                  const std::vector<KeyframeCloud>& keyframes,
                                  const std::vector<TrajectoryPoint>& trajectory) {
  if (parameters.map_output_dir.empty()) {
    throw std::runtime_error("map_output_dir is empty");
  }
  if (!(parameters.map_voxel_size_m > 0.0) || !std::isfinite(parameters.map_voxel_size_m)) {
    throw std::runtime_error("map_voxel_size_m must be positive and finite");
  }
  std::error_code directory_error;
  std::filesystem::create_directories(parameters.map_output_dir, directory_error);
  if (directory_error) {
    throw std::runtime_error("cannot create map_output_dir: " + directory_error.message());
  }

  MapOutputResult result;
  result.keyframe_count = keyframes.size();
  PointList map_points =
      build_map_points(keyframes, trajectory, parameters.map_voxel_size_m);
  result.map_point_count = map_points.size();

  MapMetadata metadata;
  metadata.has_gps_origin = parameters.has_gps_origin;
  if (parameters.has_gps_origin) {
    metadata.origin_latitude_deg = parameters.gps_origin.latitude_deg;
    metadata.origin_longitude_deg = parameters.gps_origin.longitude_deg;
    metadata.origin_altitude_m = parameters.gps_origin.altitude_m;
  }
  metadata.voxel_size_m = parameters.map_voxel_size_m;
  metadata.created = parameters.created;
  metadata.keyframe_count = static_cast<int>(keyframes.size());
  metadata.batch_optimized = parameters.batch_optimized;
  metadata.save_stage = parameters.save_stage;
  metadata.loop_closure_count = parameters.loop_closure_count;

  // Write every file under a temporary name first; any failure leaves the previous files as
  // they were. Directory-level rename is not used (it fails with ENOTEMPTY on a non-empty directory).
  const std::string& directory = parameters.map_output_dir;
  remove_leftover_keyframe_clouds_temporary(directory);
  try {
    write_pcd(join_path(directory, temporary_name("map.pcd")), map_points, PcdEncoding::kBinary);
    write_trajectory_csv(join_path(directory, temporary_name("trajectory.csv")), trajectory);
    write_map_metadata(join_path(directory, temporary_name("map.yaml")), metadata);
    rename_outputs_into_place(directory);
  } catch (...) {
    remove_temporary_outputs(directory);
    throw;
  }
  // The map is final from here on: nothing below makes the save fail.
  if (parameters.should_write_keyframe_clouds) {
    write_keyframe_clouds_after_map(directory, parameters.stale_name_stamp, keyframes, result.warnings);
  } else if (!parameters.should_keep_existing_keyframe_clouds) {
    set_aside_old_keyframe_clouds(directory, parameters.stale_name_stamp, result.warnings);
  }
  return result;
}

}  // namespace lightnav_localization
