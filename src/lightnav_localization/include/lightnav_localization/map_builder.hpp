#pragma once

// Pure mapping output logic (Issue #30): assemble keyframe clouds into a map, write map.pcd,
// map.yaml and trajectory.csv. No ROS types, so the node and the gtest share the same code.

#include <Eigen/Geometry>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include "lightnav_localization/gps_input.hpp"
#include "lightnav_localization/map_metadata.hpp"
#include "lightnav_localization/pcd_io.hpp"

namespace lightnav_localization {

// Keyframe cloud after deskewing, expressed in the base frame at `stamp_sec`.
struct KeyframeCloud {
  int node_index = 0;
  double stamp_sec = 0.0;
  PointList points_in_base;
};

// One row of trajectory.csv: the batch-optimized pose of a keyframe.
struct TrajectoryPoint {
  int node_index = 0;
  double stamp_sec = 0.0;
  Eigen::Isometry3d map_to_base = Eigen::Isometry3d::Identity();
  double position_std_m = 0.0;
};

struct MapOutputParameters {
  std::string map_output_dir;
  double map_voxel_size_m = 0.2;
  int batch_max_iterations = 100;
  bool batch_optimized = false;
  bool has_gps_origin = false;
  GpsOrigin gps_origin;
  std::string created;  // ISO-8601 UTC, e.g. 2026-01-02T03:04:05Z
  // Also writes keyframes.bin (every keyframe cloud in its base frame). Large: about 84 MB per 37 min
  // (1900 keyframes, 7 million points; measured on a Mac with the 2026-11-25 drive).
  // It is written after the three map files are in place, in three steps:
  //   1. an existing keyframes.bin (it belongs to an older map) is renamed to a stale name (see kStaleSuffix);
  //   2. the new one is written under kTemporarySuffix;
  //   3. the temporary file is renamed to keyframes.bin.
  // So a process killed in the middle never leaves an old keyframes.bin next to the new map. If step 1 or 2
  // fails, the map stays, keyframes.bin is left out and result.warnings says why. After a failed step 1 the
  // old keyframes.bin is kept as it was: it is never overwritten.
  // When false, only step 1 is done (unless should_keep_existing_keyframe_clouds is set).
  bool should_write_keyframe_clouds = false;
  // The part of a stale name after kStaleSuffix and "-" (tests set it; empty means the current UTC time as
  // YYYYMMDDTHHMMSSZ).
  std::string stale_name_stamp;
  // Set by a caller that writes the same map several times (Localizer::save_map stages): the keyframes.bin
  // already in the directory was written by this save, so a later write with should_write_keyframe_clouds
  // false must not move it aside.
  bool should_keep_existing_keyframe_clouds = false;
  // Localizer::save_map only: runs the loop closing between the optimized and the final stage. The caller
  // decides (the node passes true only for ~/save_map), so the stop-time save never closes loops.
  bool should_close_loops = false;
  MapSaveStage save_stage = MapSaveStage::kUnknown;  // written to map.yaml
  std::optional<int> loop_closure_count;             // written to map.yaml (final stage after loop closing)
};

struct MapOutputResult {
  std::size_t keyframe_count = 0;
  std::size_t map_point_count = 0;
  std::size_t loop_closure_count = 0;
  std::string loop_closure_report;  // one line per detection round; empty when detection is off
  std::string stage_report;  // when each stage of Localizer::save_map() reached the disk
  double save_duration_s = 0.0;  // Localizer::save_map(): the whole save
  // Things that went wrong after the map was in place (keyframes.bin not written, an old one not moved aside).
  // The save succeeded; the caller logs them.
  std::vector<std::string> warnings;
};

// Transforms every keyframe cloud by its trajectory pose, concatenates them and voxel-downsamples
// the result at `map_voxel_size_m`. Keyframes without a trajectory row are skipped.
PointList build_map_points(const std::vector<KeyframeCloud>& keyframes,
                           const std::vector<TrajectoryPoint>& trajectory,
                           double map_voxel_size_m);

// Writes the contract header and one row per keyframe. Throws std::runtime_error on I/O failure.
void write_trajectory_csv(const std::string& file_path,
                          const std::vector<TrajectoryPoint>& trajectory);

// keyframes.bin: "LNKF1\n", uint64 keyframe count, then per keyframe int32 node index, float64 stamp,
// uint64 point count and the points as float32 x y z (little endian). Throws std::runtime_error on I/O failure.
void write_keyframe_clouds(const std::string& file_path, const std::vector<KeyframeCloud>& keyframes);
std::vector<KeyframeCloud> read_keyframe_clouds(const std::string& file_path);
// Reads the rows written by write_trajectory_csv (position_std_m "nan" is accepted).
// The file has no node index column: `node_index` of each returned row is its row number, which is NOT
// the node index of the keyframe in keyframes.bin. make_trajectory() leaves out a keyframe without a
// pose, and a restarted pose graph window skips a node index, so the two numberings drift apart. Pair the
// rows with the keyframes by stamp (match_trajectory_to_keyframes) before using them with keyframes.bin.
std::vector<TrajectoryPoint> read_trajectory_csv(const std::string& file_path);

// Pairing of trajectory.csv rows with the keyframes of keyframes.bin by stamp.
struct TrajectoryMatch {
  // The rows that found exactly one keyframe, in row order, with `node_index` set to that keyframe's node
  // index (ready for build_map_points).
  std::vector<TrajectoryPoint> trajectory;
  // Positions (in the `keyframes` argument) of the keyframes no row matched.
  std::vector<std::size_t> unmatched_keyframe_positions;
  // Row numbers (in the `trajectory` argument) that matched no keyframe, matched several keyframes within the
  // tolerance, or wanted a keyframe that another row already took.
  std::vector<std::size_t> unmatched_trajectory_rows;

  bool is_complete() const { return unmatched_keyframe_positions.empty() && unmatched_trajectory_rows.empty(); }
};

// Default tolerance of match_trajectory_to_keyframes: above the 0.005 s that trajectory.csv's rounding can move a
// stamp by (see below), and well below the spacing of keyframes (1 s or more apart in time, or 1 m of travel).
constexpr double kDefaultStampToleranceSec = 0.01;

// Matches each row to the keyframe whose stamp is within `stamp_tolerance_s` (inclusive), by stamp and not by
// position. Rows and keyframes with a non-finite stamp never match. Throws std::invalid_argument when the
// tolerance is negative or not finite.
// trajectory.csv writes stamps with 12 significant digits: a Unix-time stamp (10 integer digits) is rounded to
// 0.01 s, so the stamps of one keyframe differ by up to 0.005 s between the two files.
TrajectoryMatch match_trajectory_to_keyframes(const std::vector<KeyframeCloud>& keyframes,
                                              const std::vector<TrajectoryPoint>& trajectory,
                                              double stamp_tolerance_s = kDefaultStampToleranceSec);

// One line saying what did not match (counts and the first few positions); empty when `match` is complete.
std::string describe_trajectory_mismatch(const TrajectoryMatch& match);

// Appended to each output name while it is being written.
constexpr const char* kTemporarySuffix = ".tmp";
// An old keyframes.bin that does not belong to the map just saved is renamed to
// keyframes.bin + kStaleSuffix + "-" + <UTC time YYYYMMDDTHHMMSSZ>, plus "-1", "-2", ... when that name is taken
// (at most kMaxStaleNameAttempts names are tried). Stale files are never deleted by the node.
constexpr const char* kStaleSuffix = ".stale";
constexpr int kMaxStaleNameAttempts = 100;

// Creates `map_output_dir` if needed and writes map.pcd (binary, x y z), trajectory.csv and map.yaml. Each is
// written under its name + kTemporarySuffix, then renamed in the order map.pcd, trajectory.csv, map.yaml. If a
// write or a rename fails, the temporary files are removed and std::runtime_error is thrown; a failed write
// leaves the previous files as they were (a failed rename in the middle can leave a mix of new and old files;
// the guarantee is for a process that dies, not for a power loss: nothing is fsync-ed). After that,
// keyframes.bin is written (should_write_keyframe_clouds) or an old one is set aside; neither fails the save
// (see MapOutputResult::warnings). Throws std::runtime_error on failure of the map files.
MapOutputResult write_map_outputs(const MapOutputParameters& parameters,
                                  const std::vector<KeyframeCloud>& keyframes,
                                  const std::vector<TrajectoryPoint>& trajectory);

}  // namespace lightnav_localization
