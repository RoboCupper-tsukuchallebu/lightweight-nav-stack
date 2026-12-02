// keyframes.bin and its pairing with trajectory.csv (Issue #127, PR1): the write is atomic, the round trip
// keeps everything, and trajectory rows are paired with keyframes by stamp, never by row order.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "lightnav_localization/map_builder.hpp"
#include "lightnav_localization/map_metadata.hpp"

using namespace lightnav_localization;

namespace {

// A Unix-time stamp as the ROS clock gives it: 10 integer digits, so trajectory.csv (12 significant digits)
// keeps only 0.01 s of it.
constexpr double kEpochStampSec = 1764000000.123456;
constexpr double kTrajectoryCsvStampResolutionSec = 0.01;

std::filesystem::path unique_directory(const std::string& name) {
  const auto unique = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
  const std::filesystem::path path =
      std::filesystem::temp_directory_path() / ("lightnav_keyframe_clouds_" + name + "_" + unique);
  std::filesystem::create_directories(path);
  return path;
}

std::string read_whole_file(const std::filesystem::path& file_path) {
  std::ifstream stream(file_path, std::ios::binary);
  std::stringstream buffer;
  buffer << stream.rdbuf();
  return buffer.str();
}

// Keyframes with the given node indices, one second apart from `first_stamp_sec` on, each with a few points
// that depend on the node index.
std::vector<KeyframeCloud> make_keyframes(const std::vector<int>& node_indices, double first_stamp_sec) {
  std::vector<KeyframeCloud> keyframes;
  double stamp_sec = first_stamp_sec;
  for (const int node_index : node_indices) {
    KeyframeCloud keyframe;
    keyframe.node_index = node_index;
    keyframe.stamp_sec = stamp_sec;
    for (int point_index = 0; point_index < 3; ++point_index) {
      keyframe.points_in_base.push_back(Eigen::Vector3f(0.5F * static_cast<float>(node_index) + 0.1F,
                                                        -1.25F * static_cast<float>(point_index),
                                                        0.01F * static_cast<float>(node_index + point_index)));
    }
    keyframes.push_back(keyframe);
    stamp_sec += 1.0;
  }
  return keyframes;
}

// One trajectory row per keyframe, in keyframe order; the pose encodes the node index (x = 10 * node index).
std::vector<TrajectoryPoint> make_trajectory_rows(const std::vector<KeyframeCloud>& keyframes) {
  std::vector<TrajectoryPoint> trajectory;
  for (const KeyframeCloud& keyframe : keyframes) {
    TrajectoryPoint point;
    point.node_index = keyframe.node_index;
    point.stamp_sec = keyframe.stamp_sec;
    point.map_to_base.translation() = Eigen::Vector3d(10.0 * keyframe.node_index, 0.0, 0.0);
    trajectory.push_back(point);
  }
  return trajectory;
}

MapOutputParameters make_output_parameters(const std::filesystem::path& directory, bool should_write_keyframes) {
  MapOutputParameters parameters;
  parameters.map_output_dir = directory.string();
  parameters.map_voxel_size_m = 0.2;
  parameters.batch_optimized = true;
  parameters.created = "2026-01-01T00:00:00Z";
  parameters.should_write_keyframe_clouds = should_write_keyframes;
  return parameters;
}

std::filesystem::path temporary_path(const std::filesystem::path& directory, const std::string& name) {
  return directory / (name + kTemporarySuffix);
}

// The files keyframes.bin.stale-<time>[-n] of a directory, sorted by name.
std::vector<std::filesystem::path> stale_files(const std::filesystem::path& directory) {
  std::vector<std::filesystem::path> files;
  const std::string prefix = std::string("keyframes.bin") + kStaleSuffix + "-";
  for (const auto& entry : std::filesystem::directory_iterator(directory)) {
    if (entry.path().filename().string().rfind(prefix, 0) == 0) files.push_back(entry.path());
  }
  std::sort(files.begin(), files.end());
  return files;
}

constexpr const char* kFixedStamp = "20261203T000000Z";

void expect_same_keyframes(const std::vector<KeyframeCloud>& expected, const std::vector<KeyframeCloud>& actual) {
  ASSERT_EQ(expected.size(), actual.size());
  for (std::size_t index = 0; index < expected.size(); ++index) {
    EXPECT_EQ(expected[index].node_index, actual[index].node_index) << "keyframe " << index;
    EXPECT_EQ(expected[index].stamp_sec, actual[index].stamp_sec) << "keyframe " << index;
    ASSERT_EQ(expected[index].points_in_base.size(), actual[index].points_in_base.size()) << "keyframe " << index;
    for (std::size_t point_index = 0; point_index < expected[index].points_in_base.size(); ++point_index) {
      EXPECT_EQ(expected[index].points_in_base[point_index], actual[index].points_in_base[point_index])
          << "keyframe " << index << " point " << point_index;
    }
  }
}

}  // namespace

// ---- writing keyframes.bin ----

// The node indices are not 0, 1, 2, ...: a restarted pose graph window skips one.
TEST(KeyframeClouds, RoundTripKeepsNodeIndexStampAndPointsExactly) {
  const std::filesystem::path directory = unique_directory("round_trip");
  std::vector<KeyframeCloud> keyframes = make_keyframes({0, 1, 2, 4, 5}, kEpochStampSec);
  keyframes[2].points_in_base.clear();  // a keyframe without points
  const std::vector<TrajectoryPoint> trajectory = make_trajectory_rows(keyframes);

  write_map_outputs(make_output_parameters(directory, true), keyframes, trajectory);

  expect_same_keyframes(keyframes, read_keyframe_clouds((directory / "keyframes.bin").string()));
  std::filesystem::remove_all(directory);
}

// The default (map_save_keyframe_clouds false) writes exactly what it wrote before: no keyframes.bin.
TEST(KeyframeClouds, NotWrittenByDefault) {
  const std::filesystem::path directory = unique_directory("default_off");
  const std::vector<KeyframeCloud> keyframes = make_keyframes({0, 1, 2}, 10.0);

  write_map_outputs(make_output_parameters(directory, false), keyframes, make_trajectory_rows(keyframes));

  EXPECT_FALSE(std::filesystem::exists(directory / "keyframes.bin"));
  EXPECT_FALSE(std::filesystem::exists(temporary_path(directory, "keyframes.bin")));
  EXPECT_TRUE(std::filesystem::exists(directory / "map.pcd"));
  EXPECT_TRUE(std::filesystem::exists(directory / "trajectory.csv"));
  EXPECT_TRUE(std::filesystem::exists(directory / "map.yaml"));
  std::filesystem::remove_all(directory);
}

TEST(KeyframeClouds, NoTemporaryFileRemainsAfterASuccessfulSave) {
  const std::filesystem::path directory = unique_directory("no_leftover");
  const std::vector<KeyframeCloud> keyframes = make_keyframes({0, 1, 2}, 10.0);

  write_map_outputs(make_output_parameters(directory, true), keyframes, make_trajectory_rows(keyframes));

  for (const char* name : {"map.pcd", "trajectory.csv", "keyframes.bin", "map.yaml"}) {
    EXPECT_FALSE(std::filesystem::exists(temporary_path(directory, name))) << name;
    EXPECT_TRUE(std::filesystem::exists(directory / name)) << name;
  }
  std::filesystem::remove_all(directory);
}

// A save without keyframes.bin moves the one of an older map aside: it no longer belongs to trajectory.csv, but it
// can be a real drive, so it is kept under another name.
TEST(KeyframeClouds, ASaveWithoutKeyframesRenamesAnOldKeyframesBinToStale) {
  const std::filesystem::path directory = unique_directory("set_aside");
  const std::vector<KeyframeCloud> keyframes = make_keyframes({0, 1, 2}, 10.0);
  write_map_outputs(make_output_parameters(directory, true), keyframes, make_trajectory_rows(keyframes));
  const std::string old_content = read_whole_file(directory / "keyframes.bin");

  const MapOutputResult result =
      write_map_outputs(make_output_parameters(directory, false), keyframes, make_trajectory_rows(keyframes));

  EXPECT_FALSE(std::filesystem::exists(directory / "keyframes.bin"));
  const std::vector<std::filesystem::path> stale = stale_files(directory);
  ASSERT_EQ(stale.size(), 1U);
  EXPECT_EQ(old_content, read_whole_file(stale[0]));
  // keyframes.bin.stale-YYYYMMDDTHHMMSSZ
  EXPECT_EQ(stale[0].filename().string().size(), std::string("keyframes.bin.stale-20261203T000000Z").size());
  EXPECT_TRUE(result.warnings.empty());
  for (const char* name : {"map.pcd", "trajectory.csv", "map.yaml"}) {
    EXPECT_TRUE(std::filesystem::exists(directory / name)) << name;
  }
  std::filesystem::remove_all(directory);
}

// Old keyframes.bin files pile up: a second one never replaces the first (same second: "-1" is added).
TEST(KeyframeClouds, EverySetAsideKeepsItsOwnStaleFile) {
  const std::filesystem::path directory = unique_directory("pile_up");
  const std::vector<KeyframeCloud> first_keyframes = make_keyframes({0, 1, 2}, 10.0);
  const std::vector<KeyframeCloud> second_keyframes = make_keyframes({0, 1, 2, 3}, 20.0);
  MapOutputParameters with_keyframes = make_output_parameters(directory, true);
  with_keyframes.stale_name_stamp = kFixedStamp;
  MapOutputParameters without_keyframes = make_output_parameters(directory, false);
  without_keyframes.stale_name_stamp = kFixedStamp;
  write_map_outputs(with_keyframes, first_keyframes, make_trajectory_rows(first_keyframes));
  const std::string first_content = read_whole_file(directory / "keyframes.bin");
  write_map_outputs(without_keyframes, first_keyframes, make_trajectory_rows(first_keyframes));
  write_map_outputs(with_keyframes, second_keyframes, make_trajectory_rows(second_keyframes));
  const std::string second_content = read_whole_file(directory / "keyframes.bin");

  write_map_outputs(without_keyframes, second_keyframes, make_trajectory_rows(second_keyframes));

  const std::filesystem::path base = directory / (std::string("keyframes.bin") + kStaleSuffix + "-" + kFixedStamp);
  EXPECT_EQ(stale_files(directory).size(), 2U);
  EXPECT_EQ(first_content, read_whole_file(base));
  EXPECT_EQ(second_content, read_whole_file(base.string() + "-1"));
  std::filesystem::remove_all(directory);
}

// A save that finds no old keyframes.bin writes no .stale file either.
TEST(KeyframeClouds, NothingIsSetAsideWhenThereIsNoOldKeyframesBin) {
  const std::filesystem::path directory = unique_directory("nothing_to_set_aside");
  const std::vector<KeyframeCloud> keyframes = make_keyframes({0, 1, 2}, 10.0);

  const MapOutputResult result =
      write_map_outputs(make_output_parameters(directory, false), keyframes, make_trajectory_rows(keyframes));

  EXPECT_TRUE(stale_files(directory).empty());
  EXPECT_TRUE(result.warnings.empty());
  std::filesystem::remove_all(directory);
}

// Every stale name is taken (100 names are tried), so the old keyframes.bin cannot be moved aside.
std::filesystem::path make_every_stale_name_taken(const std::filesystem::path& directory) {
  const std::string base = (directory / (std::string("keyframes.bin") + kStaleSuffix + "-" + kFixedStamp)).string();
  for (int attempt = 0; attempt < kMaxStaleNameAttempts; ++attempt) {
    std::ofstream(attempt == 0 ? base : base + "-" + std::to_string(attempt)) << "taken";
  }
  return base;
}

// Without keyframes: a move that fails is a warning only; the new map is in place and the old file stays.
TEST(KeyframeClouds, AFailedSetAsideIsAWarningAndTheSaveSucceeds) {
  const std::filesystem::path directory = unique_directory("set_aside_fails");
  const std::vector<KeyframeCloud> first_keyframes = make_keyframes({0, 1, 2}, 10.0);
  write_map_outputs(make_output_parameters(directory, true), first_keyframes, make_trajectory_rows(first_keyframes));
  const std::string old_content = read_whole_file(directory / "keyframes.bin");
  make_every_stale_name_taken(directory);
  const std::vector<KeyframeCloud> second_keyframes = make_keyframes({0, 1, 2, 3, 4}, 20.0);
  MapOutputParameters parameters = make_output_parameters(directory, false);
  parameters.stale_name_stamp = kFixedStamp;

  const MapOutputResult result = write_map_outputs(parameters, second_keyframes, make_trajectory_rows(second_keyframes));

  EXPECT_EQ(result.warnings.size(), 1U);
  EXPECT_EQ(old_content, read_whole_file(directory / "keyframes.bin"));
  EXPECT_EQ(read_map_metadata((directory / "map.yaml").string()).keyframe_count, 5);
  EXPECT_EQ(read_trajectory_csv((directory / "trajectory.csv").string()).size(), 5U);
  std::filesystem::remove_all(directory);
}

// With keyframes: when the old keyframes.bin cannot be moved aside, the new one is not written, so the old one
// (maybe a real drive) is not overwritten. The map is saved and the warnings say what happened.
TEST(KeyframeClouds, WhenTheOldKeyframesBinCannotBeMovedTheNewOneIsNotWritten) {
  const std::filesystem::path directory = unique_directory("not_overwritten");
  const std::vector<KeyframeCloud> first_keyframes = make_keyframes({0, 1, 2}, 10.0);
  write_map_outputs(make_output_parameters(directory, true), first_keyframes, make_trajectory_rows(first_keyframes));
  const std::string old_content = read_whole_file(directory / "keyframes.bin");
  make_every_stale_name_taken(directory);
  const std::vector<KeyframeCloud> second_keyframes = make_keyframes({0, 1, 2, 3, 4}, 20.0);
  MapOutputParameters parameters = make_output_parameters(directory, true);
  parameters.stale_name_stamp = kFixedStamp;

  const MapOutputResult result = write_map_outputs(parameters, second_keyframes, make_trajectory_rows(second_keyframes));

  EXPECT_EQ(old_content, read_whole_file(directory / "keyframes.bin"));
  EXPECT_FALSE(std::filesystem::exists(temporary_path(directory, "keyframes.bin")));
  ASSERT_EQ(result.warnings.size(), 2U);
  EXPECT_NE(result.warnings[1].find("was not written"), std::string::npos) << result.warnings[1];
  EXPECT_NE(result.warnings[1].find("not overwritten"), std::string::npos) << result.warnings[1];
  EXPECT_EQ(read_map_metadata((directory / "map.yaml").string()).keyframe_count, 5);
  EXPECT_EQ(read_trajectory_csv((directory / "trajectory.csv").string()).size(), 5U);
  std::filesystem::remove_all(directory);
}

// The later stages of one Localizer::save_map ask to keep the file the first stage wrote.
TEST(KeyframeClouds, ALaterStageOfTheSameSaveKeepsTheFileTheFirstStageWrote) {
  const std::filesystem::path directory = unique_directory("keep_existing");
  const std::vector<KeyframeCloud> keyframes = make_keyframes({0, 1, 2}, 10.0);
  write_map_outputs(make_output_parameters(directory, true), keyframes, make_trajectory_rows(keyframes));
  const std::string before = read_whole_file(directory / "keyframes.bin");
  MapOutputParameters later_stage = make_output_parameters(directory, false);
  later_stage.should_keep_existing_keyframe_clouds = true;

  write_map_outputs(later_stage, keyframes, make_trajectory_rows(keyframes));

  EXPECT_EQ(before, read_whole_file(directory / "keyframes.bin"));
  EXPECT_TRUE(stale_files(directory).empty());
  std::filesystem::remove_all(directory);
}

TEST(KeyframeClouds, ASaveWithKeyframesMovesTheOldKeyframesBinToStaleAndWritesTheNewOne) {
  const std::filesystem::path directory = unique_directory("overwrite");
  const std::vector<KeyframeCloud> first_keyframes = make_keyframes({0, 1, 2}, 10.0);
  write_map_outputs(make_output_parameters(directory, true), first_keyframes, make_trajectory_rows(first_keyframes));
  const std::string old_content = read_whole_file(directory / "keyframes.bin");
  const std::vector<KeyframeCloud> second_keyframes = make_keyframes({0, 1, 2, 3, 4}, 20.0);

  const MapOutputResult result = write_map_outputs(make_output_parameters(directory, true), second_keyframes,
                                                   make_trajectory_rows(second_keyframes));

  expect_same_keyframes(second_keyframes, read_keyframe_clouds((directory / "keyframes.bin").string()));
  EXPECT_TRUE(result.warnings.empty());
  ASSERT_EQ(stale_files(directory).size(), 1U);
  EXPECT_EQ(old_content, read_whole_file(stale_files(directory)[0]));
  std::filesystem::remove_all(directory);
}

// keyframes.bin is the optional part: when only its write fails (a directory sits where its temporary file
// goes), the new map is in place, keyframes.bin is left out with a warning, and the old one is set aside.
TEST(KeyframeClouds, AFailedKeyframesWriteKeepsTheNewMapAndDropsKeyframesBinWithAWarning) {
  const std::filesystem::path directory = unique_directory("failed_keyframes");
  const std::vector<KeyframeCloud> first_keyframes = make_keyframes({0, 1, 2}, 10.0);
  write_map_outputs(make_output_parameters(directory, true), first_keyframes, make_trajectory_rows(first_keyframes));
  const std::string old_content = read_whole_file(directory / "keyframes.bin");

  std::filesystem::create_directory(temporary_path(directory, "keyframes.bin"));
  const std::vector<KeyframeCloud> second_keyframes = make_keyframes({0, 1, 2, 3, 4}, 20.0);
  const MapOutputResult result = write_map_outputs(make_output_parameters(directory, true), second_keyframes,
                                                   make_trajectory_rows(second_keyframes));

  EXPECT_EQ(read_map_metadata((directory / "map.yaml").string()).keyframe_count, 5);
  EXPECT_EQ(read_trajectory_csv((directory / "trajectory.csv").string()).size(), 5U);
  EXPECT_FALSE(std::filesystem::exists(directory / "keyframes.bin"));
  ASSERT_EQ(stale_files(directory).size(), 1U);
  EXPECT_EQ(old_content, read_whole_file(stale_files(directory)[0]));
  ASSERT_EQ(result.warnings.size(), 1U);
  EXPECT_NE(result.warnings[0].find("keyframes.bin was not written"), std::string::npos) << result.warnings[0];
  for (const char* name : {"map.pcd", "trajectory.csv", "map.yaml"}) {
    EXPECT_FALSE(std::filesystem::exists(temporary_path(directory, name))) << name;
  }
  std::filesystem::remove_all(directory);
}

// The first save into a directory: the failed keyframes.bin leaves no keyframes.bin and a complete map.
TEST(KeyframeClouds, AFailedKeyframesWriteInANewDirectoryStillLeavesTheMap) {
  const std::filesystem::path directory = unique_directory("failed_keyframes_new");
  std::filesystem::create_directory(temporary_path(directory, "keyframes.bin"));
  const std::vector<KeyframeCloud> keyframes = make_keyframes({0, 1, 2}, 10.0);

  const MapOutputResult result =
      write_map_outputs(make_output_parameters(directory, true), keyframes, make_trajectory_rows(keyframes));

  EXPECT_EQ(result.warnings.size(), 1U);
  EXPECT_FALSE(std::filesystem::exists(directory / "keyframes.bin"));
  EXPECT_EQ(read_map_metadata((directory / "map.yaml").string()).keyframe_count, 3);
  std::filesystem::remove_all(directory);
}

// A failure while writing the map files leaves the previous map and the previous keyframes.bin untouched
// (keyframes.bin is not touched before the map is in place).
TEST(KeyframeClouds, FailedMapYamlWriteKeepsThePreviousKeyframes) {
  const std::filesystem::path directory = unique_directory("failed_yaml");
  const std::vector<KeyframeCloud> first_keyframes = make_keyframes({0, 1, 2}, 10.0);
  write_map_outputs(make_output_parameters(directory, true), first_keyframes, make_trajectory_rows(first_keyframes));
  const std::string before = read_whole_file(directory / "keyframes.bin");

  std::filesystem::create_directory(temporary_path(directory, "map.yaml"));
  const std::vector<KeyframeCloud> second_keyframes = make_keyframes({0, 1, 2, 3, 4}, 20.0);
  EXPECT_THROW(write_map_outputs(make_output_parameters(directory, true), second_keyframes,
                                 make_trajectory_rows(second_keyframes)),
               std::runtime_error);

  EXPECT_EQ(before, read_whole_file(directory / "keyframes.bin"));
  EXPECT_FALSE(std::filesystem::exists(temporary_path(directory, "keyframes.bin")));
  EXPECT_TRUE(stale_files(directory).empty());
  std::filesystem::remove_all(directory);
}

TEST(KeyframeClouds, AFailedSaveWithoutKeyframesKeepsTheOldKeyframesBin) {
  const std::filesystem::path directory = unique_directory("set_aside_after_failure");
  const std::vector<KeyframeCloud> keyframes = make_keyframes({0, 1, 2}, 10.0);
  write_map_outputs(make_output_parameters(directory, true), keyframes, make_trajectory_rows(keyframes));
  std::filesystem::create_directory(temporary_path(directory, "map.yaml"));

  EXPECT_THROW(write_map_outputs(make_output_parameters(directory, false), keyframes, make_trajectory_rows(keyframes)),
               std::runtime_error);

  EXPECT_TRUE(std::filesystem::exists(directory / "keyframes.bin"));
  std::filesystem::remove_all(directory);
}

// A keyframes.bin.tmp left by a killed save (up to 84 MB) is removed by the next save, even one that does not
// write keyframes.bin.
TEST(KeyframeClouds, ALeftoverTemporaryKeyframesFileIsRemovedByTheNextSave) {
  const std::filesystem::path directory = unique_directory("leftover");
  std::ofstream(temporary_path(directory, "keyframes.bin"), std::ios::binary) << "half written";
  const std::vector<KeyframeCloud> keyframes = make_keyframes({0, 1, 2}, 10.0);

  write_map_outputs(make_output_parameters(directory, false), keyframes, make_trajectory_rows(keyframes));

  EXPECT_FALSE(std::filesystem::exists(temporary_path(directory, "keyframes.bin")));
  std::filesystem::remove_all(directory);
}

TEST(KeyframeClouds, TruncatedOrForeignFileIsRejectedWhenRead) {
  const std::filesystem::path directory = unique_directory("truncated");
  const std::vector<KeyframeCloud> keyframes = make_keyframes({0, 1, 2}, 10.0);
  write_map_outputs(make_output_parameters(directory, true), keyframes, make_trajectory_rows(keyframes));
  const std::string content = read_whole_file(directory / "keyframes.bin");

  const std::filesystem::path truncated = directory / "truncated.bin";
  std::ofstream(truncated, std::ios::binary) << content.substr(0, content.size() - 5);
  const std::filesystem::path foreign = directory / "foreign.bin";
  std::ofstream(foreign, std::ios::binary) << "not a keyframe file at all";

  EXPECT_THROW(read_keyframe_clouds(truncated.string()), std::runtime_error);
  EXPECT_THROW(read_keyframe_clouds(foreign.string()), std::runtime_error);
  std::filesystem::remove_all(directory);
}

// ---- pairing trajectory.csv with keyframes.bin ----

// What the row-order numbering of read_trajectory_csv does after a skipped node index. This is the existing
// behavior; the test records it so that nobody pairs the two files by position again.
TEST(TrajectoryMatch, RowOrderNumberingDoesNotFollowTheKeyframeNodeIndex) {
  const std::filesystem::path directory = unique_directory("row_order");
  const std::vector<KeyframeCloud> keyframes = make_keyframes({0, 1, 3, 4}, kEpochStampSec);
  write_trajectory_csv((directory / "trajectory.csv").string(), make_trajectory_rows(keyframes));

  const std::vector<TrajectoryPoint> read_back = read_trajectory_csv((directory / "trajectory.csv").string());

  ASSERT_EQ(read_back.size(), 4U);
  EXPECT_EQ(read_back[2].node_index, 2);  // the keyframe of this row has node index 3
  EXPECT_EQ(read_back[3].node_index, 3);  // ... and this one 4
  // build_map_points looks poses up by node index: keyframe 3 would be put at the pose of the row of keyframe 4,
  // and keyframe 4 would have no pose at all.
  EXPECT_DOUBLE_EQ(read_back[3].map_to_base.translation().x(), 40.0);
  EXPECT_EQ(build_map_points(keyframes, read_back, 0.2).size(), 3U * 3U);  // 4 keyframes of 3 points: one is lost
  std::filesystem::remove_all(directory);
}

TEST(TrajectoryMatch, MatchesByStampAndTakesTheNodeIndexFromTheKeyframe) {
  const std::filesystem::path directory = unique_directory("match_gap");
  const std::vector<KeyframeCloud> keyframes = make_keyframes({0, 1, 3, 4}, kEpochStampSec);
  write_trajectory_csv((directory / "trajectory.csv").string(), make_trajectory_rows(keyframes));
  const std::vector<TrajectoryPoint> read_back = read_trajectory_csv((directory / "trajectory.csv").string());

  const TrajectoryMatch match = match_trajectory_to_keyframes(keyframes, read_back, kDefaultStampToleranceSec);

  EXPECT_TRUE(match.is_complete()) << describe_trajectory_mismatch(match);
  ASSERT_EQ(match.trajectory.size(), 4U);
  for (std::size_t row = 0; row < match.trajectory.size(); ++row) {
    EXPECT_EQ(match.trajectory[row].node_index, keyframes[row].node_index);
    EXPECT_DOUBLE_EQ(match.trajectory[row].map_to_base.translation().x(), 10.0 * keyframes[row].node_index);
  }
  EXPECT_EQ(build_map_points(keyframes, match.trajectory, 0.2).size(), 4U * 3U);
  EXPECT_EQ(describe_trajectory_mismatch(match), "");
  std::filesystem::remove_all(directory);
}

TEST(TrajectoryMatch, DoesNotDependOnTheOrderOfTheRowsOrTheKeyframes) {
  std::vector<KeyframeCloud> keyframes = make_keyframes({0, 1, 2, 3}, 10.0);
  std::vector<TrajectoryPoint> trajectory = make_trajectory_rows(keyframes);
  std::swap(trajectory[0], trajectory[3]);
  std::swap(keyframes[1], keyframes[2]);

  const TrajectoryMatch match = match_trajectory_to_keyframes(keyframes, trajectory, kDefaultStampToleranceSec);

  EXPECT_TRUE(match.is_complete());
  ASSERT_EQ(match.trajectory.size(), 4U);
  for (const TrajectoryPoint& point : match.trajectory) {
    EXPECT_DOUBLE_EQ(point.map_to_base.translation().x(), 10.0 * point.node_index);
  }
}

// A row that is missing (make_trajectory leaves a keyframe without a pose out, or the file was edited):
// the keyframe after it must not be given the pose of its neighbour.
TEST(TrajectoryMatch, ASkippedRowIsDetectedAndLaterKeyframesKeepTheirOwnPose) {
  const std::vector<KeyframeCloud> keyframes = make_keyframes({0, 1, 2, 3, 4}, kEpochStampSec);
  std::vector<TrajectoryPoint> trajectory = make_trajectory_rows(keyframes);
  trajectory.erase(trajectory.begin() + 2);

  const TrajectoryMatch match = match_trajectory_to_keyframes(keyframes, trajectory, kDefaultStampToleranceSec);

  EXPECT_FALSE(match.is_complete());
  EXPECT_EQ(match.unmatched_keyframe_positions, (std::vector<std::size_t>{2}));
  EXPECT_TRUE(match.unmatched_trajectory_rows.empty());
  ASSERT_EQ(match.trajectory.size(), 4U);
  for (const TrajectoryPoint& point : match.trajectory) {
    EXPECT_DOUBLE_EQ(point.map_to_base.translation().x(), 10.0 * point.node_index);
  }
  EXPECT_NE(describe_trajectory_mismatch(match).find("1 keyframe(s) without a trajectory row"), std::string::npos)
      << describe_trajectory_mismatch(match);
}

TEST(TrajectoryMatch, ARowWithoutAKeyframeIsDetected) {
  const std::vector<KeyframeCloud> keyframes = make_keyframes({0, 1, 2}, 10.0);
  std::vector<TrajectoryPoint> trajectory = make_trajectory_rows(keyframes);
  TrajectoryPoint stray;
  stray.stamp_sec = 500.0;
  trajectory.push_back(stray);

  const TrajectoryMatch match = match_trajectory_to_keyframes(keyframes, trajectory, kDefaultStampToleranceSec);

  EXPECT_FALSE(match.is_complete());
  EXPECT_TRUE(match.unmatched_keyframe_positions.empty());
  EXPECT_EQ(match.unmatched_trajectory_rows, (std::vector<std::size_t>{3}));
  EXPECT_EQ(match.trajectory.size(), 3U);
}

// A trajectory.csv of another drive (or an old one next to a new keyframes.bin) matches nothing.
TEST(TrajectoryMatch, ATrajectoryOfAnotherDriveMatchesNothing) {
  const std::vector<KeyframeCloud> keyframes = make_keyframes({0, 1, 2}, 10.0);
  const std::vector<TrajectoryPoint> other = make_trajectory_rows(make_keyframes({0, 1, 2}, 7000.0));

  const TrajectoryMatch match = match_trajectory_to_keyframes(keyframes, other, kDefaultStampToleranceSec);

  EXPECT_FALSE(match.is_complete());
  EXPECT_EQ(match.unmatched_keyframe_positions.size(), 3U);
  EXPECT_EQ(match.unmatched_trajectory_rows.size(), 3U);
  EXPECT_TRUE(match.trajectory.empty());
}

TEST(TrajectoryMatch, KeyframesCloserThanTheToleranceAreNeverGuessed) {
  std::vector<KeyframeCloud> keyframes = make_keyframes({0, 1}, 10.0);
  keyframes[1].stamp_sec = keyframes[0].stamp_sec + 0.004;
  std::vector<TrajectoryPoint> trajectory = make_trajectory_rows(keyframes);

  const TrajectoryMatch match = match_trajectory_to_keyframes(keyframes, trajectory, kDefaultStampToleranceSec);

  EXPECT_FALSE(match.is_complete());
  EXPECT_TRUE(match.trajectory.empty());
  EXPECT_EQ(match.unmatched_keyframe_positions.size(), 2U);
  EXPECT_EQ(match.unmatched_trajectory_rows.size(), 2U);
}

TEST(TrajectoryMatch, TwoRowsOfTheSameKeyframeAreBothRejected) {
  const std::vector<KeyframeCloud> keyframes = make_keyframes({0, 1, 2}, 10.0);
  std::vector<TrajectoryPoint> trajectory = make_trajectory_rows(keyframes);
  trajectory.push_back(trajectory[1]);

  const TrajectoryMatch match = match_trajectory_to_keyframes(keyframes, trajectory, kDefaultStampToleranceSec);

  EXPECT_FALSE(match.is_complete());
  EXPECT_EQ(match.unmatched_keyframe_positions, (std::vector<std::size_t>{1}));
  EXPECT_EQ(match.unmatched_trajectory_rows, (std::vector<std::size_t>{1, 3}));
}

TEST(TrajectoryMatch, NonFiniteStampsNeverMatch) {
  std::vector<KeyframeCloud> keyframes = make_keyframes({0, 1, 2}, 10.0);
  std::vector<TrajectoryPoint> trajectory = make_trajectory_rows(keyframes);
  keyframes[0].stamp_sec = std::numeric_limits<double>::quiet_NaN();
  trajectory[2].stamp_sec = std::numeric_limits<double>::infinity();

  const TrajectoryMatch match = match_trajectory_to_keyframes(keyframes, trajectory, kDefaultStampToleranceSec);

  EXPECT_FALSE(match.is_complete());
  EXPECT_EQ(match.unmatched_keyframe_positions, (std::vector<std::size_t>{0, 2}));
  EXPECT_EQ(match.unmatched_trajectory_rows, (std::vector<std::size_t>{0, 2}));
}

// The tolerance is inclusive, and the default (0.01 s) is the resolution of trajectory.csv for Unix-time stamps.
TEST(TrajectoryMatch, TheToleranceIsInclusiveAndTheDefaultIsTheCsvResolution) {
  EXPECT_DOUBLE_EQ(kDefaultStampToleranceSec, kTrajectoryCsvStampResolutionSec);
  const std::vector<KeyframeCloud> keyframes = make_keyframes({0}, 100.0);
  std::vector<TrajectoryPoint> trajectory = make_trajectory_rows(keyframes);

  trajectory[0].stamp_sec = 100.0 + 0.0099;
  EXPECT_TRUE(match_trajectory_to_keyframes(keyframes, trajectory).is_complete());
  trajectory[0].stamp_sec = 100.0 - 0.0099;
  EXPECT_TRUE(match_trajectory_to_keyframes(keyframes, trajectory).is_complete());
  trajectory[0].stamp_sec = 100.0 + 0.0101;
  EXPECT_FALSE(match_trajectory_to_keyframes(keyframes, trajectory).is_complete());
  trajectory[0].stamp_sec = 100.0 - 0.0101;
  EXPECT_FALSE(match_trajectory_to_keyframes(keyframes, trajectory).is_complete());
  // Exactly representable in binary, so that the difference is exactly the tolerance.
  trajectory[0].stamp_sec = 100.0 + 0.0625;
  EXPECT_TRUE(match_trajectory_to_keyframes(keyframes, trajectory, 0.0625).is_complete());
  EXPECT_FALSE(match_trajectory_to_keyframes(keyframes, trajectory, 0.0624).is_complete());
}

// Keyframes one second apart (the least the time trigger gives) are never confused at the default tolerance.
TEST(TrajectoryMatch, KeyframesOneSecondApartAreNotConfusedAtTheDefaultTolerance) {
  const std::vector<KeyframeCloud> keyframes = make_keyframes({0, 1, 2}, 100.0);
  std::vector<TrajectoryPoint> trajectory = make_trajectory_rows(keyframes);
  for (TrajectoryPoint& point : trajectory) point.stamp_sec += 0.009;

  const TrajectoryMatch match = match_trajectory_to_keyframes(keyframes, trajectory);

  EXPECT_TRUE(match.is_complete());
  ASSERT_EQ(match.trajectory.size(), 3U);
  for (const TrajectoryPoint& point : match.trajectory) {
    EXPECT_DOUBLE_EQ(point.map_to_base.translation().x(), 10.0 * point.node_index);
  }
}

TEST(TrajectoryMatch, EmptyInputsMatchCompletely) {
  EXPECT_TRUE(match_trajectory_to_keyframes({}, {}, kDefaultStampToleranceSec).is_complete());
}

TEST(TrajectoryMatch, InvalidToleranceIsRejected) {
  EXPECT_THROW(match_trajectory_to_keyframes({}, {}, -0.001), std::invalid_argument);
  EXPECT_THROW(match_trajectory_to_keyframes({}, {}, std::numeric_limits<double>::quiet_NaN()),
               std::invalid_argument);
  EXPECT_THROW(match_trajectory_to_keyframes({}, {}, std::numeric_limits<double>::infinity()),
               std::invalid_argument);
}

// trajectory.csv keeps 12 significant digits, so a Unix-time stamp loses everything below 0.01 s. The stamp
// .125 is the worst case: it moves by 0.005 s (plus the representation error of a double near 1.7e9, about
// 1e-7 s). A tolerance of exactly 0.005 s, the initial value of the Issue, has no margin there.
TEST(TrajectoryMatch, EpochStampsMoveByHalfTheCsvResolutionSoTheToleranceNeedsAMargin) {
  const std::filesystem::path directory = unique_directory("epoch_stamps");
  KeyframeCloud keyframe;
  keyframe.stamp_sec = 1764000000.125;
  const std::vector<KeyframeCloud> keyframes{keyframe};
  write_trajectory_csv((directory / "trajectory.csv").string(), make_trajectory_rows(keyframes));
  const std::vector<TrajectoryPoint> read_back = read_trajectory_csv((directory / "trajectory.csv").string());
  ASSERT_EQ(read_back.size(), 1U);

  const double difference_sec = std::abs(read_back[0].stamp_sec - keyframe.stamp_sec);

  EXPECT_NEAR(difference_sec, kTrajectoryCsvStampResolutionSec / 2.0, 1e-6);
  EXPECT_TRUE(match_trajectory_to_keyframes(keyframes, read_back, kDefaultStampToleranceSec).is_complete());
  std::filesystem::remove_all(directory);
}
