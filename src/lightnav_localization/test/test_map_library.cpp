// The saved maps next to the active map (Issue #134): names, unique directories, copies and the install that
// moves the active map aside instead of deleting it.

#include <gtest/gtest.h>

#include <chrono>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>

#include "lightnav_localization/map_library.hpp"

using namespace lightnav_localization;

namespace {

class MapLibraryTest : public ::testing::Test {
 protected:
  void SetUp() override {
    const auto unique = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
    root_directory_ = std::filesystem::temp_directory_path() / ("lightnav_map_library_" + unique);
    std::filesystem::create_directories(root_directory_);
    active_map_directory_ = root_directory_ / "map";
    saved_maps_directory_ = root_directory_ / "maps";
    std::filesystem::create_directories(saved_maps_directory_);
  }

  void TearDown() override {
    std::error_code ignored;
    std::filesystem::remove_all(root_directory_, ignored);
  }

  static void write_file(const std::filesystem::path& file_path, const std::string& contents) {
    std::filesystem::create_directories(file_path.parent_path());
    std::ofstream stream(file_path, std::ios::binary);
    stream << contents;
  }

  static std::string read_file(const std::filesystem::path& file_path) {
    std::ifstream stream(file_path, std::ios::binary);
    std::stringstream buffer;
    buffer << stream.rdbuf();
    return buffer.str();
  }

  // A map directory with the four files a save writes, each holding `tag`.
  static void write_map(const std::filesystem::path& directory, const std::string& tag) {
    for (const char* name : {"map.pcd", "trajectory.csv", "map.yaml", "keyframes.bin"}) {
      write_file(directory / name, tag + ":" + name);
    }
  }

  std::filesystem::path root_directory_;
  std::filesystem::path active_map_directory_;
  std::filesystem::path saved_maps_directory_;
};

std::tm make_local_time(int year, int month, int day, int hour, int minute) {
  std::tm time{};
  time.tm_year = year - 1900;
  time.tm_mon = month - 1;
  time.tm_mday = day;
  time.tm_hour = hour;
  time.tm_min = minute;
  return time;
}

}  // namespace

TEST(SavedMapName, AcceptsLettersDigitsHyphenAndUnderscore) {
  EXPECT_EQ(describe_invalid_saved_map_name("course_A-2"), "");
  EXPECT_EQ(describe_invalid_saved_map_name(std::string(kMaximumSavedMapNameLength, 'a')), "");
}

TEST(SavedMapName, RefusesEmptyTooLongAndOtherCharacters) {
  EXPECT_NE(describe_invalid_saved_map_name(""), "");
  EXPECT_NE(describe_invalid_saved_map_name(std::string(kMaximumSavedMapNameLength + 1, 'a')), "");
  for (const char* name : {".", "..", "a/b", "../map", "a b", "map.old", "地図", "a\\b", "-\n"}) {
    EXPECT_NE(describe_invalid_saved_map_name(name), "") << name;
  }
}

TEST(SavedMapName, TimestampNameIsMapYearMonthDayHourMinute) {
  EXPECT_EQ(make_timestamp_map_name(make_local_time(2026, 12, 3, 9, 5)), "map-20261203-0905");
  EXPECT_EQ(describe_invalid_saved_map_name(make_timestamp_map_name_now()), "");
}

TEST(SavedMapsDirectory, DefaultsToMapsNextToTheActiveMapEvenWithATrailingSlash) {
  EXPECT_EQ(resolve_saved_maps_directory("", normalize_directory("/data/map")), std::filesystem::path("/data/maps"));
  EXPECT_EQ(resolve_saved_maps_directory("", normalize_directory("/data/map/")), std::filesystem::path("/data/maps"));
  EXPECT_EQ(resolve_saved_maps_directory("/elsewhere/maps", normalize_directory("/data/map")),
            std::filesystem::path("/elsewhere/maps"));
  EXPECT_EQ(normalize_directory("/data/map//"), std::filesystem::path("/data/map"));
}

TEST_F(MapLibraryTest, UniqueDirectoryAddsANumberWhenTheNameIsTaken) {
  const auto first = create_unique_saved_map_directory(saved_maps_directory_, "map-20261203-0905");
  const auto second = create_unique_saved_map_directory(saved_maps_directory_, "map-20261203-0905");
  const auto third = create_unique_saved_map_directory(saved_maps_directory_, "map-20261203-0905");
  EXPECT_EQ(first, saved_maps_directory_ / "map-20261203-0905");
  EXPECT_EQ(second, saved_maps_directory_ / "map-20261203-0905-2");
  EXPECT_EQ(third, saved_maps_directory_ / "map-20261203-0905-3");
  EXPECT_TRUE(std::filesystem::is_directory(third));
}

TEST_F(MapLibraryTest, UniqueDirectoryCreatesTheSavedMapsDirectory) {
  const std::filesystem::path missing = root_directory_ / "not_yet" / "maps";
  const auto created = create_unique_saved_map_directory(missing, "map-20261203-0905");
  EXPECT_TRUE(std::filesystem::is_directory(created));
}

TEST_F(MapLibraryTest, NamedDirectoryRefusesATakenOrInvalidName) {
  std::filesystem::path created;
  std::string error;
  ASSERT_TRUE(create_named_saved_map_directory(saved_maps_directory_, "course", created, error)) << error;
  EXPECT_EQ(created, saved_maps_directory_ / "course");
  write_file(created / "map.pcd", "kept");

  EXPECT_FALSE(create_named_saved_map_directory(saved_maps_directory_, "course", created, error));
  EXPECT_NE(error.find("already exists"), std::string::npos) << error;
  EXPECT_EQ(read_file(saved_maps_directory_ / "course" / "map.pcd"), "kept");

  EXPECT_FALSE(create_named_saved_map_directory(saved_maps_directory_, "../map", created, error));
  EXPECT_FALSE(std::filesystem::exists(root_directory_ / "map"));
}

TEST_F(MapLibraryTest, CopyMapDirectoryCopiesEveryFile) {
  write_map(saved_maps_directory_ / "course", "course");
  const auto destination = create_unique_saved_map_directory(saved_maps_directory_, "copy");
  std::string error;
  ASSERT_TRUE(copy_map_directory(saved_maps_directory_ / "course", destination, error)) << error;
  for (const char* name : {"map.pcd", "trajectory.csv", "map.yaml", "keyframes.bin"}) {
    EXPECT_EQ(read_file(destination / name), std::string("course:") + name);
  }
  EXPECT_FALSE(copy_map_directory(saved_maps_directory_ / "missing", destination, error));
}

TEST_F(MapLibraryTest, InstallMovesTheActiveMapAsideAndPutsTheNewOneInPlace) {
  write_map(active_map_directory_, "old");
  write_map(saved_maps_directory_ / ".staging", "new");
  std::filesystem::path replaced;
  std::string error;
  ASSERT_TRUE(install_map_directory(saved_maps_directory_ / ".staging", active_map_directory_, saved_maps_directory_,
                                    "map-20261203-0905", replaced, error))
      << error;
  EXPECT_EQ(replaced, saved_maps_directory_ / "map-20261203-0905-replaced");
  EXPECT_EQ(read_file(active_map_directory_ / "map.pcd"), "new:map.pcd");
  EXPECT_EQ(read_file(active_map_directory_ / "keyframes.bin"), "new:keyframes.bin");
  EXPECT_EQ(read_file(replaced / "map.pcd"), "old:map.pcd");
  EXPECT_EQ(read_file(replaced / "keyframes.bin"), "old:keyframes.bin");
  EXPECT_FALSE(std::filesystem::exists(saved_maps_directory_ / ".staging"));
}

TEST_F(MapLibraryTest, InstallWithoutAnActiveMapMovesNothingAside) {
  write_map(saved_maps_directory_ / ".staging", "new");
  std::filesystem::path replaced = "not cleared";
  std::string error;
  ASSERT_TRUE(install_map_directory(saved_maps_directory_ / ".staging", active_map_directory_, saved_maps_directory_,
                                    "map-20261203-0905", replaced, error))
      << error;
  EXPECT_TRUE(replaced.empty());
  EXPECT_EQ(read_file(active_map_directory_ / "map.pcd"), "new:map.pcd");
}

TEST_F(MapLibraryTest, InstallNeverReusesATakenReplacedName) {
  write_map(saved_maps_directory_ / "map-20261203-0905-replaced", "someone");
  write_map(active_map_directory_, "old");
  write_map(saved_maps_directory_ / ".staging", "new");
  std::filesystem::path replaced;
  std::string error;
  ASSERT_TRUE(install_map_directory(saved_maps_directory_ / ".staging", active_map_directory_, saved_maps_directory_,
                                    "map-20261203-0905", replaced, error))
      << error;
  EXPECT_EQ(replaced, saved_maps_directory_ / "map-20261203-0905-replaced-2");
  EXPECT_EQ(read_file(saved_maps_directory_ / "map-20261203-0905-replaced" / "map.pcd"), "someone:map.pcd");
  EXPECT_EQ(read_file(replaced / "map.pcd"), "old:map.pcd");
}

TEST_F(MapLibraryTest, InstallOfAMissingNewMapKeepsTheActiveMap) {
  write_map(active_map_directory_, "old");
  std::filesystem::path replaced;
  std::string error;
  EXPECT_FALSE(install_map_directory(saved_maps_directory_ / "missing", active_map_directory_, saved_maps_directory_,
                                     "map-20261203-0905", replaced, error));
  EXPECT_FALSE(error.empty());
  EXPECT_EQ(read_file(active_map_directory_ / "map.pcd"), "old:map.pcd");
}

TEST_F(MapLibraryTest, SyncDirectoryTreeFlushesSubdirectoriesAndSkipsSymbolicLinks) {
  write_map(saved_maps_directory_ / ".staging", "new");
  write_file(saved_maps_directory_ / ".staging" / "keyframe_clouds" / "000001.pcd", "cloud");
  // A dangling link: following it would fail, and what a link points to is not part of the map.
  std::filesystem::create_symlink(root_directory_ / "nowhere", saved_maps_directory_ / ".staging" / "link");
  std::string error;
  EXPECT_TRUE(sync_directory_tree(saved_maps_directory_ / ".staging", error)) << error;
  EXPECT_TRUE(error.empty()) << error;
}

TEST_F(MapLibraryTest, SyncDirectoryTreeRefusesAMissingDirectoryOrAFile) {
  std::string error;
  EXPECT_FALSE(sync_directory_tree(saved_maps_directory_ / "missing", error));
  EXPECT_NE(error.find("does not exist"), std::string::npos) << error;
  write_file(saved_maps_directory_ / "file", "not a directory");
  error.clear();
  EXPECT_FALSE(sync_directory_tree(saved_maps_directory_ / "file", error));
  EXPECT_FALSE(error.empty());
}

TEST_F(MapLibraryTest, InstallThatCannotMoveTheActiveMapAsideKeepsBothMaps) {
  // A regular file where the active map directory should be: renaming it onto the empty "-replaced" directory
  // fails (EISDIR), like a rename across file systems would (EXDEV).
  write_file(active_map_directory_, "a file, not a map directory");
  write_map(saved_maps_directory_ / ".staging", "new");
  std::filesystem::path replaced = "not cleared";
  std::string error;
  EXPECT_FALSE(install_map_directory(saved_maps_directory_ / ".staging", active_map_directory_, saved_maps_directory_,
                                     "map-20261203-0905", replaced, error));
  EXPECT_NE(error.find("cannot move the active map"), std::string::npos) << error;
  EXPECT_TRUE(replaced.empty());
  EXPECT_EQ(read_file(active_map_directory_), "a file, not a map directory");
  EXPECT_EQ(read_file(saved_maps_directory_ / ".staging" / "map.pcd"), "new:map.pcd");
  EXPECT_FALSE(std::filesystem::exists(saved_maps_directory_ / "map-20261203-0905-replaced"));
}
