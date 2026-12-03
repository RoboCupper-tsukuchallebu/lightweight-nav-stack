// Issue #134: ~/save_map_with_options (a name, or overwrite with the old map moved aside) and ~/use_map.
// ~/save_map and the stop-time save into data/maps are covered in test_localization_node.cpp.

#include <lightnav_msgs/srv/save_map.hpp>
#include <lightnav_msgs/srv/use_map.hpp>

#include "lightnav_localization/map_library.hpp"
#include "localization_node_test_fixture.hpp"

using SaveMap = lightnav_msgs::srv::SaveMap;
using UseMap = lightnav_msgs::srv::UseMap;

namespace {

std::string read_whole_file(const std::filesystem::path& file_path) {
  std::ifstream stream(file_path, std::ios::binary);
  std::stringstream buffer;
  buffer << stream.rdbuf();
  return buffer.str();
}

std::vector<std::filesystem::path> directories_in(const std::filesystem::path& parent) {
  std::vector<std::filesystem::path> directories;
  std::error_code error;
  for (const auto& entry : std::filesystem::directory_iterator(parent, error)) {
    if (entry.is_directory()) directories.push_back(entry.path());
  }
  std::sort(directories.begin(), directories.end());
  return directories;
}

std::vector<std::filesystem::path> directories_ending_with(const std::filesystem::path& parent,
                                                           const std::string& suffix) {
  std::vector<std::filesystem::path> matching;
  for (const auto& directory : directories_in(parent)) {
    const std::string name = directory.filename().string();
    if (name.size() >= suffix.size() && name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0) {
      matching.push_back(directory);
    }
  }
  return matching;
}

}  // namespace

class LocalizationNodeSavedMapsTest : public LocalizationNodeTest {
 protected:
  void create_node_with_saved_map_clients(const rclcpp::NodeOptions& options) {
    create_node(options);
    save_map_with_options_client_ = helper_->create_client<SaveMap>("/localization_node/save_map_with_options");
    use_map_client_ = helper_->create_client<UseMap>("/localization_node/use_map");
  }

  void TearDown() override {
    save_map_with_options_client_.reset();
    use_map_client_.reset();
    LocalizationNodeTest::TearDown();
  }

  template <typename Service>
  std::shared_ptr<typename Service::Response> call(const typename rclcpp::Client<Service>::SharedPtr& client,
                                                   std::shared_ptr<typename Service::Request> request) {
    auto future = client->async_send_request(request);
    const auto end = std::chrono::steady_clock::now() + 10000ms;
    while (future.wait_for(0ms) != std::future_status::ready && std::chrono::steady_clock::now() < end) {
      executor_.spin_some(10ms);
    }
    if (future.wait_for(0ms) != std::future_status::ready) return nullptr;
    return future.get();
  }

  std::shared_ptr<SaveMap::Response> call_save_map_with_options(const std::string& name, bool should_overwrite) {
    auto request = std::make_shared<SaveMap::Request>();
    request->name = name;
    request->overwrite = should_overwrite;
    return call<SaveMap>(save_map_with_options_client_, request);
  }

  std::shared_ptr<UseMap::Response> call_use_map(const std::string& name) {
    auto request = std::make_shared<UseMap::Request>();
    request->name = name;
    return call<UseMap>(use_map_client_, request);
  }

  // Mapping into temp_directory_/map (the active map directory) with the saved maps in temp_directory_/maps.
  void start_mapping_and_drive() {
    create_node_with_saved_map_clients(make_mapping_options(active_directory()));
    bring_up();
    drive_mapping_forward();
    ASSERT_GT(odom_count_, 0) << last_status_.last_error;
  }

  std::filesystem::path active_directory() const { return temp_directory_ / "map"; }
  std::filesystem::path maps_directory() const { return temp_directory_ / "maps"; }

  // A map directory that is not a real map: its files only say which one it is.
  static void write_placeholder_map(const std::filesystem::path& directory, const std::string& tag) {
    std::filesystem::create_directories(directory);
    for (const char* name : {"map.pcd", "trajectory.csv", "map.yaml"}) {
      std::ofstream(directory / name) << tag << ":" << name;
    }
  }

  // A real map of the synthetic world in `directory`, sampled with `sample_spacing_m`.
  void write_real_map(const std::filesystem::path& directory, double sample_spacing_m) const {
    std::filesystem::create_directories(directory);
    write_pcd((directory / "map.pcd").string(), world_->sample_map(sample_spacing_m), PcdEncoding::kBinary);
    std::filesystem::copy_file(map_yaml_, directory / "map.yaml");
  }

  rclcpp::Client<SaveMap>::SharedPtr save_map_with_options_client_;
  rclcpp::Client<UseMap>::SharedPtr use_map_client_;
};

TEST_F(LocalizationNodeSavedMapsTest, ANamedSaveWritesThatDirectoryAndATakenNameIsRefused) {
  start_mapping_and_drive();

  const auto response = call_save_map_with_options("course_A", false);
  ASSERT_NE(response, nullptr);
  ASSERT_TRUE(response->success) << response->message;
  EXPECT_EQ(std::filesystem::path(response->saved_directory), maps_directory() / "course_A");
  for (const char* name : {"map.pcd", "trajectory.csv", "map.yaml"}) {
    EXPECT_TRUE(std::filesystem::is_regular_file(maps_directory() / "course_A" / name)) << name;
  }
  EXPECT_FALSE(std::filesystem::exists(active_directory()));
  const std::string saved_map = read_whole_file(maps_directory() / "course_A" / "map.pcd");

  const auto again = call_save_map_with_options("course_A", false);
  ASSERT_NE(again, nullptr);
  EXPECT_FALSE(again->success);
  EXPECT_NE(again->message.find("already exists"), std::string::npos) << again->message;
  EXPECT_EQ(read_whole_file(maps_directory() / "course_A" / "map.pcd"), saved_map);

  // The recording stopped with the first save: another name gets a copy of that map, not a new optimisation.
  const auto copy = call_save_map_with_options("course_B", false);
  ASSERT_NE(copy, nullptr);
  ASSERT_TRUE(copy->success) << copy->message;
  EXPECT_NE(copy->message.find("copied"), std::string::npos) << copy->message;
  EXPECT_EQ(read_whole_file(maps_directory() / "course_B" / "map.pcd"), saved_map);
}

TEST_F(LocalizationNodeSavedMapsTest, InvalidNamesAndANameWithOverwriteAreRefusedWithoutWritingAnything) {
  create_node_with_saved_map_clients(make_mapping_options(active_directory()));
  bring_up();
  const std::vector<std::string> invalid_names{"../map", "a b", "map.old",
                                                std::string(kMaximumSavedMapNameLength + 1, 'a')};
  for (const std::string& name : invalid_names) {
    const auto response = call_save_map_with_options(name, false);
    ASSERT_NE(response, nullptr);
    EXPECT_FALSE(response->success) << name;
    EXPECT_TRUE(response->saved_directory.empty()) << name;
  }
  const auto named_overwrite = call_save_map_with_options("course", true);
  ASSERT_NE(named_overwrite, nullptr);
  EXPECT_FALSE(named_overwrite->success);
  EXPECT_NE(named_overwrite->message.find("name must be empty"), std::string::npos) << named_overwrite->message;
  EXPECT_FALSE(std::filesystem::exists(maps_directory()));
  EXPECT_FALSE(std::filesystem::exists(active_directory()));
}

TEST_F(LocalizationNodeSavedMapsTest, OverwriteMovesTheActiveMapAsideAndWritesTheActiveDirectory) {
  write_placeholder_map(active_directory(), "previous");
  start_mapping_and_drive();

  const auto response = call_save_map_with_options("", true);
  ASSERT_NE(response, nullptr);
  ASSERT_TRUE(response->success) << response->message;
  EXPECT_EQ(std::filesystem::path(response->saved_directory), active_directory());
  const MapMetadata metadata = read_map_metadata((active_directory() / "map.yaml").string());
  EXPECT_GT(metadata.keyframe_count, 0);
  EXPECT_FALSE(read_pcd((active_directory() / "map.pcd").string()).empty());

  const auto replaced = directories_ending_with(maps_directory(), "-replaced");
  ASSERT_EQ(replaced.size(), 1U);
  EXPECT_EQ(replaced.front().filename().string().rfind("map-", 0), 0U) << replaced.front();
  EXPECT_EQ(read_whole_file(replaced.front() / "map.pcd"), "previous:map.pcd");
  EXPECT_NE(response->message.find(replaced.front().string()), std::string::npos) << response->message;
  // The hidden directory the save was written into became the active map: nothing else is left.
  EXPECT_EQ(directories_in(maps_directory()), replaced);
}

TEST_F(LocalizationNodeSavedMapsTest, OverwriteAfterASaveCopiesTheSavedMapIntoTheActiveDirectory) {
  start_mapping_and_drive();
  const auto first = call_save_map();
  ASSERT_NE(first, nullptr);
  ASSERT_TRUE(first->success) << first->message;
  const std::filesystem::path saved_directory = only_saved_map_directory();
  ASSERT_FALSE(saved_directory.empty());

  const auto overwrite = call_save_map_with_options("", true);
  ASSERT_NE(overwrite, nullptr);
  ASSERT_TRUE(overwrite->success) << overwrite->message;
  EXPECT_NE(overwrite->message.find("copied"), std::string::npos) << overwrite->message;
  EXPECT_NE(overwrite->message.find("no previous map"), std::string::npos) << overwrite->message;
  for (const char* name : {"map.pcd", "trajectory.csv", "map.yaml"}) {
    EXPECT_EQ(read_whole_file(active_directory() / name), read_whole_file(saved_directory / name)) << name;
  }
  // The saved map stays where it was.
  EXPECT_EQ(only_saved_map_directory(), saved_directory);
}

TEST_F(LocalizationNodeSavedMapsTest, UseMapIsRefusedInMappingMode) {
  write_placeholder_map(maps_directory() / "course", "course");
  create_node_with_saved_map_clients(make_mapping_options(active_directory()));
  bring_up();
  const auto response = call_use_map("course");
  ASSERT_NE(response, nullptr);
  EXPECT_FALSE(response->success);
  EXPECT_NE(response->message.find("mapping mode"), std::string::npos) << response->message;
  EXPECT_FALSE(std::filesystem::exists(active_directory()));
}

TEST_F(LocalizationNodeSavedMapsTest, UseMapPutsTheSavedMapInPlaceMovesTheOldOneAsideAndReloads) {
  write_real_map(active_directory(), 0.2);
  write_real_map(maps_directory() / "course", 0.5);  // fewer points than the active map
  const std::size_t course_point_count = read_pcd((maps_directory() / "course" / "map.pcd").string()).size();
  const std::string previous_map = read_whole_file(active_directory() / "map.pcd");
  create_node_with_saved_map_clients(make_options((active_directory() / "map.pcd").string(),
                                                  (active_directory() / "map.yaml").string()));
  bring_up();

  const auto response = call_use_map("course");
  ASSERT_NE(response, nullptr);
  ASSERT_TRUE(response->success) << response->message;
  EXPECT_NE(response->message.find("map reloaded: " + std::to_string(course_point_count) + " points"),
            std::string::npos)
      << response->message;
  EXPECT_EQ(read_whole_file(active_directory() / "map.pcd"),
            read_whole_file(maps_directory() / "course" / "map.pcd"));
  ASSERT_FALSE(response->replaced_directory.empty());
  EXPECT_EQ(read_whole_file(std::filesystem::path(response->replaced_directory) / "map.pcd"), previous_map);
  // The saved map stays, and no staging directory is left.
  EXPECT_EQ(directories_in(maps_directory()),
            (std::vector<std::filesystem::path>{maps_directory() / "course", response->replaced_directory}));
}

TEST_F(LocalizationNodeSavedMapsTest, UseMapRefusesAMissingOrBrokenMapAndKeepsTheActiveOne) {
  write_real_map(active_directory(), 0.2);
  write_placeholder_map(maps_directory() / "broken", "broken");  // map.pcd is not a PCD
  const std::string previous_map = read_whole_file(active_directory() / "map.pcd");
  create_node_with_saved_map_clients(make_options((active_directory() / "map.pcd").string(),
                                                  (active_directory() / "map.yaml").string()));
  bring_up();

  for (const char* name : {"missing", "broken", "../map"}) {
    const auto response = call_use_map(name);
    ASSERT_NE(response, nullptr);
    EXPECT_FALSE(response->success) << name;
    EXPECT_TRUE(response->replaced_directory.empty()) << name;
  }
  EXPECT_EQ(read_whole_file(active_directory() / "map.pcd"), previous_map);
  EXPECT_EQ(directories_in(maps_directory()), (std::vector<std::filesystem::path>{maps_directory() / "broken"}));
}

TEST_F(LocalizationNodeSavedMapsTest, AnOverwriteThatCannotReplaceTheActiveMapKeepsTheWrittenMapAsSaved) {
  // A regular file where the active map directory should be: moving it aside fails (EISDIR), as a saved maps
  // directory on another file system would (EXDEV), after the map has been written.
  std::filesystem::create_directories(temp_directory_);
  std::ofstream(active_directory()) << "not a map directory";
  start_mapping_and_drive();

  const auto first = call_save_map_with_options("", true);
  ASSERT_NE(first, nullptr);
  EXPECT_FALSE(first->success);
  EXPECT_NE(first->message.find("could not replace the active map"), std::string::npos) << first->message;
  const std::filesystem::path written_directory = first->saved_directory;
  ASSERT_FALSE(written_directory.empty()) << first->message;
  EXPECT_EQ(written_directory.parent_path(), maps_directory());
  EXPECT_EQ(written_directory.filename().string().rfind(".saving-", 0), 0U) << written_directory;
  EXPECT_FALSE(read_pcd((written_directory / "map.pcd").string()).empty());
  const std::string written_map = read_whole_file(written_directory / "map.pcd");

  // The recording stopped: a retry copies the written map instead of running the save (and loop closure) again.
  const auto retry = call_save_map_with_options("", true);
  ASSERT_NE(retry, nullptr);
  EXPECT_FALSE(retry->success);
  EXPECT_NE(retry->message.find("could not replace the active map"), std::string::npos) << retry->message;
  EXPECT_EQ(std::filesystem::path(retry->saved_directory), written_directory);
  const auto named = call_save_map_with_options("course_A", false);
  ASSERT_NE(named, nullptr);
  ASSERT_TRUE(named->success) << named->message;
  EXPECT_NE(named->message.find("copied"), std::string::npos) << named->message;
  EXPECT_EQ(read_whole_file(maps_directory() / "course_A" / "map.pcd"), written_map);

  // Stopping saves nothing more: the written map and the named copy are all there is.
  ASSERT_EQ(node_->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(directories_in(maps_directory()),
            (std::vector<std::filesystem::path>{written_directory, maps_directory() / "course_A"}));
  EXPECT_EQ(read_whole_file(written_directory / "map.pcd"), written_map);
  EXPECT_EQ(read_whole_file(active_directory()), "not a map directory");
}
