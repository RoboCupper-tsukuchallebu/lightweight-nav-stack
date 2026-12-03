#include "lightnav_localization/map_library.hpp"

#include <fcntl.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <stdexcept>
#include <system_error>

namespace lightnav_localization {

namespace {

// More saves than this of one base name in one minute means something else is wrong.
constexpr int kMaximumNameNumber = 1000;

bool is_saved_map_name_character(char character) {
  return (character >= 'a' && character <= 'z') || (character >= 'A' && character <= 'Z') ||
         (character >= '0' && character <= '9') || character == '-' || character == '_';
}

std::string numbered_name(const std::string& base_name, int number) {
  return number == 1 ? base_name : base_name + "-" + std::to_string(number);
}

// fsync of one file or directory (not following a symbolic link). Empty when it succeeded, otherwise why not.
std::string sync_path(const std::filesystem::path& path, bool is_directory) {
  const int flags = O_RDONLY | O_CLOEXEC | O_NOFOLLOW | (is_directory ? O_DIRECTORY : 0);
  const int file_descriptor = ::open(path.c_str(), flags);
  if (file_descriptor < 0) return "cannot open " + path.string() + " to flush it: " + std::strerror(errno);
  std::string error;
  if (::fsync(file_descriptor) != 0) error = "cannot flush " + path.string() + ": " + std::strerror(errno);
  ::close(file_descriptor);
  return error;
}

}  // namespace

std::string describe_invalid_saved_map_name(const std::string& name) {
  if (name.empty()) return "the map name is empty";
  if (name.size() > kMaximumSavedMapNameLength) {
    return "the map name is longer than " + std::to_string(kMaximumSavedMapNameLength) + " characters";
  }
  for (const char character : name) {
    if (!is_saved_map_name_character(character)) {
      return "the map name may only contain letters, digits, '-' and '_': " + name;
    }
  }
  return "";
}

std::string make_timestamp_map_name(const std::tm& local_time) {
  char text[32];
  if (std::strftime(text, sizeof(text), "map-%Y%m%d-%H%M", &local_time) == 0) return "map";
  return text;
}

std::string make_timestamp_map_name_now() {
  const std::time_t now = std::time(nullptr);
  std::tm local_time{};
  localtime_r(&now, &local_time);
  return make_timestamp_map_name(local_time);
}

std::filesystem::path normalize_directory(const std::string& directory) {
  std::filesystem::path normalized = std::filesystem::path(directory).lexically_normal();
  // lexically_normal keeps one trailing separator ("/data/map/"), which leaves an empty filename.
  if (normalized.has_parent_path() && normalized.filename().empty()) normalized = normalized.parent_path();
  return normalized;
}

std::filesystem::path resolve_saved_maps_directory(const std::string& configured,
                                                   const std::filesystem::path& active_map_directory) {
  if (!configured.empty()) return normalize_directory(configured);
  return active_map_directory.parent_path() / "maps";
}

std::filesystem::path create_unique_saved_map_directory(const std::filesystem::path& saved_maps_directory,
                                                        const std::string& base_name) {
  std::error_code error;
  std::filesystem::create_directories(saved_maps_directory, error);
  if (error) {
    throw std::runtime_error("cannot create the saved maps directory " + saved_maps_directory.string() + ": " +
                             error.message());
  }
  for (int number = 1; number <= kMaximumNameNumber; ++number) {
    const std::filesystem::path candidate = saved_maps_directory / numbered_name(base_name, number);
    // create_directory returns false (without an error) when the path already exists: try the next number.
    if (std::filesystem::create_directory(candidate, error)) return candidate;
    if (error) throw std::runtime_error("cannot create " + candidate.string() + ": " + error.message());
  }
  throw std::runtime_error("no free directory name for " + (saved_maps_directory / base_name).string());
}

bool create_named_saved_map_directory(const std::filesystem::path& saved_maps_directory, const std::string& name,
                                      std::filesystem::path& created_directory, std::string& error) {
  error = describe_invalid_saved_map_name(name);
  if (!error.empty()) return false;
  std::error_code filesystem_error;
  std::filesystem::create_directories(saved_maps_directory, filesystem_error);
  if (filesystem_error) {
    error = "cannot create the saved maps directory " + saved_maps_directory.string() + ": " +
            filesystem_error.message();
    return false;
  }
  const std::filesystem::path candidate = saved_maps_directory / name;
  if (!std::filesystem::create_directory(candidate, filesystem_error)) {
    error = filesystem_error ? "cannot create " + candidate.string() + ": " + filesystem_error.message()
                             : "a saved map named " + name + " already exists: " + candidate.string();
    return false;
  }
  created_directory = candidate;
  return true;
}

bool copy_map_directory(const std::filesystem::path& source_directory,
                        const std::filesystem::path& destination_directory, std::string& error) {
  if (!std::filesystem::is_directory(source_directory)) {
    error = "the map directory does not exist: " + source_directory.string();
    return false;
  }
  std::error_code filesystem_error;
  std::filesystem::copy(source_directory, destination_directory, std::filesystem::copy_options::recursive,
                        filesystem_error);
  if (filesystem_error) {
    error = "cannot copy " + source_directory.string() + " to " + destination_directory.string() + ": " +
            filesystem_error.message();
    return false;
  }
  return true;
}

bool sync_directory_tree(const std::filesystem::path& directory, std::string& error) {
  std::error_code filesystem_error;
  if (!std::filesystem::is_directory(std::filesystem::symlink_status(directory, filesystem_error))) {
    error = "the map directory to flush does not exist: " + directory.string();
    return false;
  }
  std::filesystem::recursive_directory_iterator entry_iterator(directory, filesystem_error);
  for (const std::filesystem::recursive_directory_iterator end; !filesystem_error && entry_iterator != end;
       entry_iterator.increment(filesystem_error)) {
    const std::filesystem::file_status status = entry_iterator->symlink_status(filesystem_error);
    if (filesystem_error) break;
    // A symbolic link is not followed: what it points to is not part of the map directory.
    if (!std::filesystem::is_regular_file(status) && !std::filesystem::is_directory(status)) continue;
    error = sync_path(entry_iterator->path(), std::filesystem::is_directory(status));
    if (!error.empty()) return false;
  }
  if (filesystem_error) {
    error = "cannot list " + directory.string() + " to flush it: " + filesystem_error.message();
    return false;
  }
  // The directory itself last: its entries name the files flushed above.
  error = sync_path(directory, true);
  return error.empty();
}

bool install_map_directory(const std::filesystem::path& new_map_directory,
                           const std::filesystem::path& active_map_directory,
                           const std::filesystem::path& saved_maps_directory, const std::string& replaced_base_name,
                           std::filesystem::path& replaced_directory, std::string& error) {
  replaced_directory.clear();
  if (!std::filesystem::is_directory(new_map_directory)) {
    error = "the new map directory does not exist: " + new_map_directory.string();
    return false;
  }
  // Before the rename: a power cut right after it must not leave a map.pcd whose data never reached the disk.
  if (!sync_directory_tree(new_map_directory, error)) return false;
  std::error_code filesystem_error;
  if (std::filesystem::exists(std::filesystem::symlink_status(active_map_directory, filesystem_error))) {
    std::filesystem::path aside;
    try {
      aside = create_unique_saved_map_directory(saved_maps_directory, replaced_base_name + "-replaced");
    } catch (const std::exception& exception) {
      error = exception.what();
      return false;
    }
    // rename onto the empty directory just created: no other save can take the same name in between.
    std::filesystem::rename(active_map_directory, aside, filesystem_error);
    if (filesystem_error) {
      std::error_code ignored;
      std::filesystem::remove(aside, ignored);
      error = "cannot move the active map " + active_map_directory.string() + " to " + aside.string() + ": " +
              filesystem_error.message();
      return false;
    }
    replaced_directory = aside;
  }
  std::filesystem::create_directories(active_map_directory.parent_path(), filesystem_error);
  std::filesystem::rename(new_map_directory, active_map_directory, filesystem_error);
  if (!filesystem_error) {
    // Makes the renames themselves durable. Not checked: without it a power cut can only undo the renames, which
    // leaves the previous active map in place and the new map (already flushed) in the saved maps directory.
    sync_path(saved_maps_directory, true);
    sync_path(active_map_directory.parent_path(), true);
    return true;
  }
  error = "cannot move " + new_map_directory.string() + " to " + active_map_directory.string() + ": " +
          filesystem_error.message();
  if (!replaced_directory.empty()) {
    std::error_code restore_error;
    std::filesystem::rename(replaced_directory, active_map_directory, restore_error);
    if (restore_error) {
      error += "; the previous map stays in " + replaced_directory.string();
    } else {
      replaced_directory.clear();
    }
  }
  return false;
}

}  // namespace lightnav_localization
