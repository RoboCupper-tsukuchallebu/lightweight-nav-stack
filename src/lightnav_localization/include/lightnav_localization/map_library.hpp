#pragma once

// The saved maps next to the active map (Issue #134). No ROS types.
//
//   <active map directory>      data/map: the map localization reads and an overwriting save writes
//   <saved maps directory>/     data/maps: one directory per saved map
//     map-20261203-1530/        a save without a name (and every stop-time save)
//     my_course/                a save with a name
//     map-20261203-1600-replaced/  an active map that an overwriting save or use_map moved aside
//
// Nothing here deletes a map: an active map is renamed into the saved maps directory before another one takes
// its place, and a name that is already taken is never written into.

#include <ctime>
#include <filesystem>
#include <string>

namespace lightnav_localization {

constexpr std::size_t kMaximumSavedMapNameLength = 64;

// Empty when `name` is a valid saved map name (letters, digits, '-' and '_', 1 to 64 characters), otherwise why
// not. The characters keep the name a single directory name: no '/', no '.', no "..".
std::string describe_invalid_saved_map_name(const std::string& name);

// "map-YYYYMMDD-HHMM" of the given local time.
std::string make_timestamp_map_name(const std::tm& local_time);

// The same as make_timestamp_map_name for the current time in the local time zone (UTC in the container
// unless TZ is set).
std::string make_timestamp_map_name_now();

// `directory` without a trailing '/' ("/data/map/" -> "/data/map"), so that parent_path() is the real parent.
std::filesystem::path normalize_directory(const std::string& directory);

// The saved maps directory: `configured` when not empty, otherwise "maps" next to the active map directory
// (/data/map -> /data/maps).
std::filesystem::path resolve_saved_maps_directory(const std::string& configured,
                                                   const std::filesystem::path& active_map_directory);

// Creates <saved_maps_directory>/<base_name>, or <base_name>-2, -3, ... when the name is taken, and returns it.
// The directory is created (not only looked up) so that two saves never get the same one.
// Throws std::runtime_error when no directory could be created.
std::filesystem::path create_unique_saved_map_directory(const std::filesystem::path& saved_maps_directory,
                                                        const std::string& base_name);

// Creates <saved_maps_directory>/<name> for a save with a name. False with `error` when the name is invalid or
// already taken (an existing map is never written into) or the directory cannot be created.
bool create_named_saved_map_directory(const std::filesystem::path& saved_maps_directory, const std::string& name,
                                      std::filesystem::path& created_directory, std::string& error);

// Copies the files of `source_directory` (a saved map) into the existing, empty `destination_directory`.
// False with `error` when the source is not a directory or a copy fails.
bool copy_map_directory(const std::filesystem::path& source_directory,
                        const std::filesystem::path& destination_directory, std::string& error);

// Flushes `directory`, every directory below it and every regular file in them to the disk (fsync), so that a
// rename that makes them the active map never shows an empty map.pcd after a power cut (ext4 may keep a file's
// data in memory after close; the robot runs on a battery). False with `error` when one cannot be flushed.
bool sync_directory_tree(const std::filesystem::path& directory, std::string& error);

// Puts `new_map_directory` (a complete map in the saved maps directory, on the same file system) in place of
// `active_map_directory`. The current active map, when there is one, is first renamed to
// <saved_maps_directory>/<replaced_base_name>-replaced (-2, -3, ... when taken); `replaced_directory` gets that
// path (empty when there was no active map). Both steps are renames: nothing is copied or deleted.
// `new_map_directory` is flushed to the disk (sync_directory_tree) before anything is renamed, and the two parent
// directories after. False with `error` when the flush or a rename fails (nothing is renamed when the flush
// fails); when the second rename fails, the replaced map is moved back.
bool install_map_directory(const std::filesystem::path& new_map_directory,
                           const std::filesystem::path& active_map_directory,
                           const std::filesystem::path& saved_maps_directory, const std::string& replaced_base_name,
                           std::filesystem::path& replaced_directory, std::string& error);

}  // namespace lightnav_localization
