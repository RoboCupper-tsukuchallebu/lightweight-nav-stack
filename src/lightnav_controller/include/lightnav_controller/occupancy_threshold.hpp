#pragma once

#include <cstdint>

namespace lightnav_controller {

// A LocalGrid cell with a value at or above this is occupied. Shared by the arc
// avoidance and the grid path search so that they never disagree.
inline constexpr std::int8_t kOccupiedCellThreshold = 50;

}  // namespace lightnav_controller
