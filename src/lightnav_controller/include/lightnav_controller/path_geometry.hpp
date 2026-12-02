#pragma once

#include <cstddef>
#include <vector>

#include "lightnav_controller/types.hpp"

namespace lightnav_controller {

double distanceBetween(const Point2D& first, const Point2D& second);

// Map point -> body frame of the pose, and back.
Point2D toBody(const Pose2D& pose, const Point2D& point_in_map);
Point2D toWorld(const Pose2D& pose, const Point2D& point_in_body);

double distanceToSegment(const Point2D& point, const Point2D& start, const Point2D& end);

// Distance from the point to the polyline path_points[first, last]. Callers bound the window so
// that a path that doubles back is not matched against a far-away section.
double distanceToPath(const Point2D& point, const std::vector<Point2D>& path_points,
                      std::size_t first, std::size_t last);

// Last index within distance_m of arc length ahead of first. The one window used for "distance
// from the global path" by the arcs, the local plan corridor and the command check (issue #113).
std::size_t windowEnd(const std::vector<Point2D>& path_points, std::size_t first, double distance_m);

}  // namespace lightnav_controller
