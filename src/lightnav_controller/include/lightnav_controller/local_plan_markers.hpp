#pragma once

#include <algorithm>
#include <cstdio>
#include <limits>
#include <string>

#include "lightnav_controller/local_plan_layer.hpp"
#include "lightnav_controller/path_geometry.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace lightnav_controller {

// Debug markers of the local plan layer in the grid (body) frame of the current pose: the rest
// of the held path (LINE_STRIP, "local_plan"), the local goal (SPHERE, "local_goal") and a text
// with the state, the time and the expanded cells of the last A* ("local_plan_state"). When not
// active only a DELETEALL is sent.
inline visualization_msgs::msg::MarkerArray makeLocalPlanMarkers(
    const LocalPlanDiagnostics& diagnostics, const Pose2D& pose, const std::string& frame,
    const rclcpp::Time& stamp, bool is_active, double rate_hz) {
  using Marker = visualization_msgs::msg::Marker;
  visualization_msgs::msg::MarkerArray array;
  Marker clear;
  clear.header.frame_id = frame;
  clear.header.stamp = stamp;
  clear.action = Marker::DELETEALL;
  const double lifetime_s = std::max(
      1.0, std::min(2.0 / std::max(rate_hz, 1e-3),
                    static_cast<double>(std::numeric_limits<int32_t>::max())));
  clear.lifetime = rclcpp::Duration::from_seconds(lifetime_s);
  array.markers.push_back(clear);
  if (!is_active) {
    return array;
  }

  Marker line;
  line.header = clear.header;
  line.lifetime = clear.lifetime;
  line.ns = "local_plan";
  line.id = 0;
  line.type = Marker::LINE_STRIP;
  line.action = Marker::ADD;
  line.pose.orientation.w = 1.0;
  line.scale.x = 0.05;
  line.color.g = 1.0;
  line.color.b = 1.0;
  line.color.a = 1.0;
  for (const Point2D& point_in_map : diagnostics.path_points_in_map) {
    const Point2D point_in_body = toBody(pose, point_in_map);
    geometry_msgs::msg::Point point;
    point.x = point_in_body.x_m;
    point.y = point_in_body.y_m;
    line.points.push_back(point);
  }
  if (line.points.size() >= 2) {
    array.markers.push_back(line);
  }

  if (diagnostics.goal_in_map.has_value()) {
    const Point2D goal_in_body = toBody(pose, *diagnostics.goal_in_map);
    Marker goal;
    goal.header = clear.header;
    goal.lifetime = clear.lifetime;
    goal.ns = "local_goal";
    goal.id = 0;
    goal.type = Marker::SPHERE;
    goal.action = Marker::ADD;
    goal.pose.position.x = goal_in_body.x_m;
    goal.pose.position.y = goal_in_body.y_m;
    goal.pose.orientation.w = 1.0;
    goal.scale.x = goal.scale.y = goal.scale.z = 0.2;
    goal.color.r = 1.0;
    goal.color.g = 0.6;
    goal.color.a = 1.0;
    array.markers.push_back(goal);
  }

  Marker text;
  text.header = clear.header;
  text.lifetime = clear.lifetime;
  text.ns = "local_plan_state";
  text.id = 0;
  text.type = Marker::TEXT_VIEW_FACING;
  text.action = Marker::ADD;
  text.pose.position.z = 0.8;
  text.pose.orientation.w = 1.0;
  text.scale.z = 0.2;
  text.color.r = text.color.g = text.color.b = text.color.a = 1.0;
  char buffer[96];
  std::snprintf(buffer, sizeof(buffer), "%s  %.2f ms  %zu cells", toString(diagnostics.state),
                diagnostics.last_search_ms, diagnostics.last_expanded_cell_count);
  text.text = buffer;
  array.markers.push_back(text);
  return array;
}

}  // namespace lightnav_controller
