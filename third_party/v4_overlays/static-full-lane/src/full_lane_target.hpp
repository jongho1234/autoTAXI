// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "autoware/behavior_path_static_obstacle_avoidance_module/utils.hpp"

#include <autoware/lanelet2_utils/nn_search.hpp>
#include <lanelet2_core/geometry/LineString.h>
#include <lanelet2_routing/RoutingGraph.h>

#include <cmath>
#include <limits>
#include <string>

namespace autoware::behavior_path_planner::utils::static_obstacle_avoidance
{
inline constexpr double full_lane_avoidance_speed_limit = 30.0 / 3.6;

inline bool blocksReferencePath(
  const ObjectData & object, const AvoidancePlanningData & data,
  const AvoidanceParameters & parameters)
{
  const auto label = utils::getHighestProbLabel(object.object.classification);
  const auto & points = data.reference_path.points;
  const auto & velocity = object.object.kinematics.initial_twist_with_covariance.twist.linear;
  if (
    label != autoware_perception_msgs::msg::ObjectClassification::CAR || points.size() < 2 ||
    std::hypot(velocity.x, velocity.y) > parameters.object_parameters.at(label).moving_speed_threshold) {
    return false;
  }
  double left = -std::numeric_limits<double>::infinity();
  double right = std::numeric_limits<double>::infinity();
  for (const auto & corner : object.envelope_poly.outer()) {
    const auto point = autoware_utils::create_point(corner.x(), corner.y(), 0.0);
    const double offset = autoware::motion_utils::calcLateralOffset(points, point);
    left = std::max(left, offset);
    right = std::min(right, offset);
  }
  return right <= 0.0 && left >= 0.0;
}

inline std::optional<lanelet::ConstLanelet> fullLaneTarget(
  const ObjectData & object, const AvoidancePlanningData & data, const PlannerData & planner)
{
  const auto lane = autoware::experimental::lanelet2_utils::get_closest_lanelet(
    data.current_lanelets, object.getPose());
  if (!lane || (data.red_signal_lane && data.red_signal_lane->id() == lane->id())) {
    return std::nullopt;
  }
  const auto graph = planner.route_handler->getRoutingGraphPtr();
  const auto preferred = isOnRight(object) ? graph->left(*lane) : graph->right(*lane);
  const auto alternate = isOnRight(object) ? graph->right(*lane) : graph->left(*lane);
  if (preferred && preferred->attributeOr("subtype", std::string{}) == "road") {
    return *preferred;
  }
  if (alternate && alternate->attributeOr("subtype", std::string{}) == "road") {
    return *alternate;
  }
  return std::nullopt;
}
}  // namespace autoware::behavior_path_planner::utils::static_obstacle_avoidance
