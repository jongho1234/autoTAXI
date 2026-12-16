// Copyright 2024 Tier IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
#pragma once

#include <autoware_frenet_planner/polynomials.hpp>

namespace autoware::behavior_path_planner::utils::lane_change
{
struct LongitudinalProgressCheck
{
  bool valid{true};
  double first_invalid_time{0.0};
  double first_invalid_velocity{0.0};
};

inline LongitudinalProgressCheck check_longitudinal_progress(
  const autoware::frenet_planner::Polynomial & profile, const double duration,
  const double resolution, const double negative_velocity_tolerance = 1.0e-3)
{
  for (double t = 0.0; t <= duration; t += resolution) {
    const auto velocity = profile.velocity(t);
    if (velocity < -negative_velocity_tolerance) {
      return {false, t, velocity};
    }
  }
  return {};
}
}  // namespace autoware::behavior_path_planner::utils::lane_change
