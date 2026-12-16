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
#include <autoware/behavior_path_lane_change_module/utils/frenet_progress.hpp>

#include <algorithm>
#include <limits>

#include <gtest/gtest.h>

TEST(FrenetLongitudinalProgress, RecordedFailureReversesBeforeProductionGuardRejects)
{
  // Captured generation-4 sampling conditions after target_s was clipped to the
  // target reference end while the original terminal kinematics and duration remained.
  constexpr double s_start = 28.458;
  constexpr double s_target = 56.916;
  constexpr double v_start = 9.834;
  constexpr double a_start = 1.0;
  constexpr double v_target = 15.953;
  constexpr double a_target = 1.0;
  constexpr double duration = 6.120;
  constexpr double resolution = 0.5;

  const autoware::frenet_planner::Polynomial profile(
    s_start, v_start, a_start, s_target, v_target, a_target, duration);

  // Before the guard, the production quintic is still generated and has a
  // negative s-dot sample, which yields the captured Cartesian reversal.
  double minimum_velocity = std::numeric_limits<double>::infinity();
  for (double t = 0.0; t <= duration; t += resolution) {
    minimum_velocity = std::min(minimum_velocity, profile.velocity(t));
  }
  EXPECT_LT(minimum_velocity, -1.0e-3);

  // Production init_sampling_parameters now calls this exact predicate before
  // Frenet samples are transformed to Cartesian points.
  const auto result = autoware::behavior_path_planner::utils::lane_change::
    check_longitudinal_progress(profile, duration, resolution);
  EXPECT_FALSE(result.valid);
  EXPECT_GT(result.first_invalid_time, 0.0);
  EXPECT_LT(result.first_invalid_velocity, -1.0e-3);
}

TEST(FrenetLongitudinalProgress, MonotoneProfilePassesProductionGuard)
{
  const autoware::frenet_planner::Polynomial profile(0.0, 5.0, 0.0, 30.0, 5.0, 0.0, 6.0);
  const auto result = autoware::behavior_path_planner::utils::lane_change::
    check_longitudinal_progress(profile, 6.0, 0.05);
  EXPECT_TRUE(result.valid);
}
