#!/usr/bin/env bash
# Build the Goal Planner diagnostics and short-horizon stop fix overlay for V4's opt-in diagnostic session.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /opt/autoware/setup.bash
set -u

readonly revision=6e477c645efec33f7909095eea684474e97f5e3d
readonly patch=/project/docker/autoware-carla/patches/autoware-universe-0.52.0-goal-planner-decision-diagnostics.patch
readonly approach_patch=/project/docker/autoware-carla/patches/autoware-universe-0.52.0-goal-planner-short-stop-horizon.patch
readonly approach_35m_patch=/project/docker/autoware-carla/patches/autoware-universe-0.52.0-goal-planner-approach-35m.patch
readonly workspace=/tmp/autoware-goal-planner-decision-diagnostics
readonly package=planning/behavior_path_planner/autoware_behavior_path_goal_planner_module

mkdir -p "$workspace"
exec 9>"$workspace/.build.lock"
flock -w 1200 9
key="$( { printf '%s\n' "$revision"; sha256sum "$patch" "$approach_patch" "$approach_35m_patch" "$0"; } | sha256sum | cut -d' ' -f1 )"
repo="$workspace/source-$key"
if [[ ! -d "$repo/$package" ]]; then
  git clone --filter=blob:none --sparse --depth 1 --branch 0.52.0 \
    https://github.com/autowarefoundation/autoware_universe.git "$repo"
  git -C "$repo" sparse-checkout set "$package"
fi
[[ "$(git -C "$repo" rev-parse HEAD)" == "$revision" ]]
for change in "$patch" "$approach_patch" "$approach_35m_patch"; do
  if ! git -C "$repo" apply --reverse --check "$change" >/dev/null 2>&1; then
    git -C "$repo" apply --check "$change"
    git -C "$repo" apply "$change"
  fi
done

export MAKEFLAGS=-j2
colcon --log-base "$workspace/log" build --base-paths "$repo/$package" \
  --build-base "$workspace/build-$key" --install-base "$workspace/install" \
  --merge-install --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
