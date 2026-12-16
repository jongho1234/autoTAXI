#!/usr/bin/env bash
# Build a combined Frenet-fix + diagnostics overlay for the exact Autoware
# Universe 0.52.0 BPP lane-change module. Diagnostics add logging only; the
# existing Frenet production guard/fallback remains in the same loaded binary.
set -eo pipefail

readonly expected_commit=6e477c645efec33f7909095eea684474e97f5e3d
readonly workspace=/tmp/autoware-lane-change-diagnostics-0.52.0
readonly package_rel=planning/behavior_path_planner/autoware_behavior_path_lane_change_module
readonly frenet_patch=/project/docker/autoware-carla/patches/autoware-universe-0.52.0-frenet-kink-fix.patch
readonly diagnostics_patch=/project/docker/autoware-carla/patches/autoware-universe-0.52.0-lane-change-rejection-diagnostics.patch

source /opt/ros/jazzy/setup.bash
source /opt/autoware/setup.bash
set -u


# Workspace mounts are partitioned by the immutable Docker image ID. Within
# that environment only validated, byte-identical source/patch builds are reused.
mkdir -p "$workspace"
exec 9>"$workspace/.build.lock"
flock -w 1200 9 || { echo "BPP cache is busy" >&2; exit 2; }
cache_key="$( { printf '%s\n' "$expected_commit"; sha256sum "$0" "$frenet_patch" "$diagnostics_patch"; } | sha256sum | cut -d' ' -f1)"
# Keep old sources/build trees intact when patches change; CMake source paths
# cannot safely be reused for a different checkout.
readonly repository="$workspace/src/autoware_universe-${cache_key:0:16}"
readonly package="$repository/$package_rel"
if [[ -f "$workspace/validated-source.sha" && -f "$workspace/install/setup.bash" &&
      "$(cat "$workspace/validated-source.sha")" == "$cache_key" ]] &&
   (cd "$workspace" && sha256sum -c validated-artifacts.sha256 >/dev/null 2>&1); then
  echo "BPP validated build cache HIT (source, patches and installed artifacts match)"
  exit 0
fi

if [[ ! -d "$repository/.git" ]]; then
  mkdir -p "$workspace/src"
  git clone --filter=blob:none --sparse --depth 1 --branch 0.52.0 \
    https://github.com/autowarefoundation/autoware_universe.git "$repository"
  git -C "$repository" sparse-checkout set "$package_rel"
fi

actual_commit="$(git -C "$repository" rev-parse HEAD)"
[[ "$actual_commit" == "$expected_commit" ]] || {
  echo "Autoware Universe source mismatch: expected $expected_commit, got $actual_commit" >&2
  exit 2
}
[[ -f "$frenet_patch" && -f "$diagnostics_patch" && -d "$package" ]] || {
  echo "Pinned BPP source or required patch is missing" >&2
  exit 2
}

apply_patch_once() {
  local patch="$1"
  if ! git -C "$repository" apply --reverse --check "$patch" >/dev/null 2>&1; then
    git -C "$repository" apply --check "$patch"
    git -C "$repository" apply "$patch"
  fi
}

# Both patches target the same package. Apply the Frenet fix first, then
# diagnostics, and build once so the diagnostics overlay contains both changes.
apply_patch_once "$frenet_patch"
apply_patch_once "$diagnostics_patch"

colcon --log-base "$workspace/log" build \
  --base-paths "$package" \
  --packages-select autoware_behavior_path_lane_change_module \
  --build-base "$workspace/build-$cache_key" \
  --install-base "$workspace/install" \
  --merge-install

# Exercise the same production Frenet regression on the binary actually used.
colcon --log-base "$workspace/test-log" test \
  --base-paths "$package" \
  --packages-select autoware_behavior_path_lane_change_module \
  --build-base "$workspace/build-$cache_key" \
  --install-base "$workspace/install" \
  --merge-install \
  --event-handlers console_direct+ \
  --return-code-on-test-failure

# Mark reusable only AFTER regression success. Relative paths survive a new
# container at the same mount point; corrupt/missing artifacts force rebuild.
(cd "$workspace" && find install -type f -print0 | sort -z | xargs -0 sha256sum) > "$workspace/validated-artifacts.sha256.tmp"
mv "$workspace/validated-artifacts.sha256.tmp" "$workspace/validated-artifacts.sha256"
printf '%s' "$cache_key" > "$workspace/validated-source.sha.tmp"
mv "$workspace/validated-source.sha.tmp" "$workspace/validated-source.sha"

echo "BPP_COMBINED_FRENET_DIAGNOSTICS_OVERLAY=$workspace/install/setup.bash"
