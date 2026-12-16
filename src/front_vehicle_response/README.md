# Front vehicle response policy

This is an opt-in policy and ROS adapter. `config/front_vehicle_response.yaml`
defaults to both `enabled: false` and `enable_bpp_lane_change: false`. It never
publishes vehicle controls or calls STOP/DRIVE for the BPP lane-change path.

## Verified Autoware boundary

Read-only inspection of the running V4 container confirmed these interfaces:

- `/perception/object_recognition/objects` — `autoware_perception_msgs/msg/PredictedObjects`
- `/localization/kinematic_state` — `nav_msgs/msg/Odometry`
- `/perception/traffic_light_recognition/traffic_signals` — `TrafficLightGroupArray`
- `/planning/planning_factors/traffic_light` and `/planning/planning_factors/stop_line` — `PlanningFactorArray`
- `/planning/mission_planning/route` — `LaneletRoute`
- `/planning/trajectory` — `Trajectory`
- BPP lane-change candidates and RTC/auto-mode status are published on the topics already recorded by `scripts/run/interactive_drive_trace.py`.
- `/api/routing/set_route_points` — `autoware_adapi_v1_msgs/srv/SetRoutePoints`
- coordinated mode changes use `/api/operation_mode/change_to_stop` and `/api/operation_mode/change_to_autonomous` through `mode_command.GuardedClient` / `InteractiveAdmission`.

The existing successful Town03 lane-change trials used ordinary BPP
`lane_change_left`/`lane_change_right` behavior, with the route's preferred
primitive selecting the target lane (for example, source 1535 and preferred
target 1414 while preserving the same goal and route segment alternatives).
The recorded successful run had the left module in `RUNNING`, RTC `safe=true`,
`auto_mode=true`, and a BPP path split into source/target portions. It does not
show use of the separate `avoidance_by_lane_change` module, which remains
disabled. The launcher flags for the tested session explicitly enabled the
normal route lane-change left/right modules; do not infer that from launch
defaults, which are false.

## Policy contract

The caller normalizes fresh perception and ego pose, uses active-map/Native
Lanelet2 evidence to provide route-window, marking, lane relation, footprint,
goal reachability, waypoint and adjacent-lane evidence, then passes that to the
policy. Missing evidence is a rejection. The `traffic_context_valid` flag may
be true only when current Route/map data establish that relevant signal and
stop-line factors ahead were checked; a green signal elsewhere is not enough.

The legacy stopped-lead workflow remains separate and is not treated as a
moving lane change: it obtains a feature-owned STOP, replaces the Route using a
same-goal waypoint, validates it, and requests a coordinated DRIVE. The new
`enable_bpp_lane_change` path does not call that workflow. It issues one
LEFT/RIGHT `SetPreferredLane` request while the Coordinator is already
`DRIVING`, after fresh positive vehicle classification, unchanged Route/Goal,
same-direction Native Lanelet permission, current adjacent occupancy and
same-goal connectivity checks. Autoware BPP remains the only path generator
and executor; this adapter does not change Route API waypoints or send DRIVE.

## Live adapter (candidate implementation, default OFF)

`interactive_pose_manager.py --front-vehicle-response-config PATH` now connects
`ros_adapter.py` to the live inputs. Both persistent launchers accept
`INTERACTIVE_FRONT_VEHICLE_RESPONSE=1` to pass the standard config path. This
flag alone does NOT enable execution: the YAML still defaults to `enabled:
false`. No feature subscriptions or worker are created when it is OFF.

`enabled: true` allows observing a stopped lead and requesting a guarded STOP.
A bypass additionally requires measured `adjacent_coverage_verified` and
`vehicle_geometry_verified` evidence in the YAML. Do not set these flags just
to make a test pass. The dimensions/horizon are commissioning placeholders,
not measured Crown/sensor facts. Until those checks are complete the adapter
may hold for a stopped lead, but cannot request a bypass Route or restart.

This first version screens only an immediate adjacent lane on the same
straight road section, not curves/intersection polygons. All obstacle classes
are retained for adjacent occupancy. Native lane permissions, explicit dashed
markings, roundabout exclusions, bounded forward Goal reachability, maneuver
space and a sampled full-footprint envelope are required. These are preliminary
screening checks, not a substitute for the actual BPP/RSS/Footprint/Validator
approval. The generated route uses one waypoint and preserves the original
Goal position AND orientation.

Moving-lead speed assessment compares the nearest
active-Route `PathWithLaneId` velocity (the BPP route reference before
downstream motion-velocity obstacle caps) with the explicit unit-tagged
Lanelet speed limit, and keeps a same-track duration. It does not treat the
final obstacle-capped `/planning/trajectory` speed as the driver's intent.
Its deficit/duration/follow-gap thresholds remain unset in the shipped YAML,
so the feature cannot become eligible. When configured and enabled in a future
session, a candidate still must pass the BPP lane-change path, side-specific
RTC, Validator and observed target-footprint completion gates. A STOP/HOLD,
Goal change, Route UUID change, stale input, or lost Coordinator ownership
aborts observation without an automatic restart or route reset.

The adapter records final trajectory speed separately and attributes a
downstream reduction to the lead only when a fresh
`/planning/planning_factors/obstacle_cruise` safety-factor UUID matches the
tracked object. Signal/stop and other motion-planner factors remain separate
blocking reasons. If final speed is below the BPP reference without a matching
lead factor, it is marked as an unattributed downstream cap (for example, a
curve or another planner limit) and cannot trigger a bypass.

The installed Autoware 0.52.0 `ManualLaneChangeHandler` source was checked.
LEFT/RIGHT shifts preferred primitives in the current Route from Ego's segment
up to (but not including) the final segment; it stops before a turn, sends the
current Route UUID with `SetPreferredPrimitive`, and leaves `goal_pose`
unchanged. The handler's `SetPreferredLane` response only reports its local
request result; the Mission Planner response is asynchronous. The adapter
therefore waits for the same-UUID Route to prefer the requested target, then a
fresh BPP target path, matching side RTC status (`safe`, `requested`, and
`auto_mode` or explicit activation), aligned trajectory, and all Validator
checks. It never treats the service response alone as execution success.

Before dispatch, it reads (without changing) three active BPP safety parameters.
In installed BPP 0.52.0, `use_all_predicted_paths=false` does **not** disable
collision checking: the lane-change module still transforms object predictions
and performs its RSS/polygon collision checks, but uses only the single
maximum-confidence predicted path. `true` evaluates all predicted paths. The
current session reports `false`. The same live configuration has
`target_object.unknown=false` and `collision_check.check_current_lanes=false`.
Target-lane leading and trailing objects are still collision inputs; current
lane objects are additionally included only when `check_current_lanes=true` or
the planner detects Ego as stuck. These settings make the new moving bypass
request fail closed. A separate candidate override is in
`config/candidates/front_vehicle_bpp_collision_candidate.yaml`; it enables all
predicted paths, keeps UNKNOWN as a collision target (without relabeling it),
and includes current-lane objects. It does not modify the installed config or
running BPP. The exact release implementation is visible in the [0.52.0 lane
change source](https://github.com/autowarefoundation/autoware_universe/tree/0.52.0/planning/behavior_path_planner/autoware_behavior_path_lane_change_module/src).

The separate `avoidance_by_lane_change` module remains disabled and is not used
by this implementation. Ordinary route `lane_change_left/right` remains the
existing execution path. The interactive launch now exposes
`lidar_detection_model_type`, defaulting to the unchanged `clustering` setting;
the persistent launchers pass `INTERACTIVE_LIDAR_DETECTION_MODEL` through, with
`centerpoint` as an opt-in value for a later session.

The inspected perception graph currently uses Euclidean clustering, shape
estimation, tracking, and map-based prediction; no semantic car-classifier node
is active. LiDAR-only CenterPoint is supported by the installed Autoware
0.52.0 stack and is the prepared path: the live concatenated CARLA pointcloud
has `x/y/z/intensity/return_type/channel` fields and the detector consumes that
topic. `centerpoint_tiny` predicts CAR/TRUCK/BUS and does not require camera
fusion. The installed CenterPoint package, RTX 5060 Laptop GPU (8 GiB), and
TensorRT 10.13.3 are present, but the model bundle is absent at
`/home/aw/autoware_data/ml_models/lidar_centerpoint`; no inference engine is
present either. The version-compatible candidate is the v3.0 flat artifact
bundle for this 0.52.0 launch layout, not a TensorRT engine copied from another
GPU. Download its ONNX/manifest files to the model directory, then build the
engine locally with the package's `build_only:=true` launch option. Exact model,
input, output, and validation metadata are in
`config/candidates/front_vehicle_lidar_centerpoint_candidate.yaml`.

Future-session preparation (not run in the current session; `hf` is not
installed in the current container):

```bash
python3 -m venv "$HOME/.venvs/autoware-hf"
"$HOME/.venvs/autoware-hf/bin/pip" install --upgrade huggingface_hub
"$HOME/.venvs/autoware-hf/bin/hf" download AutowareFoundation/lidar_centerpoint --revision v3.0 \
  --local-dir /home/aw/autoware_data/ml_models/lidar_centerpoint
ros2 launch autoware_lidar_centerpoint lidar_centerpoint.launch.xml \
  model_name:=centerpoint_tiny \
  model_path:=/home/aw/autoware_data/ml_models/lidar_centerpoint \
  model_param_path:=$(ros2 pkg prefix autoware_lidar_centerpoint --share)/config/centerpoint_tiny.param.yaml \
  ml_package_param_path:=/home/aw/autoware_data/ml_models/lidar_centerpoint/centerpoint_tiny_ml_package.param.yaml \
  class_remapper_param_path:=/home/aw/autoware_data/ml_models/lidar_centerpoint/detection_class_remapper.param.yaml \
  build_only:=true
```

Only after artifacts and TensorRT engine pass validation should a future V4
start opt into `INTERACTIVE_LIDAR_DETECTION_MODEL=centerpoint`; the default
remains `clustering`. The actual detector/tracker/prediction output must then be
checked to preserve positive CAR/TRUCK/BUS classifications and timestamps.

The final policy input stays `/perception/object_recognition/objects`, so the
normal detector→tracker→map-based-prediction chain can provide semantic labels
without adding a camera dependency. Until the model is installed and its labels
are validated on held-out CARLA sensor frames, UNKNOWN remains ineligible as a
lead, blocks bypass when it occupies the relevant corridor, and must remain a
BPP collision target. No ground-truth actor labels are used.

A separate persistent process owns Native Lanelet2 and active BPP parameter
queries. The manager never waits for that work. Only one bounded input is sent
at a time, stale/moved-Ego/new-Goal results are dropped, and a stuck process is
terminated after the configured deadline. Full active-map SHA256 and topic
publisher types/QoS/missing inputs are written to session status files.

Mode subprocesses go through `mode_command.py` and the existing physical HOLD
and GUI admission. Feature DRIVE additionally requires the same feature-owned
STOP epoch, unchanged Goal/Route/map, a short-lived receipt, fresh post-Route
BPP target-lane path/candidate, safe RTC statuses and matching Validator/final
trajectory. RTC envelope stamps are wall-clock in the supplied evidence;
status entries carry ROS stamps and are checked against `/clock` instead.
No RTC approval is fabricated. User STOP, new Goal or another safety mission
revokes execution. Failed/timed-out Route calls remain UNKNOWN, never success.
Monitoring failure requests STOP only while this feature still owns the epoch.

Each feature attempt has a UUID and its own trace. Process handles are retained
for cleanup; no unrelated PID is signalled. The runtime manifest and GUI source
attestation cover the new code/config, so applying this package requires a new
session before any future Drive. Do not rewrite an old manifest.

Session diagnostics:
- `front-vehicle-response-status.json`: decision/reason/map hash/attempt
- `front-vehicle-topic-inventory.json`: actual publisher type/QoS and missing topics
- `front-native-worker.log`: Native import/profile/worker diagnostics
- `front-<UUID>-*`: STOP/DRIVE logs, passive trace and trace event file
- `session-events.jsonl`: bounded clear/set dispatch and response records

Run non-driving tests with:
```
python3 scripts/run/check_front_vehicle_integration.py
```
Inside the Autoware ROS environment, require all Native tests (skips fail):
```
python3 scripts/run/check_front_vehicle_integration.py --require-native
```
Real ROS topic compatibility, live Planner candidate generation, physical
STOP/resume and stopped-car bypass are NOT established by mocked tests. Perform
those checks in the Ubuntu environment before enabling the feature. Existing
straight/left/right success and no-bypass solid/roundabout/signal cases must
also be exercised there; no driving was performed while preparing this patch.

## Threshold status

The YAML values are explicit, replaceable policy values, not Autoware defaults
or tuned vehicle dynamics. 0.5 s freshness and the configured stop/follow
gaps fail closed; 3 s observation rejects brief stops; 1 s gap recheck matches
the repository's existing 1 Hz shoulder preview cadence; 30 s same-goal
cooldown and finite request/monitor deadlines bound repeats and stuck states.
The deceleration assumptions, 45 m object horizon, and time/gap values have
not been measured for the Crown or sensor coverage. They require review before
enabling the runtime adapter. Autoware remains authoritative for the physical
trajectory and collision/footprint validation.
