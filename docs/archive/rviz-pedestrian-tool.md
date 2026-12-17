# RViz dummy actors → CARLA pedestrian/vehicle

This tool creates real CARLA scenario actors. Ego remains controlled only through
Autoware; its LiDAR perception, prediction and planning receive the resulting scene.

1. Start the interactive session and keep Ego physically stopped in STOP mode.
2. In RViz, select **2D Dummy Pedestrian**. In **Tool Properties**, set **Velocity** in m/s (0–2.5; 0 means standing still).
3. Click the desired road/sidewalk location and drag to set the walking direction.
4. The Interactive Driving panel reports the CARLA actor ID or a spawn error.
   **Remove test actors** removes actors created by this tool.

`2D Dummy Car` creates up to ten `vehicle.tesla.model3` actors on CARLA driving
lanes. Velocity `0` creates a parked obstacle. A positive velocity enrolls the
actor in CARLA Traffic Manager on port 8000, which follows lane topology,
traffic lights, signs and a 3 m leading-vehicle distance. The selected Velocity
becomes its desired speed, capped at 8 m/s by this tool. Actor placement requires
Autoware STOP and a physically stopped Ego. Traffic Manager controls only the
scenario actors and never sends commands to Ego.

CARLA 0.9.15 ships a known-bad `Town03_Opt` Traffic Manager cache with SHA-256
`f221da6f…48ae07`, which crashes `get_trafficmanager()`. Startup moves only that
exact cache aside and lets LibCarla build its local map in memory. Other cache
content is left unchanged.

The Autoware bridge remains the only synchronous world tick owner. Traffic
Manager consumes those frames in asynchronous mode because CARLA 0.9.15 stalls
its vehicle commands when a different process owns the synchronous TM barrier.

The tools publish `/interactive/pedestrian/placement` and
`/interactive/vehicle/placement` instead of Autoware dummy-perception input. A
helper validates the map-frame pose, one stopped Ego, STOP mode, CARLA lane
proximity, speed, and spawn collision. It converts ROS `(x, y, yaw)` to CARLA
`(x, -y, -yaw)` and creates a real actor. The bridge remains the sole CARLA tick
owner. Walker spawn may be adjusted by at most 0.35 m if CARLA rejects the exact
point; the actual location and adjustment are logged. One actor of each type can
exist at a time.

The walker receives a stop command after approximately 8 m of travel. CARLA may respond late, so this is **not** a precise distance or collision-safety guarantee. Do not start Ego driving toward a walker until the perception and stop behavior have been separately verified. The ODD monitor still records walker count, but no longer faults solely because a walker exists; weather, sensor, lane, speed, and other-vehicle checks remain active.

Logs: `logs/interactive-persistent-current/interactive-pedestrian-tool.log` and `pedestrian-tool-status.json`. The old static-spawn CLI command remains for compatibility, but its RViz panel button has been removed.
