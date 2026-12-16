# Town03 CARLA ID traffic signals

**EXPERIMENTAL GROUND-TRUTH MODE.** The camera traffic-light detector remains a
separate experiment. It does not feed Autoware planning. This mode reads CARLA
traffic-light state by stable OpenDRIVE ID and publishes Autoware's
`TrafficLightGroupArray`; Autoware planning and control remain responsible for
stopping and moving the Ego. The adapter never sets a light state, calls
`world.tick()`, or sends vehicle controls.

## Run

```bash
INTERACTIVE_MAP=Town03 ./scripts/run/interactive_demo.sh start
./scripts/run/interactive_demo.sh status
```

Town03 enables CARLA ID signals by default (`signal_mode: carla` in
`config/maps/town03.yaml`). `INTERACTIVE_SIGNAL_MODE=carla` can also be set
explicitly. Select Start and Goal in the usual RViz, then press Drive. The signal mode is
stored in the session state; `status`, `drive`, and `stop` need no environment
variable. `INTERACTIVE_SIGNAL_MODE=off` keeps the original Town03 map and does
not launch this publisher. The Town03 signal map is mounted only inside this
interactive Autoware container. The external original map is unchanged.

## ID mapping

`scripts/maps/create_town03_signal_map.py` matched CARLA 0.9.15 Town03_Opt
`TrafficLight.get_opendrive_id()` and stop waypoints against the current
Town03 Lanelet2 polygon and heading. A stop point was accepted only when its
lanelet match was unique. The generator also rejects an actor if any of its
stop points lacks a unique lanelet or two stop points map to one lanelet.

- CARLA inventory: 38 actors, 60 stop waypoints.
- Accepted: 29 actors, 41 lanelet approaches and regulatory elements.
- Excluded OpenDRIVE IDs: 2031, 2008, 2024, 2023, 1997, 1995, 1999,
  2015, 2014. These approaches have no asserted signal mapping.
- The manifest locks both the source and generated OSM SHA-256. Startup refuses
  changed maps.

One CARLA actor may control multiple approaches, so one OpenDRIVE ID can map to
multiple Lanelet2 regulatory IDs. Each regulatory element has one stop line and
one CARLA light-box geometry line. The adapter sends the actor's current color
to every matched regulatory ID. Runtime CARLA actor IDs are never hardcoded.
The installed Autoware planning subscribers consume
`/perception/traffic_light_recognition/traffic_signals`; the camera detector
continues publishing only under `/experimental/perception/...`.

The static Lanelet2 map gives the signal location and affected lanelet. The
OpenDRIVE ID identifies the CARLA light actor. The actor's `get_state()` gives
red, amber, or green. The message timestamp comes from ROS `/clock`; stale
clock/frame or dead actors yield UNKNOWN. A world change terminates the adapter
so a new map and actor-ID check is required.

## Town03 live check, 2026-10-09

`logs/interactive-persistent-20261009-203044/` records the run:

- Town03_Opt and the overlaid map loaded; Lanelet2 parsed 406 lanelets and
  41 traffic-light regulatory elements with no parser errors.
- The signal topic had one publisher and six Autoware subscribers. A live
  message contained 41 groups. The planner debug topic reported regulatory
  group `10201209` as red on the selected route.
- Autoware selected route `1048 → 7791 → 2397 → 10795 → 1831` and drove it.
  At the second mapped signal, OpenDRIVE `2022` / regulatory `10202219`,
  the Ego remained at approximately CARLA `(-2.555, -155.721)` with zero speed
  during red (23 one-second samples). It moved after that signal turned green.
- The existing drive check reported ARRIVED, physical STOP, and zero collisions.

This checks one route and two mapped approaches. The 9 excluded actors and
other Town03 routes are not validated. UNKNOWN/stale-signal stopping behavior
has not been demonstrated. CARLA ground truth is a simulation input, not camera
perception, and this does not prove safety on a real vehicle.

## Rebuild after a Town03 map change

Capture a new CARLA Town03_Opt traffic-light inventory, review the matches,
then run the generator against a **new** output path. It refuses to overwrite
an existing map. Review the resulting manifest and Lanelet2 parser result
before replacing this experimental overlay. The current inventory and match
audit are in `logs/town03-signal-audit-20261009/`.
